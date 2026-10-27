#include "uart.h"

#include "main.h"
#include "usart.h"

#include <stdio.h>
#include <string.h>

#define UART_FRAME_MAX_LENGTH       192u
#define UART_RX_RING_SIZE           256u
#define UART_EVENT_QUEUE_SIZE       8u
#define UART_ACK_TIMEOUT_MS         300u
#define UART_MAX_RETRIES            3u
#define UART_READY_TIMEOUT_MS       25000u
#define UART_READY_RECOVERY_RETRIES 1u
#define UART_BOOT_DELAY_MS          200u
#define UART_RPI_RESTART_WAIT_MS    3000u
#define UART_PING_RETRY_MS          500u
#define UART_SEQUENCE_MAGIC         0xA5C30000u
#define UART_SEQUENCE_MAGIC_MASK    0xFFFF0000u
#define UART_SEQUENCE_VALUE_MASK    0x0000FFFFu
#define UART_SEQUENCE_FIRST_VALUE   2u
#define UART_RESET_SEQUENCE         0u

static const char g_reset_frame[] = "$CAR,0000,RESET,1*98EA\r\n";

typedef struct
{
	char type[8];
	char value[4];
} uart_event_t;

static uint8_t g_rx_byte;
static volatile uint8_t g_rx_ring[UART_RX_RING_SIZE];
static volatile uint16_t g_rx_head;
static volatile uint16_t g_rx_tail;
static volatile uint8_t g_rx_overflow;

static volatile uart_event_t g_event_queue[UART_EVENT_QUEUE_SIZE];
static volatile uint8_t g_event_head;
static volatile uint8_t g_event_tail;

static char g_active_frame[UART_FRAME_MAX_LENGTH + 1u];
static uint16_t g_active_frame_length;
static uint16_t g_active_sequence;
static char g_active_type[8];
static char g_active_value[4];
static uint16_t g_next_sequence;
static volatile uint8_t g_active_valid;
static volatile uint8_t g_tx_busy;
static volatile uint8_t g_awaiting_ack;
static uint8_t g_retry_count;
static uint32_t g_last_tx_tick;
static uint8_t g_ready_retry_count;
static uint32_t g_boot_wait_tick;

static volatile uart_protocol_status_t g_protocol_status;
static volatile uint16_t g_last_sequence;
static volatile mission_state_t g_mission_state;
static volatile uint8_t g_mission_number;
static volatile uart_boot_sync_state_t g_boot_sync_state;

static void uart_sequence_save(uint16_t next_sequence)
{
	RTC->BKP0R = UART_SEQUENCE_MAGIC | (uint32_t)next_sequence;
}

static void uart_sequence_init(void)
{
	uint32_t saved_sequence;

	__HAL_RCC_PWR_CLK_ENABLE();
	HAL_PWR_EnableBkUpAccess();
	saved_sequence = RTC->BKP0R;
	if((saved_sequence & UART_SEQUENCE_MAGIC_MASK) == UART_SEQUENCE_MAGIC)
	{
		g_next_sequence = (uint16_t)(saved_sequence &
		                                  UART_SEQUENCE_VALUE_MASK);
		if(g_next_sequence == 0u)
		{
			g_next_sequence = 1u;
		}
	}
	else
	{
		/* 0001 was already cached by the Raspberry Pi during commissioning. */
		g_next_sequence = UART_SEQUENCE_FIRST_VALUE;
		uart_sequence_save(g_next_sequence);
	}
}

static uint16_t uart_sequence_allocate(void)
{
	uint16_t sequence = g_next_sequence;

	g_next_sequence++;
	if(g_next_sequence == 0u)
	{
		g_next_sequence = 1u;
	}
	uart_sequence_save(g_next_sequence);
	return sequence;
}

static uint16_t uart_crc16_modbus(const uint8_t *data, uint16_t length)
{
	uint16_t crc = 0xFFFFu;
	uint16_t index;
	uint8_t bit;

	for(index = 0u; index < length; index++)
	{
		crc ^= data[index];
		for(bit = 0u; bit < 8u; bit++)
		{
			if((crc & 0x0001u) != 0u)
			{
				crc = (uint16_t)((crc >> 1) ^ 0xA001u);
			}
			else
			{
				crc >>= 1;
			}
		}
	}
	return crc;
}

static int8_t uart_hex_value(char value)
{
	if((value >= '0') && (value <= '9'))
	{
		return (int8_t)(value - '0');
	}
	if((value >= 'A') && (value <= 'F'))
	{
		return (int8_t)(value - 'A' + 10);
	}
	return -1;
}

static uint8_t uart_parse_hex16(const char *text, uint16_t *value)
{
	uint16_t result = 0u;
	uint8_t index;

	for(index = 0u; index < 4u; index++)
	{
		int8_t digit = uart_hex_value(text[index]);
		if(digit < 0)
		{
			return 0u;
		}
		result = (uint16_t)((result << 4) | (uint16_t)digit);
	}
	*value = result;
	return 1u;
}

static uint8_t uart_queue_event(const char *type, const char *value)
{
	uint32_t interrupt_state;
	uint8_t next_head;
	uart_event_t *event;

	if((strlen(type) >= sizeof(g_event_queue[0].type)) ||
	   (strlen(value) >= sizeof(g_event_queue[0].value)))
	{
		return 0u;
	}

	interrupt_state = __get_PRIMASK();
	__disable_irq();
	next_head = (uint8_t)((g_event_head + 1u) % UART_EVENT_QUEUE_SIZE);
	if(next_head == g_event_tail)
	{
		g_protocol_status = UART_PROTOCOL_QUEUE_FULL;
		if(interrupt_state == 0u)
		{
			__enable_irq();
		}
		return 0u;
	}

	event = (uart_event_t *)&g_event_queue[g_event_head];
	strcpy(event->type, type);
	strcpy(event->value, value);
	g_event_head = next_head;
	if(interrupt_state == 0u)
	{
		__enable_irq();
	}
	return 1u;
}

static uint8_t uart_pop_event(uart_event_t *event)
{
	uint32_t interrupt_state = __get_PRIMASK();

	__disable_irq();
	if(g_event_tail == g_event_head)
	{
		if(interrupt_state == 0u)
		{
			__enable_irq();
		}
		return 0u;
	}
	memcpy(event, (const void *)&g_event_queue[g_event_tail], sizeof(*event));
	g_event_tail = (uint8_t)((g_event_tail + 1u) % UART_EVENT_QUEUE_SIZE);
	if(interrupt_state == 0u)
	{
		__enable_irq();
	}
	return 1u;
}

static int16_t uart_build_frame(const char *type, const char *value,
	                            uint16_t sequence)
{
	char body[96];
	int body_length;
	int frame_length;
	uint16_t crc;

	body_length = snprintf(body, sizeof(body), "CAR,%04X,%s,%s",
	                       sequence, type, value);
	if((body_length <= 0) || ((uint16_t)body_length >= sizeof(body)))
	{
		return -1;
	}

	crc = uart_crc16_modbus((const uint8_t *)body, (uint16_t)body_length);
	frame_length = snprintf(g_active_frame, sizeof(g_active_frame),
	                        "$%s*%04X\r\n", body, crc);
	if((frame_length <= 0) || ((uint16_t)frame_length > UART_FRAME_MAX_LENGTH))
	{
		return -1;
	}
	return (int16_t)frame_length;
}

static void uart_start_active_transmission(void)
{
	if((g_active_valid == 0u) || (g_tx_busy != 0u))
	{
		return;
	}

	if(HAL_UART_Transmit_IT(&huart1, (uint8_t *)g_active_frame,
	                        g_active_frame_length) == HAL_OK)
	{
		g_tx_busy = 1u;
		g_awaiting_ack = 0u;
	}
}

static void uart_start_reset_notification(void)
{
	size_t frame_length = strlen(g_reset_frame);

	memcpy(g_active_frame, g_reset_frame, frame_length + 1u);
	g_active_frame_length = (uint16_t)frame_length;
	g_active_sequence = UART_RESET_SEQUENCE;
	strcpy(g_active_type, "RESET");
	strcpy(g_active_value, "1");
	g_retry_count = 0u;
	g_active_valid = 1u;
	g_boot_sync_state = UART_BOOT_RESET_WAIT_ACK;
	g_protocol_status = UART_PROTOCOL_WAIT_ACK;
	uart_start_active_transmission();
}

static void uart_begin_next_event(void)
{
	uart_event_t event;
	int16_t frame_length;

	if((g_active_valid != 0u) || (uart_pop_event(&event) == 0u))
	{
		return;
	}

	g_active_sequence = uart_sequence_allocate();
	strcpy(g_active_type, event.type);
	strcpy(g_active_value, event.value);
	frame_length = uart_build_frame(g_active_type, g_active_value,
	                                g_active_sequence);
	if(frame_length <= 0)
	{
		g_protocol_status = UART_PROTOCOL_UART_ERROR;
		if(strcmp(g_active_type, "MISSION") == 0)
		{
			g_mission_state = MISSION_ERROR;
		}
		return;
	}

	g_active_frame_length = (uint16_t)frame_length;
	g_retry_count = 0u;
	g_ready_retry_count = 0u;
	g_active_valid = 1u;
	if(strcmp(g_active_type, "MISSION") == 0)
	{
		g_protocol_status = UART_PROTOCOL_WAIT_ACK;
	}
	uart_start_active_transmission();
}

static uint8_t uart_rx_pop(uint8_t *data)
{
	if(g_rx_tail == g_rx_head)
	{
		return 0u;
	}
	*data = g_rx_ring[g_rx_tail];
	g_rx_tail = (uint16_t)((g_rx_tail + 1u) % UART_RX_RING_SIZE);
	return 1u;
}

static void uart_complete_active(uart_protocol_status_t status)
{
	g_last_sequence = g_active_sequence;
	g_protocol_status = status;
	g_active_valid = 0u;
	g_awaiting_ack = 0u;
	g_tx_busy = 0u;
}

static uint8_t uart_active_is_mission(void)
{
	return (uint8_t)((g_active_valid != 0u) &&
	                 (strcmp(g_active_type, "MISSION") == 0));
}

static void uart_parse_rpi_frame(char *frame, uint16_t length)
{
	char *asterisk;
	char *sequence_text;
	char *reply;
	char expected_reply[20];
	uint16_t received_crc;
	uint16_t calculated_crc;
	uint16_t received_sequence;
	uint16_t body_length;

	if((length < 16u) || (frame[0] != '$') ||
	   (frame[length - 2u] != '\r') || (frame[length - 1u] != '\n'))
	{
		return;
	}

	asterisk = strrchr(frame, '*');
	if((asterisk == NULL) || ((asterisk - frame) < 5) ||
	   ((uint16_t)(asterisk - frame) + 7u != length))
	{
		return;
	}
	if(uart_parse_hex16(asterisk + 1, &received_crc) == 0u)
	{
		return;
	}
	body_length = (uint16_t)(asterisk - (frame + 1));
	calculated_crc = uart_crc16_modbus((const uint8_t *)(frame + 1),
	                                   body_length);
	if(calculated_crc != received_crc)
	{
		return;
	}

	*asterisk = '\0';
	if(strncmp(frame + 1, "RPI,", 4u) != 0)
	{
		return;
	}
	sequence_text = frame + 5;
	if((sequence_text[4] != ',') ||
	   (uart_parse_hex16(sequence_text, &received_sequence) == 0u))
	{
		return;
	}
	if((g_active_valid == 0u) || (received_sequence != g_active_sequence))
	{
		return;
	}

	reply = sequence_text + 5;
	if(strncmp(reply, "ACK,", 4u) == 0)
	{
		snprintf(expected_reply, sizeof(expected_reply), "ACK,%s:%s",
		         g_active_type, g_active_value);
		if(strcmp(reply, expected_reply) == 0)
		{
			if((g_boot_sync_state == UART_BOOT_RESET_WAIT_ACK) &&
			   (strcmp(g_active_type, "RESET") == 0))
			{
				uart_complete_active(UART_PROTOCOL_OK);
				g_boot_wait_tick = HAL_GetTick();
				g_boot_sync_state = UART_BOOT_WAIT_RPI_RESTART;
			}
			else if((g_boot_sync_state == UART_BOOT_PING_WAIT_ACK) &&
			        (strcmp(g_active_type, "PING") == 0))
			{
				uart_complete_active(UART_PROTOCOL_OK);
				g_boot_sync_state = UART_BOOT_READY;
			}
			else if((uart_active_is_mission() != 0u) &&
			   (g_mission_state == MISSION_WAIT_ACK))
			{
				/* ACK only confirms queuing.  The chassis remains stopped. */
				g_awaiting_ack = 0u;
				g_retry_count = 0u;
				g_ready_retry_count = 0u;
				g_last_tx_tick = HAL_GetTick();
				g_mission_state = MISSION_WAIT_UAV_READY;
				g_protocol_status = UART_PROTOCOL_WAIT_UAV_READY;
			}
			else if(uart_active_is_mission() == 0u)
			{
				uart_complete_active(UART_PROTOCOL_OK);
			}
		}
	}
	else if(strncmp(reply, "READY,", 6u) == 0)
	{
		snprintf(expected_reply, sizeof(expected_reply), "READY,MISSION:%u",
		         (unsigned int)g_mission_number);
		if((uart_active_is_mission() != 0u) &&
		   (g_mission_state == MISSION_WAIT_UAV_READY) &&
		   (strcmp(reply, expected_reply) == 0))
		{
			g_mission_state = (g_mission_number == 1u) ?
			                  MISSION_RUNNING_1 : MISSION_RUNNING_2;
			uart_complete_active(UART_PROTOCOL_OK);
		}
	}
	else if(strncmp(reply, "NACK,", 5u) == 0)
	{
		if((g_boot_sync_state == UART_BOOT_RESET_WAIT_ACK) ||
		   (g_boot_sync_state == UART_BOOT_PING_WAIT_ACK))
		{
			/* Only a fully matching ACK may advance boot synchronization. */
			return;
		}
		else if((uart_active_is_mission() != 0u) &&
		   ((g_mission_state == MISSION_WAIT_ACK) ||
		    (g_mission_state == MISSION_WAIT_UAV_READY)))
		{
			g_mission_state = MISSION_ERROR;
		}
		uart_complete_active(UART_PROTOCOL_NACK);
	}
}

static void uart_process_received_bytes(void)
{
	static char frame[UART_FRAME_MAX_LENGTH + 1u];
	static uint16_t frame_length;
	static uint8_t frame_started;
	static char wait_buffer[5];
	static uint8_t wait_length;
	uint8_t data;

	if(g_rx_overflow != 0u)
	{
		g_rx_overflow = 0u;
		g_protocol_status = UART_PROTOCOL_RX_OVERFLOW;
		if((g_mission_state == MISSION_WAIT_ACK) ||
		   (g_mission_state == MISSION_WAIT_UAV_READY))
		{
			g_mission_state = MISSION_ERROR;
			g_active_valid = 0u;
			g_awaiting_ack = 0u;
			g_tx_busy = 0u;
		}
		frame_started = 0u;
		frame_length = 0u;
		wait_length = 0u;
	}

	while(uart_rx_pop(&data) != 0u)
	{
		if(frame_started == 0u)
		{
			if(data == '$')
			{
				frame[0] = '$';
				frame_length = 1u;
				frame_started = 1u;
				wait_length = 0u;
				continue;
			}

			if(wait_length < sizeof(wait_buffer))
			{
				wait_buffer[wait_length++] = (char)data;
			}
			else
			{
				memmove(wait_buffer, wait_buffer + 1, sizeof(wait_buffer) - 1u);
				wait_buffer[sizeof(wait_buffer) - 1u] = (char)data;
			}
			if((wait_length == sizeof(wait_buffer)) &&
			   (memcmp(wait_buffer, "wait\n", sizeof(wait_buffer)) == 0))
			{
				g_protocol_status = UART_PROTOCOL_WAIT_COMPAT;
				wait_length = 0u;
			}
			continue;
		}

		if(data == '$')
		{
			frame[0] = '$';
			frame_length = 1u;
			continue;
		}
		if(((data < 0x20u) && (data != '\r') && (data != '\n')) ||
		   (data > 0x7Eu))
		{
			frame_started = 0u;
			frame_length = 0u;
			continue;
		}
		if(frame_length >= UART_FRAME_MAX_LENGTH)
		{
			g_protocol_status = UART_PROTOCOL_RX_OVERFLOW;
			frame_started = 0u;
			frame_length = 0u;
			continue;
		}

		frame[frame_length++] = (char)data;
		if(data == '\n')
		{
			frame[frame_length] = '\0';
			uart_parse_rpi_frame(frame, frame_length);
			frame_started = 0u;
			frame_length = 0u;
		}
	}
}

void uart_protocol_init(void)
{
	g_rx_head = 0u;
	g_rx_tail = 0u;
	g_rx_overflow = 0u;
	g_event_head = 0u;
	g_event_tail = 0u;
	g_active_valid = 0u;
	g_tx_busy = 0u;
	g_awaiting_ack = 0u;
	uart_sequence_init();
	g_last_sequence = 0u;
	g_protocol_status = UART_PROTOCOL_OK;
	g_mission_state = MISSION_IDLE;
	g_mission_number = 0u;
	g_ready_retry_count = 0u;
	g_boot_wait_tick = HAL_GetTick();
	g_boot_sync_state = UART_BOOT_DELAY;
	if(HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1u) == HAL_OK)
	{
		/* RESET is sent by uart_protocol_process after the 200 ms settle time. */
	}
	else
	{
		g_protocol_status = UART_PROTOCOL_UART_ERROR;
		g_boot_sync_state = UART_BOOT_RESET_FAILED;
	}
}

void uart_protocol_process(void)
{
	uart_process_received_bytes();
	if((g_boot_sync_state == UART_BOOT_DELAY) &&
	   ((uint32_t)(HAL_GetTick() - g_boot_wait_tick) >= UART_BOOT_DELAY_MS))
	{
		uart_start_reset_notification();
	}
	if((g_boot_sync_state == UART_BOOT_WAIT_RPI_RESTART) &&
	   ((uint32_t)(HAL_GetTick() - g_boot_wait_tick) >=
	    UART_RPI_RESTART_WAIT_MS))
	{
		if(uart_queue_event("PING", "0") != 0u)
		{
			g_boot_sync_state = UART_BOOT_PING_WAIT_ACK;
		}
		else
		{
			g_boot_sync_state = UART_BOOT_PING_FAILED;
		}
	}

	if((g_active_valid != 0u) &&
	   (g_mission_state == MISSION_WAIT_UAV_READY) &&
	   (g_tx_busy == 0u) &&
	   ((uint32_t)(HAL_GetTick() - g_last_tx_tick) >= UART_READY_TIMEOUT_MS))
	{
		if(g_ready_retry_count < UART_READY_RECOVERY_RETRIES)
		{
			/* Query the Raspberry Pi cache with the exact same frame and SEQ. */
			g_ready_retry_count++;
			g_last_tx_tick = HAL_GetTick();
			uart_start_active_transmission();
		}
		else
		{
			g_mission_state = MISSION_ERROR;
			uart_complete_active(UART_PROTOCOL_READY_TIMEOUT);
		}
	}
	else if((g_active_valid != 0u) && (g_awaiting_ack != 0u) &&
	   ((uint32_t)(HAL_GetTick() - g_last_tx_tick) >=
	    ((g_boot_sync_state == UART_BOOT_PING_WAIT_ACK) ?
	     UART_PING_RETRY_MS : UART_ACK_TIMEOUT_MS)))
	{
		g_awaiting_ack = 0u;
		if((g_boot_sync_state == UART_BOOT_RESET_WAIT_ACK) ||
		   (g_boot_sync_state == UART_BOOT_PING_WAIT_ACK))
		{
			/* RESET/PING keep the exact frame, sequence and CRC until ACK. */
			uart_start_active_transmission();
		}
		else if(g_retry_count < UART_MAX_RETRIES)
		{
			g_retry_count++;
			uart_start_active_transmission();
		}
		else
		{
			if(uart_active_is_mission() != 0u)
			{
				g_mission_state = MISSION_ERROR;
			}
			uart_complete_active(UART_PROTOCOL_ACK_TIMEOUT);
		}
	}

	if((g_active_valid == 0u) &&
	   ((g_boot_sync_state == UART_BOOT_PING_WAIT_ACK) ||
	    (g_boot_sync_state == UART_BOOT_READY)))
	{
		uart_begin_next_event();
	}
	else if((g_tx_busy == 0u) &&
	        (g_awaiting_ack == 0u) &&
	        (g_mission_state != MISSION_WAIT_UAV_READY))
	{
		uart_start_active_transmission();
	}
}

void uart_send_track_event(char event_code)
{
	char value[2];

	if((g_boot_sync_state != UART_BOOT_READY) ||
	   ((event_code != 'A') && (event_code != 'B') &&
	    (event_code != 'C') && (event_code != 'D')))
	{
		return;
	}
	value[0] = event_code;
	value[1] = '\0';
	(void)uart_queue_event("POS", value);
}

uint8_t uart_send_mission(uint8_t mission)
{
	uint8_t queued;

	if((g_boot_sync_state != UART_BOOT_READY) ||
	   (g_mission_state != MISSION_IDLE) ||
	   ((mission != 1u) && (mission != 2u)))
	{
		return 0u;
	}
	queued = uart_queue_event("MISSION", (mission == 1u) ? "1" : "2");
	if(queued != 0u)
	{
		g_mission_number = mission;
		g_mission_state = MISSION_WAIT_ACK;
		g_protocol_status = UART_PROTOCOL_WAIT_ACK;
	}
	return queued;
}

uint8_t uart_send_ping(void)
{
	if(g_boot_sync_state != UART_BOOT_READY)
	{
		return 0u;
	}
	return uart_queue_event("PING", "0");
}

uart_protocol_status_t uart_protocol_get_status(void)
{
	return g_protocol_status;
}

uint16_t uart_protocol_get_last_sequence(void)
{
	return g_last_sequence;
}

mission_state_t uart_mission_get_state(void)
{
	return g_mission_state;
}

uint8_t uart_mission_is_running(uint8_t mission)
{
	if(mission == 1u)
	{
		return (uint8_t)(g_mission_state == MISSION_RUNNING_1);
	}
	if(mission == 2u)
	{
		return (uint8_t)(g_mission_state == MISSION_RUNNING_2);
	}
	return 0u;
}

uart_boot_sync_state_t uart_boot_sync_get_state(void)
{
	return g_boot_sync_state;
}

uint8_t uart_boot_sync_is_ready(void)
{
	return (uint8_t)(g_boot_sync_state == UART_BOOT_READY);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	uint16_t next_head;

	if(huart->Instance != USART1)
	{
		return;
	}
	next_head = (uint16_t)((g_rx_head + 1u) % UART_RX_RING_SIZE);
	if(next_head == g_rx_tail)
	{
		g_rx_overflow = 1u;
	}
	else
	{
		g_rx_ring[g_rx_head] = g_rx_byte;
		g_rx_head = next_head;
	}
	HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1u);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	if(huart->Instance == USART1)
	{
		g_tx_busy = 0u;
		g_last_tx_tick = HAL_GetTick();
		if(g_mission_state == MISSION_WAIT_UAV_READY)
		{
			g_awaiting_ack = 0u;
		}
		else
		{
			g_awaiting_ack = 1u;
		}
	}
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if(huart->Instance == USART1)
	{
		g_protocol_status = UART_PROTOCOL_UART_ERROR;
		g_tx_busy = 0u;
		if((g_mission_state == MISSION_WAIT_ACK) ||
		   (g_mission_state == MISSION_WAIT_UAV_READY))
		{
			g_mission_state = MISSION_ERROR;
			g_active_valid = 0u;
			g_awaiting_ack = 0u;
		}
		else if(g_active_valid != 0u)
		{
			g_awaiting_ack = 1u;
			g_last_tx_tick = HAL_GetTick();
		}
		__HAL_UART_CLEAR_OREFLAG(&huart1);
		HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1u);
	}
}
