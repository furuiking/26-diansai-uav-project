#ifndef HARDWARE_UART_PROTOCOL_H
#define HARDWARE_UART_PROTOCOL_H

#include <stdint.h>

typedef enum
{
	UART_PROTOCOL_OK = 0,
	UART_PROTOCOL_WAIT_COMPAT,
	UART_PROTOCOL_NACK,
	UART_PROTOCOL_ACK_TIMEOUT,
	UART_PROTOCOL_QUEUE_FULL,
	UART_PROTOCOL_RX_OVERFLOW,
	UART_PROTOCOL_UART_ERROR,
	UART_PROTOCOL_WAIT_ACK,
	UART_PROTOCOL_WAIT_UAV_READY,
	UART_PROTOCOL_READY_TIMEOUT
} uart_protocol_status_t;

typedef enum
{
	MISSION_IDLE = 0,
	MISSION_WAIT_ACK,
	MISSION_WAIT_UAV_READY,
	MISSION_RUNNING_1,
	MISSION_RUNNING_2,
	MISSION_ERROR
} mission_state_t;

typedef enum
{
	UART_BOOT_DELAY = 0,
	UART_BOOT_RESET_WAIT_ACK,
	UART_BOOT_WAIT_RPI_RESTART,
	UART_BOOT_PING_WAIT_ACK,
	UART_BOOT_READY,
	UART_BOOT_RESET_FAILED,
	UART_BOOT_PING_FAILED
} uart_boot_sync_state_t;

void uart_protocol_init(void);
void uart_protocol_process(void);
void uart_send_track_event(char event_code);
uint8_t uart_send_mission(uint8_t mission);
uint8_t uart_send_ping(void);
uart_protocol_status_t uart_protocol_get_status(void);
uint16_t uart_protocol_get_last_sequence(void);
mission_state_t uart_mission_get_state(void);
uint8_t uart_mission_is_running(uint8_t mission);
uart_boot_sync_state_t uart_boot_sync_get_state(void);
uint8_t uart_boot_sync_is_ready(void);

#endif
