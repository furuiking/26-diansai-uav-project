#include "stm32f4xx.h"
#include "tim.h"
#include "encoder.h"

static TIM_HandleTypeDef *const encoder_timers[ENCODER_MOTOR_NUM] =
{
	&htim1, /* front-left  */
	&htim2, /* rear-left   */
	&htim3, /* front-right */
	&htim4  /* rear-right  */
};

static uint16_t previous_counter[ENCODER_MOTOR_NUM] = {0};

volatile int16_t encoder_speed_counts[ENCODER_MOTOR_NUM] = {0};

static int16_t encoder_delta(uint16_t current_counter, uint16_t last_counter)
{
	int32_t delta = (int32_t)current_counter - (int32_t)last_counter;

	if(delta > 32767)
	{
		delta -= 65536;
	}
	else if(delta < -32768)
	{
		delta += 65536;
	}

	return (int16_t)delta;
}

void encoder_init(void)
{
	uint8_t motor;

	for(motor = 0; motor < ENCODER_MOTOR_NUM; motor++)
	{
		HAL_TIM_Encoder_Start(encoder_timers[motor], TIM_CHANNEL_ALL);
		previous_counter[motor] = (uint16_t)__HAL_TIM_GET_COUNTER(encoder_timers[motor]);
		encoder_speed_counts[motor] = 0;
	}
}

void encoder_sample(void)
{
	uint8_t motor;

	for(motor = 0; motor < ENCODER_MOTOR_NUM; motor++)
	{
		uint16_t current_counter = (uint16_t)__HAL_TIM_GET_COUNTER(encoder_timers[motor]);
		encoder_speed_counts[motor] = encoder_delta(current_counter, previous_counter[motor]);
		previous_counter[motor] = current_counter;
	}
}
