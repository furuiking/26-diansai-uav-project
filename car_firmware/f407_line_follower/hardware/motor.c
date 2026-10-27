
#include "stm32f4xx.h"                  // Device header
#include "motor.h"
#include "tim.h"

#define FRONT_DRIVER_STBY_PIN  GPIO_PIN_2
#define REAR_DRIVER_STBY_PIN   GPIO_PIN_7
#define DRIVER_STBY_PINS       (FRONT_DRIVER_STBY_PIN | REAR_DRIVER_STBY_PIN)


void motor_init(void)
{
	GPIO_InitTypeDef gpio_init = {0};

	__HAL_RCC_GPIOE_CLK_ENABLE();
	HAL_GPIO_WritePin(GPIOE, DRIVER_STBY_PINS, GPIO_PIN_RESET);
	gpio_init.Pin = DRIVER_STBY_PINS;
	gpio_init.Mode = GPIO_MODE_OUTPUT_PP;
	gpio_init.Pull = GPIO_NOPULL;
	gpio_init.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(GPIOE, &gpio_init);

	HAL_TIM_PWM_Start(&htim10,TIM_CHANNEL_1);		//左1
	HAL_TIM_PWM_Start(&htim9,TIM_CHANNEL_1);			//左2
	HAL_TIM_PWM_Start(&htim11,TIM_CHANNEL_1);		//右1
	HAL_TIM_PWM_Start(&htim12,TIM_CHANNEL_1);		//右2

	motor_stop();
	motor_set_enabled(1u);
}






void motor_speed(int speedL,int speedR)
{
	/* Left speed drives front-left/rear-left; right speed drives front-right/rear-right. */
	motor_speed4(speedL, speedL, speedR, speedR);
}

static uint16_t motor_abs_limit(int speed)
{
	if(speed < 0)
	{
		speed = -speed;
	}
	if(speed > MOTOR_PWM_LIMIT)
	{
		speed = MOTOR_PWM_LIMIT;
	}
	return (uint16_t)speed;
}

static void motor_set_one(TIM_HandleTypeDef *htim, uint32_t channel,
                          GPIO_TypeDef *in1_port, uint16_t in1_pin,
                          GPIO_TypeDef *in2_port, uint16_t in2_pin,
                          int speed)
{
	uint16_t pwm = motor_abs_limit(speed);

	if(speed < 0)
	{
		HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_SET);
	}
	else if(speed > 0)
	{
		HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_RESET);
	}
	else
	{
		HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_RESET);
	}

	__HAL_TIM_SET_COMPARE(htim, channel, pwm);
}

void motor_speed4(int speed_front_left, int speed_rear_left,
                  int speed_front_right, int speed_rear_right)
{
	/* Front driver board: channel A = front-left, channel B = front-right. */
	motor_set_one(&htim10, TIM_CHANNEL_1, GPIOE, GPIO_PIN_3, GPIOE, GPIO_PIN_4, speed_front_left);
	motor_set_one(&htim11, TIM_CHANNEL_1, GPIOE, GPIO_PIN_10, GPIOE, GPIO_PIN_12, speed_front_right);
	/* Rear driver board: channel A = rear-left, channel B = rear-right. */
	motor_set_one(&htim9, TIM_CHANNEL_1, GPIOE, GPIO_PIN_0, GPIOE, GPIO_PIN_1, speed_rear_left);
	motor_set_one(&htim12, TIM_CHANNEL_1, GPIOE, GPIO_PIN_5, GPIOE, GPIO_PIN_6, speed_rear_right);
}

void motor_brake_front(void)
{
	/* TB6612 short-brake mode: IN1/IN2 high while PWM is high. */
	HAL_GPIO_WritePin(GPIOE, GPIO_PIN_3 | GPIO_PIN_4 |
	                         GPIO_PIN_10 | GPIO_PIN_12,
	                  GPIO_PIN_SET);
	__HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, MOTOR_PWM_LIMIT);
	__HAL_TIM_SET_COMPARE(&htim11, TIM_CHANNEL_1, MOTOR_PWM_LIMIT);
	motor_set_one(&htim9, TIM_CHANNEL_1,
	              GPIOE, GPIO_PIN_0, GPIOE, GPIO_PIN_1, 0);
	motor_set_one(&htim12, TIM_CHANNEL_1,
	              GPIOE, GPIO_PIN_5, GPIOE, GPIO_PIN_6, 0);
}

void motor_stop(void)
{
	motor_speed4(0, 0, 0, 0);
}

void motor_set_enabled(uint8_t enabled)
{
	if(enabled == 0u)
	{
		motor_stop();
	}

	HAL_GPIO_WritePin(GPIOE, DRIVER_STBY_PINS,
	                  (enabled != 0u) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}


