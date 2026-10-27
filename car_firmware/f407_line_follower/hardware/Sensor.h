#ifndef __SENSOR_H
#define __SENSOR_H

#include "stm32f4xx.h"                  // Device header
#include "stdint.h"

#define LINE_SENSOR_COUNT  8u

#define P1          (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_8) == GPIO_PIN_SET)
#define P2          (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == GPIO_PIN_SET)
#define P3          (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_7) == GPIO_PIN_SET)
#define P4          (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_6) == GPIO_PIN_SET)
#define P5          (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_8) == GPIO_PIN_SET)
#define P6          (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_9) == GPIO_PIN_SET)
#define P7          (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_10) == GPIO_PIN_SET)
#define P8          (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_11) == GPIO_PIN_SET)

/* GW Gray manual: parallel output is LOW on black and HIGH on white. */
#define LINE_SENSOR_ACTIVE_HIGH  0

typedef struct
{
	uint8_t raw_bits;
	int16_t position;
	int16_t correction;
	float left_target;
	float right_target;
	uint8_t active_count;
	uint8_t lost_line;
	/* Current line-shape mode: 0 = straight feature, 1 = curve feature. */
	uint8_t curve_segment;
	/* Nonzero while the controller is applying the curve-entry boost. */
	uint8_t curve_entry;
	/* Set after the second confirmed all-black sensor pattern. */
	uint8_t stop_requested;
	/* Nonzero only from the A start until the first B curve is confirmed. */
	uint8_t ab_segment;
} LineTrackState;

extern LineTrackState line_track_state;

void line_track_init(float straight_speed, float max_speed, float kp);
void line_track_update(LineTrackState *state);














#endif


