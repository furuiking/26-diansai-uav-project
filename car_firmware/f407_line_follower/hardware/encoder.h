#ifndef __ENCODER_H
#define __ENCODER_H

#include "stdint.h"

#define ENCODER_MOTOR_NUM 4U

typedef enum
{
	MOTOR_FRONT_LEFT = 0,
	MOTOR_REAR_LEFT,
	MOTOR_FRONT_RIGHT,
	MOTOR_REAR_RIGHT
} EncoderMotorIndex;

/* Signed encoder pulses measured during the latest 10 ms control period. */
extern volatile int16_t encoder_speed_counts[ENCODER_MOTOR_NUM];

void encoder_init(void);
void encoder_sample(void);

#endif
