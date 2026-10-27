#ifndef __MOTOR_H
#define __MOTOR_H

#include "stdint.h"

#define MOTOR_PWM_LIMIT      1000

void motor_init(void);
void motor_speed(int speedL,int speedR);
/* Order: front-left, rear-left, front-right, rear-right. */
void motor_speed4(int speed_front_left, int speed_rear_left,
                  int speed_front_right, int speed_rear_right);
void motor_brake_front(void);
void motor_stop(void);
void motor_set_enabled(uint8_t enabled);









#endif




