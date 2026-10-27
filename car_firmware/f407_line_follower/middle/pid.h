#ifndef __PID_H
#define __PID_H

typedef struct
{
	float Kp;
	float Ki;
	float Kd;
	float target_speed;
	float error;
	float prev_error;
	float integral;
	float output_max;
	float output_min;
	float integral_max;
	float integral_min;
} PID_Controller;

extern PID_Controller pid_motor1;
extern PID_Controller pid_motor2;
extern PID_Controller pid_motor3;
extern PID_Controller pid_motor4;

void PID_Init(PID_Controller *pid, float Kp, float Ki, float Kd,
              float output_min, float output_max);
void PID_SetTarget(PID_Controller *pid, float target);
float PID_Calculate(PID_Controller *pid, float actual_speed);
void PID_Reset(PID_Controller *pid);

#endif
