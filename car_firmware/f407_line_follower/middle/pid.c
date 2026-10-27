#include "pid.h"

PID_Controller pid_motor1;
PID_Controller pid_motor2;
PID_Controller pid_motor3;
PID_Controller pid_motor4;

static float clamp_float(float value, float min_value, float max_value)
{
	if(value < min_value)
	{
		return min_value;
	}
	if(value > max_value)
	{
		return max_value;
	}
	return value;
}

void PID_Init(PID_Controller *pid, float Kp, float Ki, float Kd,
              float output_min, float output_max)
{
	pid->Kp = Kp;
	pid->Ki = Ki;
	pid->Kd = Kd;
	pid->output_min = output_min;
	pid->output_max = output_max;
	pid->integral_min = output_min;
	pid->integral_max = output_max;
	pid->target_speed = 0.0f;
	PID_Reset(pid);
}

void PID_SetTarget(PID_Controller *pid, float target)
{
	pid->target_speed = target;
}

float PID_Calculate(PID_Controller *pid, float actual_speed)
{
	float derivative;
	float output;

	pid->error = pid->target_speed - actual_speed;
	pid->integral = clamp_float(pid->integral + pid->error,
	                            pid->integral_min, pid->integral_max);
	derivative = pid->error - pid->prev_error;

	output = pid->Kp * pid->error
	       + pid->Ki * pid->integral
	       + pid->Kd * derivative;

	pid->prev_error = pid->error;
	return clamp_float(output, pid->output_min, pid->output_max);
}

void PID_Reset(PID_Controller *pid)
{
	pid->error = 0.0f;
	pid->prev_error = 0.0f;
	pid->integral = 0.0f;
}
