#include "Sensor.h"
#include "encoder.h"
#include "motor.h"
#include "uart.h"

/*
 * The WHEELTEC motor manual lists both 13 ppr and 500 ppr encoders.
 * Therefore a raw encoder count cannot be used as a universal low-speed
 * target.  The line tracker outputs normalized wheel commands; this file
 * converts them to conservative PWM and limits the change every 10 ms.
 */
#define LINE_STRAIGHT_SPEED    0.70f
#define LINE_MAX_SPEED         1.0f
#define LINE_KP                0.001f

#define START_KEY_PORT         GPIOC
#define START_KEY_PIN          GPIO_PIN_13
#define START_KEY_DEBOUNCE     3u

#define RUN_KEY_PORT           GPIOC
#define RUN_KEY_PIN            GPIO_PIN_5
#define RUN_KEY_DEBOUNCE       3u

#define TASK2_KEY_PORT         GPIOD
#define TASK2_KEY_PIN          GPIO_PIN_3
#define TASK2_KEY_DEBOUNCE     3u

#define STRAIGHT_PWM_MAX       153
#define STRAIGHT_COMMAND_MAX   0.70f
#define CURVE_PWM_MAX          195
#define PWM_MIN_RUNNING        78
#define START_BOOST_PWM        150
#define COMMAND_ABS_MAX        1.05f
#define START_BOOST_CYCLES     25u
#define START_OPEN_LOOP_CYCLES 2u
#define START_SYNC_GAIN        4
#define START_SYNC_TRIM_MAX    24
#define START_STEER_GAIN       60.0f
#define START_STEER_TRIM_MAX   18
#define STRAIGHT_SYNC_GAIN     3
#define STRAIGHT_SYNC_TRIM_MAX 12
#define STRAIGHT_SYNC_SLEW     2
#define STRAIGHT_PWM_RAMP_STEP 4
#define CURVE_PWM_RAMP_STEP    6
#define FINISH_BRAKE_CYCLES    30u

static uint8_t tracking_started = 0u;
static uint8_t start_key_press_count = 0u;
static uint8_t start_key_latched = 0u;
static uint8_t run_key_press_count = 0u;
static uint8_t run_key_latched = 0u;
static uint8_t task2_key_press_count = 0u;
static uint8_t task2_key_latched = 0u;
static int16_t applied_pwm[ENCODER_MOTOR_NUM] = {0};
static uint8_t start_boost_count = 0u;
static uint8_t finish_brake_count = 0u;
static int16_t straight_sync_trim = 0;

static int16_t clamp_pwm(int16_t value)
{
	if(value > MOTOR_PWM_LIMIT)
	{
		return MOTOR_PWM_LIMIT;
	}
	if(value < -MOTOR_PWM_LIMIT)
	{
		return -MOTOR_PWM_LIMIT;
	}
	return value;
}

static int16_t clamp_range(int16_t value, int16_t min_value, int16_t max_value)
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

static int16_t encoder_count_abs(int16_t value)
{
	int32_t magnitude = value;

	if(magnitude < 0)
	{
		magnitude = -magnitude;
	}
	if(magnitude > 32767)
	{
		magnitude = 32767;
	}
	return (int16_t)magnitude;
}

static int16_t ramp_pwm(int16_t current, int16_t target, int16_t step)
{
	int16_t delta;

	/* Force one zero-PWM control period before changing direction. */
	if(((current > 0) && (target < 0)) ||
	   ((current < 0) && (target > 0)))
	{
		target = 0;
	}
	delta = (int16_t)(target - current);

	if(delta > step)
	{
		return (int16_t)(current + step);
	}
	if(delta < -step)
	{
		return (int16_t)(current - step);
	}
	return target;
}

static void start_key_init(void)
{
	GPIO_InitTypeDef gpio_init = {0};

	__HAL_RCC_GPIOC_CLK_ENABLE();
	__HAL_RCC_GPIOD_CLK_ENABLE();
	gpio_init.Pin = START_KEY_PIN;
	gpio_init.Mode = GPIO_MODE_INPUT;
	gpio_init.Pull = GPIO_PULLUP;
	gpio_init.Speed = GPIO_SPEED_FREQ_LOW;
	HAL_GPIO_Init(START_KEY_PORT, &gpio_init);
	gpio_init.Pin = RUN_KEY_PIN;
	HAL_GPIO_Init(RUN_KEY_PORT, &gpio_init);
	gpio_init.Pin = TASK2_KEY_PIN;
	HAL_GPIO_Init(TASK2_KEY_PORT, &gpio_init);

	tracking_started = 0u;
	start_key_press_count = 0u;
	start_key_latched = 0u;
	run_key_press_count = 0u;
	run_key_latched = 0u;
	task2_key_press_count = 0u;
	task2_key_latched = 0u;
}

static void start_key_update(void)
{
	if((tracking_started != 0u) ||
	   (uart_mission_get_state() != MISSION_IDLE))
	{
		return;
	}

	if(HAL_GPIO_ReadPin(START_KEY_PORT, START_KEY_PIN) == GPIO_PIN_RESET)
	{
		if(start_key_press_count < START_KEY_DEBOUNCE)
		{
			start_key_press_count++;
		}

		if((start_key_press_count >= START_KEY_DEBOUNCE) &&
		   (start_key_latched == 0u))
		{
			start_key_latched = 1u;
			(void)uart_send_mission(1u);
		}
	}
	else
	{
		start_key_press_count = 0u;
		start_key_latched = 0u;
	}
}

static void run_key_update(void)
{
	if((tracking_started != 0u) ||
	   (uart_mission_get_state() != MISSION_IDLE))
	{
		return;
	}

	if(HAL_GPIO_ReadPin(RUN_KEY_PORT, RUN_KEY_PIN) == GPIO_PIN_RESET)
	{
		if(run_key_press_count < RUN_KEY_DEBOUNCE)
		{
			run_key_press_count++;
		}
		if((run_key_press_count >= RUN_KEY_DEBOUNCE) &&
		   (run_key_latched == 0u))
		{
			run_key_latched = 1u;
			tracking_started = 1u;
			start_boost_count = START_BOOST_CYCLES;
		}
	}
	else
	{
		run_key_press_count = 0u;
		run_key_latched = 0u;
	}
}

static void task2_key_update(void)
{
	if((tracking_started != 0u) ||
	   (uart_mission_get_state() != MISSION_IDLE))
	{
		return;
	}

	if(HAL_GPIO_ReadPin(TASK2_KEY_PORT, TASK2_KEY_PIN) == GPIO_PIN_RESET)
	{
		if(task2_key_press_count < TASK2_KEY_DEBOUNCE)
		{
			task2_key_press_count++;
		}
		if((task2_key_press_count >= TASK2_KEY_DEBOUNCE) &&
		   (task2_key_latched == 0u))
		{
			task2_key_latched = 1u;
			(void)uart_send_mission(2u);
		}
	}
	else
	{
		task2_key_press_count = 0u;
		task2_key_latched = 0u;
	}
}

static int16_t command_to_pwm(float command, uint8_t curve_mode)
{
	float magnitude = command;
	float scale;
	int16_t pwm;

	if(magnitude < 0.0f)
	{
		magnitude = -magnitude;
	}
	if(magnitude > COMMAND_ABS_MAX)
	{
		magnitude = COMMAND_ABS_MAX;
	}

	scale = (curve_mode != 0u) ? (float)CURVE_PWM_MAX :
								 (float)STRAIGHT_PWM_MAX / STRAIGHT_COMMAND_MAX;
	pwm = (int16_t)(magnitude * scale + 0.5f);
	if((magnitude > 0.001f) && (pwm < PWM_MIN_RUNNING))
	{
		pwm = PWM_MIN_RUNNING;
	}
	return clamp_pwm(pwm);
}

void time_10ms(void)
{
	int16_t target_pwm[ENCODER_MOTOR_NUM];
	int16_t output_pwm[ENCODER_MOTOR_NUM];
	int16_t drive_left_pwm;
	int16_t drive_right_pwm;
	int16_t straight_speed_error;
	int16_t target_sync_trim;
	float motor_target[ENCODER_MOTOR_NUM];
	float straight_target_difference;
	uint8_t curve_mode;
	uint8_t motor;

	/* Keep sampling available for diagnostics and future wheel synchronization. */
	encoder_sample();
	if(uart_boot_sync_is_ready() == 0u)
	{
		tracking_started = 0u;
		start_key_press_count = 0u;
		run_key_press_count = 0u;
		task2_key_press_count = 0u;
		start_key_latched = (uint8_t)(HAL_GPIO_ReadPin(
		                    START_KEY_PORT, START_KEY_PIN) == GPIO_PIN_RESET);
		run_key_latched = (uint8_t)(HAL_GPIO_ReadPin(
		                  RUN_KEY_PORT, RUN_KEY_PIN) == GPIO_PIN_RESET);
		task2_key_latched = (uint8_t)(HAL_GPIO_ReadPin(
		                    TASK2_KEY_PORT, TASK2_KEY_PIN) == GPIO_PIN_RESET);
		start_boost_count = 0u;
		finish_brake_count = 0u;
		straight_sync_trim = 0;
		for(motor = 0u; motor < ENCODER_MOTOR_NUM; motor++)
		{
			applied_pwm[motor] = 0;
		}
		motor_stop();
		return;
	}
	run_key_update();
	start_key_update();
	task2_key_update();
	if((tracking_started == 0u) &&
	   ((uart_mission_is_running(1u) != 0u) ||
	    (uart_mission_is_running(2u) != 0u)))
	{
		/* Only a matching READY,MISSION:n may start a remote task. */
		tracking_started = 1u;
		start_boost_count = START_BOOST_CYCLES;
	}

	if(tracking_started == 0u)
	{
		start_boost_count = 0u;
		finish_brake_count = 0u;
		straight_sync_trim = 0;
		for(motor = 0u; motor < ENCODER_MOTOR_NUM; motor++)
		{
			applied_pwm[motor] = 0;
		}
		motor_stop();
		return;
	}

	line_track_update(&line_track_state);
	if(line_track_state.stop_requested != 0u)
	{
		for(motor = 0u; motor < ENCODER_MOTOR_NUM; motor++)
		{
			applied_pwm[motor] = 0;
		}
		if(finish_brake_count < FINISH_BRAKE_CYCLES)
		{
			motor_brake_front();
			finish_brake_count++;
		}
		else
		{
			motor_stop();
		}
		return;
	}
	finish_brake_count = 0u;
	if(start_boost_count > 0u)
	{
		int16_t left_pwm = START_BOOST_PWM;
		int16_t right_pwm = START_BOOST_PWM;

		/* Use equal PWM only long enough to overcome tyre/caster static friction. */
		if(start_boost_count <= (START_BOOST_CYCLES - START_OPEN_LOOP_CYCLES))
		{
			int16_t speed_error;
			int16_t sync_trim;
			int16_t steer_trim;

			speed_error = (int16_t)(encoder_count_abs(
			              encoder_speed_counts[MOTOR_FRONT_LEFT]) -
			              encoder_count_abs(
			              encoder_speed_counts[MOTOR_FRONT_RIGHT]));
			sync_trim = clamp_range((int16_t)(speed_error * START_SYNC_GAIN),
			                        -START_SYNC_TRIM_MAX,
			                         START_SYNC_TRIM_MAX);
			steer_trim = clamp_range((int16_t)(
			             (line_track_state.left_target -
			              line_track_state.right_target) * START_STEER_GAIN),
			                         -START_STEER_TRIM_MAX,
			                          START_STEER_TRIM_MAX);
			left_pwm = clamp_pwm((int16_t)(START_BOOST_PWM - sync_trim +
			                                  steer_trim));
			right_pwm = clamp_pwm((int16_t)(START_BOOST_PWM + sync_trim -
			                                   steer_trim));
		}
		applied_pwm[MOTOR_FRONT_LEFT] = left_pwm;
		applied_pwm[MOTOR_REAR_LEFT] = 0;
		applied_pwm[MOTOR_FRONT_RIGHT] = right_pwm;
		applied_pwm[MOTOR_REAR_RIGHT] = 0;
		motor_speed4(left_pwm, 0, right_pwm, 0);
		start_boost_count--;
		return;
	}
	curve_mode = (uint8_t)(line_track_state.curve_segment != 0u);
	motor_target[MOTOR_FRONT_LEFT] = line_track_state.left_target;
	motor_target[MOTOR_REAR_LEFT] = 0.0f;
	motor_target[MOTOR_FRONT_RIGHT] = line_track_state.right_target;
	motor_target[MOTOR_REAR_RIGHT] = 0.0f;

	for(motor = 0u; motor < ENCODER_MOTOR_NUM; motor++)
	{
		uint8_t reverse = (uint8_t)(motor_target[motor] < 0.0f);
		target_pwm[motor] = command_to_pwm(motor_target[motor], curve_mode);
		if(reverse != 0u)
		{
			target_pwm[motor] = (int16_t)(-target_pwm[motor]);
		}
		output_pwm[motor] = ramp_pwm(applied_pwm[motor], target_pwm[motor],
		                             (curve_mode != 0u) ? CURVE_PWM_RAMP_STEP :
		                                                   STRAIGHT_PWM_RAMP_STEP);
		applied_pwm[motor] = output_pwm[motor];
	}

	/* Keep equal straight-line targets at equal measured wheel speed. */
	straight_target_difference = motor_target[MOTOR_FRONT_LEFT] -
	                             motor_target[MOTOR_FRONT_RIGHT];
	if((curve_mode == 0u) &&
	   (line_track_state.lost_line == 0u) &&
	   (motor_target[MOTOR_FRONT_LEFT] > 0.0f) &&
	   (motor_target[MOTOR_FRONT_RIGHT] > 0.0f) &&
	   (straight_target_difference > -0.001f) &&
	   (straight_target_difference < 0.001f))
	{
		straight_speed_error = (int16_t)(encoder_count_abs(
		                       encoder_speed_counts[MOTOR_FRONT_LEFT]) -
		                       encoder_count_abs(
		                       encoder_speed_counts[MOTOR_FRONT_RIGHT]));
		target_sync_trim = clamp_range((int16_t)(straight_speed_error *
		                                     STRAIGHT_SYNC_GAIN),
		                              -STRAIGHT_SYNC_TRIM_MAX,
		                               STRAIGHT_SYNC_TRIM_MAX);
	}
	else
	{
		target_sync_trim = 0;
	}
	straight_sync_trim = ramp_pwm(straight_sync_trim, target_sync_trim,
	                              STRAIGHT_SYNC_SLEW);
	drive_left_pwm = clamp_pwm((int16_t)(output_pwm[MOTOR_FRONT_LEFT] -
	                                      straight_sync_trim));
	drive_right_pwm = clamp_pwm((int16_t)(output_pwm[MOTOR_FRONT_RIGHT] +
	                                       straight_sync_trim));

	motor_speed4(drive_left_pwm,
	             0,
	             drive_right_pwm,
	             0);
}

void control_init(void)
{
	uint8_t motor;

	start_key_init();
	start_boost_count = 0u;
	finish_brake_count = 0u;
	straight_sync_trim = 0;
	for(motor = 0u; motor < ENCODER_MOTOR_NUM; motor++)
	{
		applied_pwm[motor] = 0;
	}

	line_track_init(LINE_STRAIGHT_SPEED, LINE_MAX_SPEED, LINE_KP);
}
