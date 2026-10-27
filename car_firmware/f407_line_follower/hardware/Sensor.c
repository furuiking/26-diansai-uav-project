#include "Sensor.h"
#include "uart.h"

#define LOST_LINE_HOLD_SAMPLES       6u
#define LOST_LINE_SEARCH_SPEED       0.60f
#define LOST_LINE_RIGHT_SEARCH_SPEED 0.80f
#define LOST_LINE_CURVE_RIGHT_SEARCH_SPEED 1.05f
#define START_LOST_SEARCH_SPEED      0.40f

/* A curve is detected from a sustained edge sensor pattern. */
#define CURVE_FEATURE_SAMPLES        2u
#define STRAIGHT_FEATURE_SAMPLES     4u
#define CURVE_ARM_STRAIGHT_SAMPLES   20u
#define CURVE_ENTRY_BOOST_SAMPLES    20u
#define CURVE_EXIT_DAMP_SAMPLES      40u
#define CURVE_EXIT_COUNTER_STEER     0.18f
#define CURVE_POSITION_ON            1000
#define CURVE_SIDE_POSITION_ON       500
#define CURVE_SINGLE_RIGHT_ON        1500
#define STRAIGHT_POSITION_RIGHT_OFF  1100
#define STRAIGHT_POSITION_LEFT_OFF  -2000
#define CURVE_STEER_MIN              0.12f
#define CURVE_STEER_ENTRY_MIN        0.18f
#define CURVE_STEER_MAX              0.30f
#define STRAIGHT_ERROR_DEADBAND      250
#define LINE_POSITION_FILTER_ALPHA   0.18f
#define LINE_PID_KP                  0.160f
#define LINE_PID_KI                  0.00008f
#define LINE_PID_KD                  0.008f
#define LINE_PID_INTEGRAL_LIMIT      12.0f
#define LINE_PID_INTEGRAL_DECAY      0.85f
#define LINE_PID_D_FILTER_ALPHA      0.15f
#define LINE_PID_REVERSE_CONFIRM     4u
#define STRAIGHT_STEER_MAX           0.150f
#define STRAIGHT_STEER_SLEW          0.008f
#define ALL_BLACK_DEBOUNCE_SAMPLES   1u
#define FINISH_LINE_DEBOUNCE_SAMPLES 1u
#define START_MARKER_REARM_SAMPLES   50u
#define START_MARKER_REARM_ACTIVE    6u
#define FINISH_LINE_MIN_ACTIVE_COUNT 8u
/* Minimum interval between B/C/D curve-transition events: 400 x 10 ms = 4 s. */
#define ROUTE_EVENT_INTERVAL_SAMPLES 400u

LineTrackState line_track_state = {0};

/* Targets are normalized wheel commands, not raw encoder counts. */
static float g_straight_speed = 0.70f;
static float g_max_speed = 1.0f;
static float g_kp = 0.01f;
static float g_straight_steer = 0.0f;
static float g_pid_filtered_position = 0.0f;
static float g_pid_integral = 0.0f;
static float g_pid_previous_error = 0.0f;
static float g_pid_filtered_derivative = 0.0f;
static uint8_t g_pid_position_initialized = 0u;
static int8_t g_pid_command_direction = 0;
static int8_t g_pid_pending_direction = 0;
static uint8_t g_pid_direction_count = 0u;
static int16_t g_last_position = 0;
static float g_last_left_target = 0.0f;
static float g_last_right_target = 0.0f;
static uint8_t g_lost_line_samples = 0;
static uint8_t g_has_seen_line = 0;
static uint8_t g_curve_mode = 0;
static uint8_t g_curve_feature_count = 0;
static uint8_t g_straight_feature_count = 0;
static uint8_t g_curve_detection_armed = 0;
static uint8_t g_curve_arm_straight_count = 0;
static uint8_t g_curve_entry_samples = 0;
static uint8_t g_curve_exit_damp_samples = 0;
static uint8_t g_all_black_count = 0;
static uint16_t g_all_black_rearm_count = 0;
static uint8_t g_all_black_latched = 0;
static uint8_t g_all_black_events = 0;
static uint8_t g_route_marker_events = 0;
static uint16_t g_route_event_interval = 0u;
static uint8_t g_finish_line_armed = 0;
static uint8_t g_stop_requested = 0;
static uint8_t g_ab_segment_active = 1u;

static void line_sensor_gpio_init(void)
{
	GPIO_InitTypeDef gpio_init = {0};

	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_GPIOC_CLK_ENABLE();
	__HAL_RCC_GPIOD_CLK_ENABLE();

	gpio_init.Mode = GPIO_MODE_INPUT;
	gpio_init.Pull = GPIO_PULLUP;
	gpio_init.Speed = GPIO_SPEED_FREQ_LOW;

	gpio_init.Pin = GPIO_PIN_8 | GPIO_PIN_15;
	HAL_GPIO_Init(GPIOA, &gpio_init);
	gpio_init.Pin = GPIO_PIN_6 | GPIO_PIN_7;
	HAL_GPIO_Init(GPIOC, &gpio_init);
	gpio_init.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11;
	HAL_GPIO_Init(GPIOD, &gpio_init);
}

static float clamp_speed(float value, float min_value, float max_value)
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

static float slew_value(float current, float target, float step)
{
	if(target > (current + step))
	{
		return current + step;
	}
	if(target < (current - step))
	{
		return current - step;
	}
	return target;
}

static void line_pid_reset(void)
{
	g_pid_filtered_position = 0.0f;
	g_pid_integral = 0.0f;
	g_pid_previous_error = 0.0f;
	g_pid_filtered_derivative = 0.0f;
	g_pid_position_initialized = 0u;
	g_pid_command_direction = 0;
	g_pid_pending_direction = 0;
	g_pid_direction_count = 0u;
	g_straight_steer = 0.0f;
}

static float line_pid_update(int16_t position)
{
	float filtered_position;
	float error;
	float derivative;
	float target_output;
	int8_t requested_direction;

	/* Filter the 8-bit sensor position before calculating the control error. */
	if(g_pid_position_initialized == 0u)
	{
		g_pid_filtered_position = (float)position;
		g_pid_position_initialized = 1u;
	}
	else
	{
		g_pid_filtered_position += LINE_POSITION_FILTER_ALPHA *
		                          ((float)position - g_pid_filtered_position);
	}
	filtered_position = g_pid_filtered_position;

	/* Use a continuous dead zone so the correction does not jump at its edge. */
	if(filtered_position > (float)STRAIGHT_ERROR_DEADBAND)
	{
		error = (filtered_position - (float)STRAIGHT_ERROR_DEADBAND) /
		        (3500.0f - (float)STRAIGHT_ERROR_DEADBAND);
	}
	else if(filtered_position < -(float)STRAIGHT_ERROR_DEADBAND)
	{
		error = (filtered_position + (float)STRAIGHT_ERROR_DEADBAND) /
		        (3500.0f - (float)STRAIGHT_ERROR_DEADBAND);
	}
	else
	{
		error = 0.0f;
	}

	if((error != 0.0f) &&
	   (((g_pid_integral > 0.0f) && (error < 0.0f)) ||
	    ((g_pid_integral < 0.0f) && (error > 0.0f))))
	{
		/* Remove stored bias before integrating in the opposite direction. */
		g_pid_integral *= 0.25f;
	}
	if(error == 0.0f)
	{
		/* Do not hold an old bias after the line has returned to the center. */
		g_pid_integral *= LINE_PID_INTEGRAL_DECAY;
	}
	else
	{
		g_pid_integral += error;
	}
	if(g_pid_integral > LINE_PID_INTEGRAL_LIMIT)
	{
		g_pid_integral = LINE_PID_INTEGRAL_LIMIT;
	}
	else if(g_pid_integral < -LINE_PID_INTEGRAL_LIMIT)
	{
		g_pid_integral = -LINE_PID_INTEGRAL_LIMIT;
	}

	derivative = error - g_pid_previous_error;
	g_pid_filtered_derivative =
		(LINE_PID_D_FILTER_ALPHA * derivative) +
		((1.0f - LINE_PID_D_FILTER_ALPHA) * g_pid_filtered_derivative);
	g_pid_previous_error = error;

	if(error == 0.0f)
	{
		/* Prevent derivative kick from steering away from a centered line. */
		target_output = 0.0f;
	}
	else
	{
		target_output = (LINE_PID_KP * error) +
		              (LINE_PID_KI * g_pid_integral) +
		              (LINE_PID_KD * g_pid_filtered_derivative);
		if((target_output * error) < 0.0f)
		{
			/* Damping may not command a turn opposite to the measured error. */
			target_output = 0.0f;
		}
	}
	target_output = clamp_speed(target_output,
	                            -STRAIGHT_STEER_MAX,
	                            STRAIGHT_STEER_MAX);

	/* Require several consecutive samples before reversing steering direction. */
	requested_direction = (target_output > 0.001f) ? 1 :
	                      ((target_output < -0.001f) ? -1 : 0);
	if(requested_direction == 0)
	{
		g_pid_pending_direction = 0;
		g_pid_direction_count = 0u;
	}
	else if((g_pid_command_direction != 0) &&
	        (requested_direction != g_pid_command_direction))
	{
		if(g_pid_pending_direction != requested_direction)
		{
			g_pid_pending_direction = requested_direction;
			g_pid_direction_count = 1u;
		}
		else if(g_pid_direction_count < LINE_PID_REVERSE_CONFIRM)
		{
			g_pid_direction_count++;
		}
		if(g_pid_direction_count < LINE_PID_REVERSE_CONFIRM)
		{
			target_output = 0.0f;
		}
		else
		{
			g_pid_command_direction = requested_direction;
			g_pid_pending_direction = 0;
			g_pid_direction_count = 0u;
		}
	}
	else
	{
		g_pid_command_direction = requested_direction;
		g_pid_pending_direction = 0;
		g_pid_direction_count = 0u;
	}

	/* Limit both normal corrections and direction reversals to one 10 ms step. */
	g_straight_steer = slew_value(g_straight_steer,
	                              target_output,
	                              STRAIGHT_STEER_SLEW);
	return g_straight_steer;
}

static float curve_steer_command(int16_t position)
{
	float curve_error = (float)position;
	float steer;

	/* Both course arcs are clockwise right turns with a 75 cm radius. */
	if(curve_error < 0.0f)
	{
		curve_error = 0.0f;
	}
	steer = CURVE_STEER_MIN +
	        ((CURVE_STEER_MAX - CURVE_STEER_MIN) * curve_error / 3500.0f);
	if((g_curve_entry_samples > 0u) && (steer < CURVE_STEER_ENTRY_MIN))
	{
		steer = CURVE_STEER_ENTRY_MIN;
	}
	return clamp_speed(steer, CURVE_STEER_MIN, CURVE_STEER_MAX);
}

static uint8_t sensor_active(uint32_t raw)
{
	uint8_t on = (raw != 0u) ? 1u : 0u;

#if LINE_SENSOR_ACTIVE_HIGH
	return on;
#else
	return (uint8_t)(!on);
#endif
}

static uint8_t line_track_is_horizontal(const uint8_t *sensor,
                                        uint8_t active_count)
{
	uint8_t left_half = (uint8_t)(sensor[0] + sensor[1] +
	                                sensor[2] + sensor[3]);
	uint8_t right_half = (uint8_t)(sensor[4] + sensor[5] +
	                                 sensor[6] + sensor[7]);
	uint8_t center_count = (uint8_t)(sensor[2] + sensor[3] +
	                                sensor[4] + sensor[5]);

	/* Accept an oblique crossing of A, but require the pattern to span both halves. */
	return (uint8_t)((active_count >= FINISH_LINE_MIN_ACTIVE_COUNT) &&
	                 (left_half != 0u) &&
	                 (right_half != 0u) &&
	                 (center_count >= 2u));
}

static void line_track_update_all_black(uint8_t horizontal_line,
                                        uint8_t active_count)
{
	(void)horizontal_line;

	/* The first 0xFF pattern is the A start line. */
	if(g_all_black_events == 0u)
	{
		if(active_count == LINE_SENSOR_COUNT)
		{
			if(g_all_black_count < ALL_BLACK_DEBOUNCE_SAMPLES)
			{
				g_all_black_count++;
			}
			if(g_all_black_count >= ALL_BLACK_DEBOUNCE_SAMPLES)
			{
				g_all_black_events = 1u;
				g_all_black_latched = 1u;
				g_all_black_rearm_count = 0u;
			}
		}
		else
		{
			g_all_black_count = 0u;
		}
		return;
	}

	/* Do not accept the same physical start line twice. */
	if(g_all_black_latched != 0u)
	{
		if(active_count < START_MARKER_REARM_ACTIVE)
		{
			if(g_all_black_rearm_count < START_MARKER_REARM_SAMPLES)
			{
				g_all_black_rearm_count++;
			}
			if(g_all_black_rearm_count >= START_MARKER_REARM_SAMPLES)
			{
				g_all_black_latched = 0u;
			}
		}
		else
		{
			g_all_black_rearm_count = 0u;
		}
	}

	/* Only the all-black A line after confirmed DA entry may finish the route. */
	if((g_finish_line_armed != 0u) &&
	   (g_all_black_latched == 0u) &&
	   (active_count == LINE_SENSOR_COUNT))
	{
		if(g_all_black_count < FINISH_LINE_DEBOUNCE_SAMPLES)
		{
			g_all_black_count++;
		}
		if(g_all_black_count >= FINISH_LINE_DEBOUNCE_SAMPLES)
		{
			g_all_black_events = 2u;
			g_finish_line_armed = 0u;
			g_stop_requested = 1u;
			uart_send_track_event('A');
		}
	}
	else
	{
		g_all_black_count = 0u;
	}
}

static void line_track_update_route_event_timer(void)
{
	if(g_route_event_interval > 0u)
	{
		g_route_event_interval--;
	}
}

static void line_track_update_route_transition(uint8_t entering_curve)
{
	static const char events[3] = {'B', 'C', 'D'};
	static const uint8_t expected_curve_state[3] = {1u, 0u, 1u};

	/* B = first curve entry, C = first curve exit, D = second curve entry. */
	if((g_all_black_events == 0u) ||
	   (g_route_event_interval != 0u) ||
	   (g_route_marker_events >= (uint8_t)sizeof(events)) ||
	   (entering_curve != expected_curve_state[g_route_marker_events]))
	{
		return;
	}

	uart_send_track_event(events[g_route_marker_events]);
	g_route_marker_events++;
	g_route_event_interval = ROUTE_EVENT_INTERVAL_SAMPLES;
}

static void line_track_update_finish_arm(void)
{
	if((g_route_marker_events != 3u) ||
	   (g_finish_line_armed != 0u) ||
	   (g_stop_requested != 0u))
	{
		return;
	}

	/* D is emitted only on the second confirmed curve entry (DA). */
	g_finish_line_armed = 1u;
}

static uint8_t line_track_curve_feature(const uint8_t *sensor,
                                      uint8_t active_count,
                                      int16_t position)
{
	uint8_t right_edge = (uint8_t)(sensor[6] + sensor[7]);
	uint8_t right_side = (uint8_t)(sensor[5] + sensor[6] + sensor[7]);
	uint8_t left_side = (uint8_t)(sensor[0] + sensor[1] + sensor[2]);

	if(active_count == 0u)
	{
		return 0u;
	}

	/* A->B->C->D->A is clockwise, so both course curves turn right. */
	if((right_edge != 0u) && (position >= CURVE_POSITION_ON))
	{
		return 1u;
	}
	/*
	 * At a tangential curve entrance the line first reaches P6 alone.  Waiting
	 * for P7/P8 lets the long chassis continue straight past the DA arc.
	 */
	if((right_side != 0u) &&
	   (left_side == 0u) &&
	   (position >= CURVE_SINGLE_RIGHT_ON))
	{
		return 1u;
	}
	if((right_side >= 2u) &&
	   (right_side > (uint8_t)(left_side + 1u)) &&
	   (position >= CURVE_SIDE_POSITION_ON))
	{
		return 1u;
	}
	return 0u;
}

static uint8_t line_track_straight_feature(const uint8_t *sensor,
	                                          uint8_t active_count,
	                                          int16_t position)
{
	uint8_t right_edge = (uint8_t)(sensor[6] + sensor[7]);
	uint8_t center_count = (uint8_t)(sensor[2] + sensor[3] +
	                                 sensor[4] + sensor[5]);

	/*
	 * At a clockwise-curve exit the line moves from the right edge through
	 * P6/P5 toward P4/P3.  Requiring only P4+P5 kept the car turning after it
	 * had already reached the straight.  Still require two centre-zone sensors
	 * so one noisy centre sample inside the arc cannot end curve mode.
	 */
	if(active_count < 2u || right_edge != 0u || center_count < 2u)
	{
		return 0u;
	}
	return (uint8_t)((position <= STRAIGHT_POSITION_RIGHT_OFF) &&
	                 (position >= STRAIGHT_POSITION_LEFT_OFF));
}

static void line_track_update_shape(const uint8_t *sensor,
                                   uint8_t active_count,
                                   int16_t position,
                                   uint8_t curve_feature)
{
	uint8_t straight_feature = line_track_straight_feature(sensor, active_count, position);

	if(g_curve_mode == 0u)
	{
		g_straight_feature_count = 0u;
		if(curve_feature != 0u)
		{
			if(g_curve_feature_count < CURVE_FEATURE_SAMPLES)
			{
				g_curve_feature_count++;
			}
			if(g_curve_feature_count >= CURVE_FEATURE_SAMPLES)
			{
				g_curve_mode = 1u;
				/* The first confirmed right curve is point B; restore normal speed now. */
				g_ab_segment_active = 0u;
				line_track_update_route_transition(1u);
				g_curve_entry_samples = CURVE_ENTRY_BOOST_SAMPLES;
				g_curve_exit_damp_samples = 0u;
				g_curve_feature_count = 0u;
				line_pid_reset();
			}
		}
		else
		{
			g_curve_feature_count = 0u;
		}
	}
	else
	{
		g_curve_feature_count = 0u;
		if((g_curve_entry_samples == 0u) && (straight_feature != 0u))
		{
			if(g_straight_feature_count < STRAIGHT_FEATURE_SAMPLES)
			{
				g_straight_feature_count++;
			}
			if(g_straight_feature_count >= STRAIGHT_FEATURE_SAMPLES)
			{
				g_curve_mode = 0u;
				line_track_update_route_transition(0u);
				g_straight_feature_count = 0u;
				line_pid_reset();
				g_curve_exit_damp_samples = CURVE_EXIT_DAMP_SAMPLES;
			}
		}
		else
		{
			g_straight_feature_count = 0u;
		}
	}
}

void line_track_init(float straight_speed, float max_speed, float kp)
{
	line_sensor_gpio_init();

	g_straight_speed = straight_speed;
	g_max_speed = max_speed;
	g_kp = kp;
	line_pid_reset();
	g_last_position = 0;
	g_last_left_target = 0.0f;
	g_last_right_target = 0.0f;
	g_lost_line_samples = 0;
	g_has_seen_line = 0;
	g_curve_mode = 0;
	g_curve_feature_count = 0;
	g_straight_feature_count = 0;
	g_curve_detection_armed = 0;
	g_curve_arm_straight_count = 0;
	g_curve_entry_samples = 0;
	g_curve_exit_damp_samples = 0;
	g_all_black_count = 0;
	g_all_black_rearm_count = 0;
	g_all_black_latched = 0;
	g_all_black_events = 0;
	g_route_marker_events = 0;
	g_route_event_interval = 0u;
	g_finish_line_armed = 0;
	g_stop_requested = 0;
	g_ab_segment_active = 1u;
	line_track_state.raw_bits = 0;
	line_track_state.position = 0;
	line_track_state.correction = 0;
	line_track_state.left_target = 0.0f;
	line_track_state.right_target = 0.0f;
	line_track_state.active_count = 0;
	line_track_state.lost_line = 0;
	line_track_state.curve_segment = 0;
	line_track_state.curve_entry = 0;
	line_track_state.stop_requested = 0;
	line_track_state.ab_segment = 1u;
}

void line_track_update(LineTrackState *state)
{
	static const int16_t weights[LINE_SENSOR_COUNT] =
		{-3500, -2500, -1500, -500, 500, 1500, 2500, 3500};
	uint8_t sensor[LINE_SENSOR_COUNT] = {0};
	int32_t weighted_sum = 0;
	int16_t position = 0;
	int16_t correction = 0;
	uint8_t active_count = 0;
	uint8_t raw_bits = 0;
	uint8_t index;
	uint8_t curve_feature;
	uint8_t horizontal_line;

	sensor[0] = sensor_active(P1);
	sensor[1] = sensor_active(P2);
	sensor[2] = sensor_active(P3);
	sensor[3] = sensor_active(P4);
	sensor[4] = sensor_active(P5);
	sensor[5] = sensor_active(P6);
	sensor[6] = sensor_active(P7);
	sensor[7] = sensor_active(P8);

	for(index = 0u; index < LINE_SENSOR_COUNT; index++)
	{
		if(sensor[index] != 0u)
		{
			raw_bits |= (uint8_t)(1u << index);
			weighted_sum += weights[index];
			active_count++;
		}
	}

	if(active_count != 0u)
	{
		position = (int16_t)(weighted_sum / (int32_t)active_count);
		g_last_position = position;
		correction = (int16_t)(g_kp * (float)position);
	}

	horizontal_line = line_track_is_horizontal(sensor, active_count);
	line_track_update_all_black(horizontal_line, active_count);
	line_track_update_route_event_timer();
	line_track_state.raw_bits = raw_bits;
	line_track_state.active_count = active_count;
	line_track_state.stop_requested = g_stop_requested;
	line_track_state.ab_segment = g_ab_segment_active;
	if(g_stop_requested != 0u)
	{
		line_pid_reset();
		line_track_state.lost_line = 0u;
		line_track_state.position = position;
		line_track_state.correction = 0;
		line_track_state.left_target = 0.0f;
		line_track_state.right_target = 0.0f;
		line_track_state.curve_segment = 0u;
		line_track_state.curve_entry = 0u;
		if(state != 0)
		{
			*state = line_track_state;
		}
		return;
	}
	if(g_curve_detection_armed == 0u)
	{
		/*
		 * Leaving A's 40 cm start line produces an asymmetric edge pattern.
		 * Do not mistake that trailing edge for the B right-hand curve.
		 */
		if((g_all_black_events != 0u) &&
		   (line_track_straight_feature(sensor, active_count, position) != 0u))
		{
			if(g_curve_arm_straight_count < CURVE_ARM_STRAIGHT_SAMPLES)
			{
				g_curve_arm_straight_count++;
			}
			if(g_curve_arm_straight_count >= CURVE_ARM_STRAIGHT_SAMPLES)
			{
				g_curve_detection_armed = 1u;
			}
		}
		else
		{
			g_curve_arm_straight_count = 0u;
		}
		curve_feature = 0u;
	}
	else
	{
		curve_feature = line_track_curve_feature(sensor, active_count, position);
	}
	line_track_update_shape(sensor, active_count, position, curve_feature);
	line_track_update_finish_arm();
	line_track_state.curve_segment = g_curve_mode;
	line_track_state.ab_segment = g_ab_segment_active;

	if(active_count == 0u)
	{
		line_pid_reset();
		line_track_state.lost_line = 1;
		position = g_last_position;
		correction = 0;
		if(g_lost_line_samples < 255u)
		{
			g_lost_line_samples++;
		}

		if((g_curve_mode != 0u) && (g_curve_entry_samples > 0u))
		{
			/* Continue the course's clockwise turn through a short blind spot. */
			line_track_state.left_target = g_max_speed;
			line_track_state.right_target = g_max_speed -
			                                (2.0f * CURVE_STEER_ENTRY_MIN);
			g_curve_entry_samples--;
		}
		else if(g_has_seen_line == 0u)
		{
			line_track_state.left_target = 0.0f;
			line_track_state.right_target = 0.0f;
		}
		else if(g_curve_detection_armed == 0u)
		{
			/* At launch, never turn a small right drift into a full right search. */
			if(g_last_position > STRAIGHT_ERROR_DEADBAND)
			{
				line_track_state.left_target = START_LOST_SEARCH_SPEED;
				line_track_state.right_target = -START_LOST_SEARCH_SPEED;
			}
			else
			{
				line_track_state.left_target = -START_LOST_SEARCH_SPEED;
				line_track_state.right_target = START_LOST_SEARCH_SPEED;
			}
		}
		else if(g_last_position >= CURVE_SINGLE_RIGHT_ON)
		{
			/* The line left through the right side at a curve entrance. */
			float search_speed = (g_curve_mode != 0u) ?
			                     LOST_LINE_CURVE_RIGHT_SEARCH_SPEED :
			                     LOST_LINE_RIGHT_SEARCH_SPEED;
			line_track_state.left_target = search_speed;
			line_track_state.right_target = -search_speed;
		}
		else if(g_lost_line_samples <= LOST_LINE_HOLD_SAMPLES)
		{
			line_track_state.left_target = g_last_left_target;
			line_track_state.right_target = g_last_right_target;
		}
		else if(g_curve_mode != 0u)
		{
			/* Both course arcs are clockwise; never reverse the search in a curve. */
			line_track_state.left_target = LOST_LINE_CURVE_RIGHT_SEARCH_SPEED;
			line_track_state.right_target = -LOST_LINE_CURVE_RIGHT_SEARCH_SPEED;
		}
		else
		{
			if(g_last_position < 0)
			{
				line_track_state.left_target = -LOST_LINE_SEARCH_SPEED;
				line_track_state.right_target = LOST_LINE_SEARCH_SPEED;
			}
			else
			{
				/* The course curves right; search in that direction. */
				line_track_state.left_target = LOST_LINE_RIGHT_SEARCH_SPEED;
				line_track_state.right_target = -LOST_LINE_RIGHT_SEARCH_SPEED;
			}
		}
	}
	else
	{
		line_track_state.lost_line = 0;
		g_lost_line_samples = 0;

		if(g_curve_mode != 0u)
		{
			float curve_steer;

			line_pid_reset();
			curve_steer = curve_steer_command(position);
			line_track_state.left_target = clamp_speed(g_straight_speed + curve_steer,
			                                                0.0f, g_max_speed);
			line_track_state.right_target = clamp_speed(g_straight_speed - curve_steer,
			                                                 0.15f, g_max_speed);
			if(g_curve_entry_samples > 0u)
			{
				g_curve_entry_samples--;
			}
		}
		else
		{
			float steer_abs;
			float exit_counter_steer;
			g_straight_steer = line_pid_update(position);
			if(g_curve_exit_damp_samples > 0u)
			{
				/* Counter the chassis yaw that remains after a clockwise curve. */
				if(position > CURVE_POSITION_ON)
				{
					g_curve_exit_damp_samples = 0u;
				}
				else
				{
					exit_counter_steer = -CURVE_EXIT_COUNTER_STEER *
					                     (float)g_curve_exit_damp_samples /
					                     (float)CURVE_EXIT_DAMP_SAMPLES;
					if(g_straight_steer > exit_counter_steer)
					{
						g_straight_steer = exit_counter_steer;
					}
					g_curve_exit_damp_samples--;
				}
			}
			steer_abs = (g_straight_steer < 0.0f) ?
			             -g_straight_steer : g_straight_steer;
			if(g_straight_steer > 0.0f)
			{
				/* Positive position means the line is on the right. */
				line_track_state.left_target = g_straight_speed;
				line_track_state.right_target = clamp_speed(g_straight_speed -
				                                      (2.0f * steer_abs),
				                                      0.0f, g_max_speed);
			}
			else if(g_straight_steer < 0.0f)
			{
				line_track_state.left_target = clamp_speed(g_straight_speed -
				                                     (2.0f * steer_abs),
				                                     0.0f, g_max_speed);
				line_track_state.right_target = g_straight_speed;
			}
			else
			{
				line_track_state.left_target = g_straight_speed;
				line_track_state.right_target = g_straight_speed;
			}
		}
	}

	if(active_count != 0u)
	{
		g_has_seen_line = 1u;
		g_last_left_target = line_track_state.left_target;
		g_last_right_target = line_track_state.right_target;
	}

	line_track_state.position = position;
	line_track_state.correction = correction;
	line_track_state.curve_entry = (uint8_t)((g_curve_mode != 0u) &&
	                                         (g_curve_entry_samples > 0u));

	if(state != 0)
	{
		*state = line_track_state;
	}
}
