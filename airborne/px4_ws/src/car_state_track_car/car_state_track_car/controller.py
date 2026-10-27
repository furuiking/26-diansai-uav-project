#!/usr/bin/env python3
"""PX4 Offboard route follower that visual-servo tracks a MaixCam2 car detection."""

import argparse
import math
import time
from enum import Enum, auto

import rclpy
import yaml
from geometry_msgs.msg import Point
from px4_msgs.msg import FailsafeFlags, OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleCommandAck, VehicleLandDetected, VehicleOdometry, VehicleStatus
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class Phase(Enum):
    IDLE = auto(); WAIT_READY = auto(); PRESTREAM = auto(); ENTER_OFFBOARD = auto()
    TAKEOFF = auto(); HOVER = auto(); ROUTE_TARGET = auto(); ROUTE_FORWARD = auto()
    ROUTE_C_LEG_1 = auto(); ROUTE_C = auto(); ROUTE_D = auto()
    TRACK_CAR = auto(); AUTO_HOVER = auto(); RETURN_HOME = auto(); LOST_HOLD = auto()
    CONTROLLED_LAND = auto(); ON_CAR_WAIT = auto(); REARMING = auto(); RECLIMB = auto()
    LANDING = auto(); DISARMING = auto(); DONE = auto(); FAILED = auto()


def ned_to_enu(vector):
    return float(vector[1]), float(vector[0]), -float(vector[2])


def yaw_from_ned_frd_quaternion(q):
    w, x, y, z = [float(value) for value in q]
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class Controller(Node):
    def __init__(self, configs, skip_status_check):
        super().__init__("car_state_track_car")
        self.configs = configs
        config = configs[1]
        self.config = config
        flight, topics, trigger, vision = config["flight"], config["topics"], config["trigger"], config["vision"]
        px4_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=1)
        reliable_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=10)
        self.mode_pub = self.create_publisher(OffboardControlMode, topics["offboard_control_mode"], px4_qos)
        self.setpoint_pub = self.create_publisher(TrajectorySetpoint, topics["trajectory_setpoint"], px4_qos)
        self.command_pub = self.create_publisher(VehicleCommand, topics["vehicle_command"], px4_qos)
        self.state_pub = self.create_publisher(String, config["state"]["topic"], reliable_qos)
        self.uav_info_pub = self.create_publisher(String, "/uav_info", reliable_qos)
        self.uav_action_pub = self.create_publisher(String, "/uav_action", reliable_qos)
        self.create_subscription(String, trigger["topic"], self.trigger_callback, reliable_qos)
        self.create_subscription(String, "/car_info", self.car_info_callback, reliable_qos)
        # app.py's PlatformPublisher uses ROS 2's default RELIABLE + VOLATILE QoS.
        # PX4's TRANSIENT_LOCAL profile is incompatible with that publisher.
        self.create_subscription(Point, vision["topic"], self.platform_callback, reliable_qos)
        self.create_subscription(VehicleOdometry, topics["vehicle_odometry"], self.odom_callback, px4_qos)
        self.create_subscription(VehicleStatus, topics["vehicle_status"], self.status_callback, px4_qos)
        self.create_subscription(VehicleCommandAck, topics["vehicle_command_ack"], self.ack_callback, px4_qos)
        self.create_subscription(VehicleLandDetected, topics["vehicle_land_detected"], self.land_callback, px4_qos)
        self.create_subscription(FailsafeFlags, "/fmu/out/failsafe_flags", self.failsafe_callback, px4_qos)

        self.triggers = {str(value["trigger"]["command"]): task for task, value in configs.items()}
        self.selected_task = None
        self.apply_config(1)
        self.skip_status_check = skip_status_check
        self.phase, self.phase_started = Phase.IDLE, self.mono()
        self.odom = self.vehicle_status = None
        self.landed = self.land_received = False
        self.failsafe = None
        self.last_odom = self.last_land = self.last_status = self.last_failsafe = 0.0
        self.last_car_info = ""
        self.target_enu = self.takeoff_ned_z = self.home_enu = None
        self.last_platform, self.last_platform_time, self.centered_since = None, 0.0, None
        self.required_platform_z = 0.0
        self.platform_z_tolerance = 0.001
        self.last_visual_time, self.last_body_velocity = time.monotonic(), (0.0, 0.0)
        self.acks, self.sent = {}, {}
        self.offboard_ack = self.arm_ack = self.disarm_ack = self.arm_requested = False
        self.last_mode = self.last_arm = self.last_disarm = self.last_wait = self.arm_started = 0.0
        self.failure_terminal = False
        self.after_disarm = "done"
        self.platform_landing_completion = None
        self.descent_last_time = None
        self.height_samples = []
        self.create_timer(float(flight["timer_period_s"]), self.tick)
        self.publish_state("Idle")
        self.get_logger().info("Waiting for Task One or Task Two on %s" % trigger["topic"])

    def apply_config(self, task):
        self.config = self.configs[task]
        flight, vision = self.config["flight"], self.config["vision"]
        self.altitude, self.prestream, self.hover = float(flight["takeoff_alt_m"]), float(flight["prestream_seconds"]), float(flight["hover_seconds"])
        self.xy_tol, self.z_tol, self.yaw = float(flight["tolerances"]["xy_m"]), float(flight["tolerances"]["z_m"]), float(flight["yaw_rad"])
        self.route = self.config.get("route", {})
        self.pixel_gain, self.max_speed = float(vision["pixel_gain_m_s_per_px"]), float(vision["max_speed_m_s"])
        self.max_accel = 9.80665 * math.tan(math.radians(float(vision["max_tilt_deg"])))
        self.lost_timeout, self.lost_hold, self.centered_hold = float(vision["lost_timeout_s"]), float(vision["lost_hold_seconds"]), float(vision["centered_hold_seconds"])
        self.post_throw_hover = float(vision.get("post_throw_hover_seconds", 10.0))
        self.centered_radius = float(vision["centered_radius_px"])
        landing = self.config.get("landing", {})
        self.land_on_car = bool(landing.get("enabled", False))
        self.descent_rate = float(landing.get("descent_rate_m_s", 0.13))
        self.stop_height_delta = float(landing.get("stop_height_delta_m", 0.03))
        self.stop_height_window = float(landing.get("stop_height_window_s", 3.0))
        self.height_sample_retention = float(landing.get("height_sample_retention_s", 4.0))
        if self.height_sample_retention < self.stop_height_window:
            self.height_sample_retention = self.stop_height_window
        self.on_car_wait = float(landing.get("wait_after_disarm_s", 5.0))
        safety = self.config.get("safety", {})
        self.preflight_timeout = float(safety.get("preflight_timeout_s", 10.0))
        self.arm_timeout = float(safety.get("arm_timeout_s", 10.0))
        self.odom_timeout = float(safety.get("odom_freshness_s", 1.0))
        self.land_timeout = float(safety.get("land_freshness_s", 3.0))

    def mono(self): return time.monotonic()
    def now_us(self): return int(self.get_clock().now().nanoseconds / 1000)
    def elapsed(self): return self.mono() - self.phase_started
    def set_phase(self, phase): self.phase, self.phase_started = phase, self.mono(); self.get_logger().info("Phase -> %s" % phase.name)
    def publish_state(self, text): self.state_pub.publish(String(data=text)); self.get_logger().info("/Drone/state: %s" % text)
    def publish_uav_info(self, text): self.uav_info_pub.publish(String(data=text)); self.get_logger().info("/uav_info: %s" % text)
    def publish_uav_action(self, text): self.uav_action_pub.publish(String(data=text)); self.get_logger().info("/uav_action: %s" % text)

    def trigger_callback(self, message):
        command = message.data.strip()
        task = self.triggers.get(command)
        if task is None: return
        if self.phase != Phase.IDLE:
            self.publish_state("Task Rejected: Busy")
            return
        self.selected_task = task
        self.apply_config(task)
        self.acks.clear(); self.sent.clear(); self.offboard_ack = self.arm_ack = self.disarm_ack = self.arm_requested = False
        self.failure_terminal = False
        self.platform_landing_completion = None
        self.set_required_platform_z(0.0)
        self.set_phase(Phase.WAIT_READY); self.publish_state("Takeoff Requested")

    def car_info_callback(self, message):
        point = message.data.strip()
        if point in ("A", "B", "C", "D"):
            self.last_car_info = point
            self.get_logger().info("/car_info: %s" % point)

    def set_required_platform_z(self, value):
        self.required_platform_z = float(value)
        self.last_platform = None
        self.last_platform_time = 0.0
        self.centered_since = None

    def platform_callback(self, message):
        if not all(math.isfinite(value) for value in (message.x, message.y, message.z)):
            return
        if abs(float(message.z) - self.required_platform_z) > self.platform_z_tolerance:
            return
        self.last_platform, self.last_platform_time = (float(message.x), float(message.y)), time.monotonic()

    def odom_callback(self, message):
        if message.pose_frame == VehicleOdometry.POSE_FRAME_NED:
            self.odom, self.last_odom = message, self.mono()
    def status_callback(self, message): self.vehicle_status, self.last_status = message, self.mono()
    def land_callback(self, message): self.land_received, self.landed, self.last_land = True, bool(message.landed), self.mono()
    def failsafe_callback(self, message): self.failsafe, self.last_failsafe = message, self.mono()
    def ack_callback(self, message):
        command = int(message.command)
        if command not in self.sent: return
        self.acks[command] = (int(message.result), self.mono())
        if message.result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED:
            if message.command == VehicleCommand.VEHICLE_CMD_DO_SET_MODE: self.offboard_ack = True
            elif message.command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM:
                if self.arm_requested: self.arm_ack = True
                else: self.disarm_ack, self.arm_ack = True, False

    def send_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand(); msg.timestamp = self.now_us(); msg.command = command; msg.param1 = float(param1); msg.param2 = float(param2)
        msg.target_system = msg.target_component = msg.source_system = msg.source_component = 1; msg.from_external = True
        self.sent[int(command)] = self.mono(); self.acks.pop(int(command), None); self.command_pub.publish(msg)
    def command_ack(self, command):
        ack = self.acks.get(int(command)); return None if ack is None or ack[1] < self.sent.get(int(command), 0.0) else ack[0]
    def is_armed(self): return self.arm_ack if self.skip_status_check else bool(self.vehicle_status and self.vehicle_status.arming_state == VehicleStatus.ARMING_STATE_ARMED)
    def is_offboard(self): return self.offboard_ack if self.skip_status_check else bool(self.vehicle_status and self.vehicle_status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)
    def platform_fresh(self): return self.last_platform is not None and time.monotonic() - self.last_platform_time <= self.lost_timeout
    def fresh(self, stamp, timeout): return stamp > 0.0 and self.mono() - stamp <= timeout
    def label(self): return "Task One" if self.selected_task == 1 else "Task Two"
    def arm_rejected(self): return self.label() + " Rejected: Arm Rejected"
    def arm_timeout_state(self): return self.label() + " Failed: Arm Timeout"
    def failsafe_active(self):
        if self.failsafe is not None and self.fresh(self.last_failsafe, 3.0):
            fields = ("angular_velocity_invalid", "attitude_invalid", "local_altitude_invalid", "local_position_invalid", "local_velocity_invalid", "battery_unhealthy", "fd_critical_failure", "fd_esc_arming_failure", "fd_imbalanced_prop", "fd_motor_failure", "fd_alt_loss", "geofence_breached", "mission_failure", "wind_limit_exceeded", "flight_time_limit_exceeded", "navigator_failure")
            if any(bool(getattr(self.failsafe, field, False)) for field in fields): return True
        return bool(self.vehicle_status and bool(getattr(self.vehicle_status, "failsafe", False)))

    def publish_position(self):
        if self.target_enu is None: return
        mode = OffboardControlMode(); mode.timestamp = self.now_us(); mode.position = True; self.mode_pub.publish(mode)
        sp = TrajectorySetpoint(); sp.timestamp = self.now_us(); sp.position = [self.target_enu[1], self.target_enu[0], -self.target_enu[2]]
        sp.velocity = sp.acceleration = sp.jerk = [math.nan] * 3; sp.yaw, sp.yawspeed = self.yaw, math.nan; self.setpoint_pub.publish(sp)

    def publish_visual_velocity(self):
        if self.odom is None or self.target_enu is None or not self.platform_fresh(): return
        dx, dy = self.last_platform
        # Image right is body-right; image down is body-back because image-up aligns with the nose.
        # Pixels are only used as a bounded visual-servo error, never as metric NED coordinates.
        forward = -self.pixel_gain * dy
        right = self.pixel_gain * dx
        magnitude = math.hypot(forward, right)
        if magnitude > self.max_speed:
            forward, right = forward * self.max_speed / magnitude, right * self.max_speed / magnitude
        now = time.monotonic()
        dt = max(0.001, min(0.2, now - self.last_visual_time))
        delta_forward, delta_right = forward - self.last_body_velocity[0], right - self.last_body_velocity[1]
        delta_norm = math.hypot(delta_forward, delta_right)
        max_delta = self.max_accel * dt
        if delta_norm > max_delta:
            delta_forward, delta_right = delta_forward * max_delta / delta_norm, delta_right * max_delta / delta_norm
        forward, right = self.last_body_velocity[0] + delta_forward, self.last_body_velocity[1] + delta_right
        self.last_body_velocity, self.last_visual_time = (forward, right), now
        heading = yaw_from_ned_frd_quaternion(self.odom.q)
        north = math.cos(heading) * forward - math.sin(heading) * right
        east = math.sin(heading) * forward + math.cos(heading) * right
        mode = OffboardControlMode(); mode.timestamp = self.now_us(); mode.position = mode.velocity = True; self.mode_pub.publish(mode)
        sp = TrajectorySetpoint(); sp.timestamp = self.now_us(); sp.position = [math.nan, math.nan, -self.target_enu[2]]
        sp.velocity = [north, east, math.nan]; sp.acceleration = sp.jerk = [math.nan] * 3; sp.yaw, sp.yawspeed = self.yaw, math.nan; self.setpoint_pub.publish(sp)
        if math.hypot(dx, dy) <= self.centered_radius:
            self.centered_since = self.centered_since or time.monotonic()
        else: self.centered_since = None

    def reached(self):
        if self.odom is None or self.target_enu is None: return False
        p = ned_to_enu(self.odom.position)
        return math.hypot(p[0]-self.target_enu[0], p[1]-self.target_enu[1]) <= self.xy_tol and abs(p[2]-self.target_enu[2]) <= self.z_tol
    def fail(self, state, reason):
        if self.failure_terminal: return
        self.failure_terminal = True
        self.get_logger().error(reason)
        self.publish_state(state)
        if self.arm_ack:
            self.begin_landing("Safety recovery")
        else:
            self.set_phase(Phase.FAILED)
    def begin_landing(self, reason): self.publish_uav_action("降落"); self.publish_state("Landing: " + reason); self.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND); self.set_phase(Phase.LANDING)

    def ready(self):
        missing = []
        if not self.fresh(self.last_odom, self.odom_timeout): missing.append("fresh vehicle_odometry")
        if not self.fresh(self.last_land, self.land_timeout): missing.append("fresh vehicle_land_detected")
        if not self.skip_status_check and not self.fresh(self.last_status, self.land_timeout): missing.append("fresh vehicle_status")
        topics = self.config["topics"]
        if self.count_subscribers(topics["vehicle_command"]) < 1: missing.append("vehicle_command link")
        if self.count_subscribers(topics["offboard_control_mode"]) < 1: missing.append("offboard link")
        if self.count_subscribers(topics["trajectory_setpoint"]) < 1: missing.append("setpoint link")
        if self.count_publishers(topics["vehicle_command"]) > 1: missing.append("other vehicle_command publisher")
        if self.count_publishers(topics["offboard_control_mode"]) > 1: missing.append("other offboard publisher")
        if self.count_publishers(topics["trajectory_setpoint"]) > 1: missing.append("other setpoint publisher")
        if missing:
            if self.mono()-self.last_wait > 1: self.last_wait=self.mono(); self.get_logger().warning("Waiting for " + ",".join(missing))
            if self.elapsed() >= self.preflight_timeout: self.fail("Task Rejected: PX4 Not Ready", "PX4 preflight data/link timeout")
            return False
        if self.failsafe_active(): self.fail("Task Rejected: PX4 Failsafe", "PX4 failsafe is active"); return False
        if not self.landed: self.fail("Task Rejected: Vehicle Not Landed", "Vehicle is not landed"); return False
        origin = ned_to_enu(self.odom.position)
        if not all(math.isfinite(x) for x in origin): self.fail("Task Rejected: PX4 Not Ready", "Non-finite PX4 odometry"); return False
        self.home_enu = origin
        self.target_enu = (origin[0], origin[1], origin[2]+self.altitude); self.takeoff_ned_z = -self.target_enu[2]; self.set_phase(Phase.PRESTREAM); return True

    def start_arm(self):
        self.arm_requested, self.arm_ack, self.disarm_ack = True, False, False
        self.arm_started = self.last_arm = self.mono()
        self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

    def check_arm(self):
        result = self.command_ack(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM)
        if result not in (None, VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED, VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS):
            self.fail(self.arm_rejected(), "PX4 rejected arm command")
            return False
        if self.is_armed(): return True
        if self.mono() - self.arm_started >= self.arm_timeout:
            self.fail(self.arm_timeout_state(), "PX4 arm acknowledgement timeout")
            return False
        if self.mono() - self.last_arm >= 1.0:
            self.last_arm = self.mono(); self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
        return False

    def start_tracking(self):
        if self.odom is None: return
        current = ned_to_enu(self.odom.position); self.target_enu = (current[0], current[1], self.target_enu[2])
        self.centered_since = None; self.last_visual_time, self.last_body_velocity = time.monotonic(), (0.0, 0.0)
        self.set_phase(Phase.TRACK_CAR); self.publish_uav_action("伴飞"); self.publish_state("Detected Car")

    def start_final_platform_landing(self):
        if self.odom is None: return
        current = ned_to_enu(self.odom.position)
        self.target_enu = (current[0], current[1], current[2])
        self.centered_since = None
        self.last_visual_time, self.last_body_velocity = self.mono(), (0.0, 0.0)
        self.platform_landing_completion = "done"
        self.set_required_platform_z(1.0)
        self.publish_uav_action("降落")
        self.publish_state("Landing: Detecting Platform")
        self.set_phase(Phase.TRACK_CAR)

    def begin_controlled_landing(self, completion):
        if self.odom is None: return
        current = ned_to_enu(self.odom.position)
        self.target_enu = (current[0], current[1], current[2])
        self.descent_last_time = self.mono()
        self.height_samples = [(self.descent_last_time, current[2])]
        self.after_disarm = completion
        self.publish_uav_action("降落")
        self.publish_state("Controlled Landing")
        self.publish_state("\u964d\u843d")
        self.set_phase(Phase.CONTROLLED_LAND)

    def update_controlled_landing(self):
        if self.odom is None or self.target_enu is None: return
        now, current = self.mono(), ned_to_enu(self.odom.position)
        dt = max(0.0, min(0.3, now - (self.descent_last_time or now)))
        self.descent_last_time = now
        self.target_enu = (self.target_enu[0], self.target_enu[1], self.target_enu[2] - self.descent_rate * dt)
        self.height_samples.append((now, current[2]))
        self.height_samples = [(stamp, height) for stamp, height in self.height_samples if stamp >= now - self.height_sample_retention]
        reference_samples = [(stamp, height) for stamp, height in self.height_samples if stamp <= now - self.stop_height_window]
        if reference_samples:
            _, reference_height = reference_samples[-1]
            if abs(current[2] - reference_height) <= self.stop_height_delta:
                self.arm_requested = False; self.disarm_ack = False; self.last_disarm = self.mono()
                self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)
                self.publish_state("On Car: Motors Disarmed")
                self.set_phase(Phase.DISARMING)

    def tick(self):
        if self.phase == Phase.IDLE or self.phase == Phase.DONE: return
        if self.phase == Phase.FAILED:
            if self.arm_ack:
                self.begin_landing("Safety recovery")
                return
            if self.landed and self.fresh(self.last_land, self.land_timeout) and self.elapsed() >= 1.0:
                self.selected_task = None; self.failure_terminal = False; self.publish_state("Idle"); self.set_phase(Phase.IDLE)
            return
        if self.phase == Phase.WAIT_READY and not self.ready(): return
        if self.phase not in (Phase.WAIT_READY, Phase.LANDING, Phase.DISARMING) and not self.fresh(self.last_odom, self.odom_timeout):
            self.fail("Task Rejected: PX4 Not Ready", "PX4 odometry became stale")
            return
        if self.phase not in (Phase.WAIT_READY, Phase.LANDING, Phase.DISARMING) and self.failsafe_active():
            self.fail("Task Rejected: PX4 Failsafe", "PX4 failsafe is active")
            return
        position_phases = (Phase.PRESTREAM, Phase.ENTER_OFFBOARD, Phase.TAKEOFF, Phase.HOVER, Phase.ROUTE_TARGET, Phase.ROUTE_FORWARD, Phase.ROUTE_C_LEG_1, Phase.ROUTE_C, Phase.ROUTE_D, Phase.RETURN_HOME, Phase.LOST_HOLD, Phase.ON_CAR_WAIT, Phase.REARMING, Phase.RECLIMB)
        if self.phase in position_phases: self.publish_position()
        elif self.phase in (Phase.TRACK_CAR, Phase.AUTO_HOVER, Phase.CONTROLLED_LAND):
            if self.platform_fresh(): self.publish_visual_velocity()
            else: self.publish_position()
        if self.phase in (Phase.ROUTE_TARGET, Phase.ROUTE_FORWARD, Phase.ROUTE_C_LEG_1, Phase.ROUTE_C, Phase.ROUTE_D) and self.platform_fresh(): self.start_tracking(); return
        if self.phase == Phase.PRESTREAM and self.elapsed() >= self.prestream:
            self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0); self.last_mode = self.mono(); self.set_phase(Phase.ENTER_OFFBOARD)
        elif self.phase == Phase.ENTER_OFFBOARD:
            mode_ack = self.command_ack(VehicleCommand.VEHICLE_CMD_DO_SET_MODE)
            if mode_ack not in (None, VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED, VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS): self.fail("Task Rejected: PX4 Not Ready", "Offboard command rejected")
            elif not self.is_offboard():
                if self.mono() - self.last_mode >= 1.0: self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0); self.last_mode = self.mono()
                if self.elapsed() > 15.0: self.fail("Task Rejected: PX4 Not Ready", "PX4 did not enter Offboard")
            elif not self.arm_requested: self.start_arm()
            elif self.check_arm():
                self.publish_position(); self.publish_uav_info("H"); self.publish_uav_action("起飞")
                self.publish_state(self.label() + " Takeoff Authorized"); self.set_phase(Phase.TAKEOFF)
        elif self.phase == Phase.TAKEOFF and self.reached():
            self.publish_state("Reach 1.3m")
            if self.selected_task == 2:
                self.start_final_platform_landing()
            else:
                self.set_phase(Phase.HOVER)
        elif self.phase == Phase.HOVER and self.elapsed() >= self.hover:
            self.target_enu = ned_to_enu((float(self.route["target_ned_x_m"]), float(self.route["target_ned_y_m"]), self.takeoff_ned_z)); self.set_phase(Phase.ROUTE_TARGET)
        elif self.phase == Phase.ROUTE_TARGET and self.reached():
            self.publish_uav_info("A"); self.target_enu = ned_to_enu((float(self.route["target_ned_x_m"]) + float(self.route["forward_ned_x_m"]), float(self.route["target_ned_y_m"]), self.takeoff_ned_z)); self.set_phase(Phase.ROUTE_FORWARD)
        elif self.phase == Phase.ROUTE_FORWARD and self.reached():
            self.publish_uav_info("B"); self.target_enu = ned_to_enu((float(self.route["target_ned_x_m"]) + float(self.route["forward_ned_x_m"]) + float(self.route["c_leg_1_ned_x_m"]), float(self.route["target_ned_y_m"]) + float(self.route["c_leg_1_ned_y_m"]), self.takeoff_ned_z)); self.set_phase(Phase.ROUTE_C_LEG_1)
        elif self.phase == Phase.ROUTE_C_LEG_1 and self.reached():
            self.target_enu = ned_to_enu((float(self.route["target_ned_x_m"]) + float(self.route["forward_ned_x_m"]) + float(self.route["c_leg_1_ned_x_m"]) + float(self.route["c_leg_2_ned_x_m"]), float(self.route["target_ned_y_m"]) + float(self.route["c_leg_1_ned_y_m"]) + float(self.route["c_leg_2_ned_y_m"]), self.takeoff_ned_z)); self.set_phase(Phase.ROUTE_C)
        elif self.phase == Phase.ROUTE_C and self.reached():
            self.publish_uav_info("C"); self.target_enu = ned_to_enu((float(self.route["target_ned_x_m"]) + float(self.route["forward_ned_x_m"]) + float(self.route["c_leg_1_ned_x_m"]) + float(self.route["c_leg_2_ned_x_m"]) - float(self.route["d_backward_ned_x_m"]), float(self.route["target_ned_y_m"]) + float(self.route["c_leg_1_ned_y_m"]) + float(self.route["c_leg_2_ned_y_m"]), self.takeoff_ned_z)); self.set_phase(Phase.ROUTE_D)
        elif self.phase == Phase.ROUTE_D and self.reached(): self.publish_uav_info("D"); self.begin_landing("Route complete")
        elif self.phase == Phase.TRACK_CAR:
            if not self.platform_fresh():
                self.centered_since = None
                current = ned_to_enu(self.odom.position)
                self.target_enu = (current[0], current[1], -self.takeoff_ned_z)
                self.publish_state("Car Lost: Holding")
                self.set_phase(Phase.LOST_HOLD)
            elif self.centered_since is not None and self.mono() - self.centered_since >= self.centered_hold:
                current = ned_to_enu(self.odom.position)
                self.target_enu = (current[0], current[1], -self.takeoff_ned_z)
                if self.platform_landing_completion is not None:
                    completion = self.platform_landing_completion
                    self.platform_landing_completion = None
                    self.begin_controlled_landing(completion)
                elif self.land_on_car:
                    self.begin_controlled_landing("rearm")
                else:
                    self.publish_uav_action("抛投")
                    self.publish_state("Throw Ready")
                    self.publish_state("\u629b\u6295")
                    self.set_phase(Phase.AUTO_HOVER)
        elif self.phase == Phase.CONTROLLED_LAND:
            self.update_controlled_landing()
        elif self.phase == Phase.DISARMING:
            already_disarmed = self.vehicle_status is not None and self.vehicle_status.arming_state != VehicleStatus.ARMING_STATE_ARMED
            if self.disarm_ack or already_disarmed:
                if self.after_disarm == "rearm": self.publish_state("On Car: Motors Disarmed"); self.set_phase(Phase.ON_CAR_WAIT)
                elif self.failure_terminal: self.selected_task = None; self.failure_terminal = False; self.publish_state("Idle"); self.set_phase(Phase.IDLE)
                else: self.publish_state("Disarmed"); self.set_phase(Phase.DONE)
            elif self.elapsed() >= self.arm_timeout:
                if not self.failure_terminal: self.fail("Task Rejected: PX4 Not Ready", "PX4 disarm acknowledgement timeout")
                else: self.last_disarm = self.mono(); self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)
            elif self.mono() - self.last_disarm >= 1.0:
                self.last_disarm = self.mono(); self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)
        elif self.phase == Phase.ON_CAR_WAIT and self.elapsed() >= self.on_car_wait:
            current = ned_to_enu(self.odom.position); self.target_enu = (current[0], current[1], self.home_enu[2] + self.altitude); self.offboard_ack = False; self.arm_requested = False; self.set_phase(Phase.REARMING)
        elif self.phase == Phase.REARMING:
            mode_ack = self.command_ack(VehicleCommand.VEHICLE_CMD_DO_SET_MODE)
            if mode_ack not in (None, VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED, VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS): self.fail("Task Rejected: PX4 Not Ready", "PX4 rejected Offboard re-entry")
            elif not self.is_offboard():
                if self.elapsed() >= 15.0: self.fail("Task Rejected: PX4 Not Ready", "PX4 Offboard re-entry timeout")
                elif self.elapsed() >= self.prestream and self.mono() - self.last_mode >= 1.0: self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0); self.last_mode = self.mono()
            elif not self.arm_requested: self.start_arm()
            elif self.check_arm(): self.publish_state("Reclimb"); self.set_phase(Phase.RECLIMB)
        elif self.phase == Phase.RECLIMB and self.reached(): self.target_enu = (self.home_enu[0], self.home_enu[1], self.home_enu[2] + self.altitude); self.publish_state("Returning Home"); self.set_phase(Phase.RETURN_HOME)
        elif self.phase == Phase.AUTO_HOVER and self.elapsed() >= self.post_throw_hover:
            self.target_enu = (self.home_enu[0], self.home_enu[1], -self.takeoff_ned_z); self.publish_state("Returning Home"); self.set_phase(Phase.RETURN_HOME)
        elif self.phase == Phase.RETURN_HOME and self.reached():
            self.publish_uav_info("H"); self.start_final_platform_landing()
        elif self.phase == Phase.LOST_HOLD and self.elapsed() >= self.lost_hold: self.begin_landing("Car lost for %.1fs" % self.lost_timeout)
        elif self.phase == Phase.LANDING and self.landed and self.fresh(self.last_land, self.land_timeout):
            self.arm_requested = False; self.disarm_ack = False; self.last_disarm = self.mono(); self.after_disarm = "idle" if self.failure_terminal else "done"; self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0); self.set_phase(Phase.DISARMING)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--task-one-config", default="/workspace/px4_ws/src/car_state_track_car/config/track_car.yaml")
    parser.add_argument("--task-two-config", default="/workspace/px4_ws/src/car_state_track_car/config/land_on_car.yaml")
    parser.add_argument("--config", default=None, help="legacy single-task config override")
    parser.add_argument("--skip-status-check", action="store_true")
    parser.add_argument("--prearmed", action="store_true", help="legacy option; arming is now ACK-gated")
    args = parser.parse_args()
    paths = {1: args.task_one_config, 2: args.task_two_config}
    if args.config:
        with open(args.config, encoding="utf-8") as stream: legacy = yaml.safe_load(stream)
        task = 2 if legacy["trigger"]["command"].strip().endswith("Task Two") else 1
        paths[task] = args.config
    configs = {}
    for task, path in paths.items():
        with open(path, encoding="utf-8") as stream: configs[task] = yaml.safe_load(stream)
    rclpy.init(); node=Controller(configs, args.skip_status_check)
    try: rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException): pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == "__main__": main()
