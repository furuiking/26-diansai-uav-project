#!/usr/bin/env python3
"""Take off on an exact `Set off` command received on /car/state."""

import argparse
import math
from enum import Enum, auto

import rclpy
import yaml
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleCommandAck,
    VehicleLandDetected,
    VehicleOdometry,
    VehicleStatus,
)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String


class Phase(Enum):
    IDLE = auto()
    WAIT_READY = auto()
    PRESTREAM = auto()
    ENTER_OFFBOARD = auto()
    TAKEOFF = auto()
    HOVER = auto()
    TRANSIT_TARGET = auto()
    FORWARD = auto()
    HOLD = auto()
    DONE = auto()
    FAILED = auto()


def ned_to_enu(vector):
    return (float(vector[1]), float(vector[0]), -float(vector[2]))


class TakeoffController(Node):
    def __init__(self, config, skip_status_check):
        super().__init__("car_state_takeoff")
        flight, topics, trigger, mission = config["flight"], config["topics"], config["trigger"], config["mission"]
        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        trigger_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.mode_pub = self.create_publisher(OffboardControlMode, topics["offboard_control_mode"], px4_qos)
        self.setpoint_pub = self.create_publisher(TrajectorySetpoint, topics["trajectory_setpoint"], px4_qos)
        self.command_pub = self.create_publisher(VehicleCommand, topics["vehicle_command"], px4_qos)
        self.create_subscription(String, trigger["topic"], self.trigger_callback, trigger_qos)
        self.create_subscription(VehicleOdometry, topics["vehicle_odometry"], self.odom_callback, px4_qos)
        self.create_subscription(VehicleStatus, topics["vehicle_status"], self.status_callback, px4_qos)
        self.create_subscription(VehicleCommandAck, topics["vehicle_command_ack"], self.ack_callback, px4_qos)
        self.create_subscription(VehicleLandDetected, topics["vehicle_land_detected"], self.land_callback, px4_qos)

        self.trigger_command = str(trigger["command"])
        self.takeoff_altitude = float(flight["takeoff_alt_m"])
        self.prestream_seconds = float(flight["prestream_seconds"])
        self.hover_seconds = float(flight["hover_seconds"])
        self.xy_tolerance = float(flight["tolerances"]["xy_m"])
        self.z_tolerance = float(flight["tolerances"]["z_m"])
        self.yaw = float(flight["yaw_rad"])
        self.target_ned_x = float(mission["target_ned_x_m"])
        self.target_ned_y = float(mission["target_ned_y_m"])
        self.forward_ned_x = float(mission["forward_ned_x_m"])
        self.skip_status_check = skip_status_check
        self.phase = Phase.IDLE
        self.phase_started = self.now_seconds()
        self.odom = None
        self.vehicle_status = None
        self.landed = False
        self.land_status_received = False
        self.target = None
        self.takeoff_ned_z = None
        self.command_sent_at, self.command_acks = {}, {}
        self.last_mode_command = self.last_arm_command = 0.0
        self.arm_requested = self.offboard_acknowledged = self.arm_acknowledged = False
        self.last_wait_log = 0.0
        self.timer = self.create_timer(float(flight["timer_period_s"]), self.tick)
        self.get_logger().info(f"Waiting for exact command {self.trigger_command!r} on {trigger['topic']}")

    def now_seconds(self):
        return self.get_clock().now().nanoseconds / 1e9

    def now_us(self):
        return int(self.now_seconds() * 1_000_000)

    def elapsed(self):
        return self.now_seconds() - self.phase_started

    def set_phase(self, phase):
        self.phase, self.phase_started = phase, self.now_seconds()
        self.get_logger().info(f"Phase -> {phase.name}")

    def trigger_callback(self, message):
        if message.data.strip() != self.trigger_command:
            return
        if self.phase != Phase.IDLE:
            self.get_logger().warning(f"Ignoring trigger in {self.phase.name}")
            return
        self.command_sent_at.clear()
        self.command_acks.clear()
        self.arm_requested = self.offboard_acknowledged = self.arm_acknowledged = False
        self.set_phase(Phase.WAIT_READY)
        self.get_logger().warning("Set off received: validating PX4 state before Offboard takeoff")

    def odom_callback(self, message):
        if message.pose_frame == VehicleOdometry.POSE_FRAME_NED:
            self.odom = message

    def status_callback(self, message):
        self.vehicle_status = message

    def ack_callback(self, message):
        self.command_acks[int(message.command)] = (int(message.result), self.now_seconds())
        if message.result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED:
            if message.command == VehicleCommand.VEHICLE_CMD_DO_SET_MODE:
                self.offboard_acknowledged = True
            if message.command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM:
                self.arm_acknowledged = True

    def land_callback(self, message):
        self.land_status_received, self.landed = True, bool(message.landed)

    def send_command(self, command, param1=0.0, param2=0.0):
        message = VehicleCommand()
        message.timestamp = self.now_us()
        message.command, message.param1, message.param2 = command, float(param1), float(param2)
        message.target_system = message.target_component = 1
        message.source_system = message.source_component = 1
        message.from_external = True
        self.command_sent_at[int(command)] = self.now_seconds()
        self.command_acks.pop(int(command), None)
        self.command_pub.publish(message)

    def command_ack(self, command):
        ack = self.command_acks.get(int(command))
        return None if ack is None or ack[1] < self.command_sent_at.get(int(command), 0.0) else ack[0]

    def is_armed(self):
        return self.arm_acknowledged if self.skip_status_check else bool(self.vehicle_status and self.vehicle_status.arming_state == VehicleStatus.ARMING_STATE_ARMED)

    def is_offboard(self):
        return self.offboard_acknowledged if self.skip_status_check else bool(self.vehicle_status and self.vehicle_status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)

    def publish_setpoint(self):
        if self.target is None:
            return
        mode = OffboardControlMode()
        mode.timestamp, mode.position = self.now_us(), True
        self.mode_pub.publish(mode)
        point = TrajectorySetpoint()
        point.timestamp = self.now_us()
        point.position = [self.target[1], self.target[0], -self.target[2]]
        point.velocity = point.acceleration = point.jerk = [math.nan] * 3
        point.yaw, point.yawspeed = self.yaw, math.nan
        self.setpoint_pub.publish(point)

    def reached(self):
        if self.odom is None or self.target is None:
            return False
        position = ned_to_enu(self.odom.position)
        return math.hypot(position[0] - self.target[0], position[1] - self.target[1]) <= self.xy_tolerance and abs(position[2] - self.target[2]) <= self.z_tolerance

    def fail(self, reason):
        self.get_logger().error(reason)
        self.set_phase(Phase.FAILED)

    def ready(self):
        missing = []
        if self.odom is None:
            missing.append("vehicle_odometry")
        if not self.land_status_received:
            missing.append("vehicle_land_detected")
        if not self.skip_status_check and self.vehicle_status is None:
            missing.append("vehicle_status_v1")
        if missing:
            if self.now_seconds() - self.last_wait_log > 5.0:
                self.last_wait_log = self.now_seconds()
                self.get_logger().warning("Waiting for " + ", ".join(missing))
            return False
        if not self.landed:
            self.fail("Vehicle is not landed; takeoff refused")
            return False
        origin = ned_to_enu(self.odom.position)
        if not all(math.isfinite(value) for value in origin):
            self.fail("PX4 odometry is not finite")
            return False
        self.target = (origin[0], origin[1], origin[2] + self.takeoff_altitude)
        self.takeoff_ned_z = -self.target[2]
        self.set_phase(Phase.PRESTREAM)
        return True

    def tick(self):
        if self.phase in (Phase.IDLE, Phase.DONE, Phase.FAILED):
            return
        if self.phase == Phase.WAIT_READY and not self.ready():
            return
        self.publish_setpoint()
        accepted = (None, VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED, VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS)
        if self.phase == Phase.PRESTREAM and self.elapsed() >= self.prestream_seconds:
            self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
            self.last_mode_command = self.now_seconds()
            self.set_phase(Phase.ENTER_OFFBOARD)
        elif self.phase == Phase.ENTER_OFFBOARD:
            if self.command_ack(VehicleCommand.VEHICLE_CMD_DO_SET_MODE) not in accepted:
                self.fail("PX4 rejected Offboard mode command")
            elif not self.is_offboard():
                if self.now_seconds() - self.last_mode_command >= 1.0:
                    self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                    self.last_mode_command = self.now_seconds()
                if self.elapsed() > 15.0:
                    self.fail("PX4 did not enter Offboard mode")
            elif not self.arm_requested:
                self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                self.last_arm_command, self.arm_requested = self.now_seconds(), True
            elif self.command_ack(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM) not in accepted:
                self.fail("PX4 rejected arm command")
            elif self.is_armed():
                self.set_phase(Phase.TAKEOFF)
            elif self.now_seconds() - self.last_arm_command >= 1.0:
                self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                self.last_arm_command = self.now_seconds()
        elif self.phase == Phase.TAKEOFF and self.reached():
            self.set_phase(Phase.HOVER)
        elif self.phase == Phase.HOVER and self.elapsed() >= self.hover_seconds:
            # Keep the takeoff altitude while commanding the requested absolute NED X/Y.
            self.target = ned_to_enu((self.target_ned_x, self.target_ned_y, self.takeoff_ned_z))
            self.set_phase(Phase.TRANSIT_TARGET)
            self.get_logger().info("Moving to NED (%.3f, %.3f)" % (self.target_ned_x, self.target_ned_y))
        elif self.phase == Phase.TRANSIT_TARGET and self.reached():
            self.target = ned_to_enu((self.target_ned_x + self.forward_ned_x, self.target_ned_y, self.takeoff_ned_z))
            self.set_phase(Phase.FORWARD)
            self.get_logger().info("Moving forward %.3f m along NED +X" % self.forward_ned_x)
        elif self.phase == Phase.FORWARD and self.reached():
            self.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            self.set_phase(Phase.DONE)
            self.get_logger().warning("Final position reached; PX4 land command sent")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="/workspace/px4_ws/src/car_state_takeoff/config/takeoff.yaml")
    parser.add_argument("--skip-status-check", action="store_true")
    args = parser.parse_args()
    with open(args.config, encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    rclpy.init()
    node = TakeoffController(config, args.skip_status_check)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
