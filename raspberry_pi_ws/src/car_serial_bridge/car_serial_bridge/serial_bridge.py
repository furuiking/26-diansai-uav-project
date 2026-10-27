#!/usr/bin/env python3
"""Bridge reliable F407 mission frames to the project's ROS 2 topics."""

from collections import OrderedDict
from dataclasses import dataclass
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
import serial
from std_msgs.msg import String

from .protocol import Frame, FrameError, decode_frame, encode_frame, recover_sequence


@dataclass
class PendingMission:
    sequence: int
    mission: int


class CarSerialBridge(Node):
    def __init__(self) -> None:
        super().__init__("car_serial_bridge")
        self.declare_parameter("device", "/dev/serial0")
        self.declare_parameter("baud_rate", 115200)
        self.declare_parameter("mission_2_enabled", True)
        self.declare_parameter("cache_size", 64)

        device = str(self.get_parameter("device").value)
        baud_rate = int(self.get_parameter("baud_rate").value)
        self.mission_2_enabled = bool(self.get_parameter("mission_2_enabled").value)
        self.cache_size = max(4, int(self.get_parameter("cache_size").value))

        self.serial = serial.Serial(
            port=device,
            baudrate=baud_rate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0,
            write_timeout=0.2,
        )
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.command_publisher = self.create_publisher(String, "/car/state", qos)
        self.mission_publisher = self.create_publisher(String, "/car/mission", qos)
        self.position_publisher = self.create_publisher(String, "/car_info", qos)
        self.create_subscription(String, "/Drone/state", self._on_drone_state, qos)

        self.pending: Optional[PendingMission] = None
        self.completed: OrderedDict[tuple[int, str, str], bytes] = OrderedDict()
        self.receive_buffer = bytearray()
        self.create_timer(0.01, self._poll_serial)
        self.get_logger().info(
            f"F407 serial bridge ready on {device} at {baud_rate} bit/s; "
            f"mission_2_enabled={self.mission_2_enabled}"
        )

    def destroy_node(self):
        if self.serial.is_open:
            self.serial.close()
        return super().destroy_node()

    def _poll_serial(self) -> None:
        waiting = self.serial.in_waiting
        if waiting:
            self.receive_buffer.extend(self.serial.read(waiting))
        if len(self.receive_buffer) > 4 * 192:
            last_header = self.receive_buffer.rfind(b"$")
            self.receive_buffer = self.receive_buffer[last_header:] if last_header >= 0 else bytearray()

        while b"\n" in self.receive_buffer:
            line, _, remainder = self.receive_buffer.partition(b"\n")
            self.receive_buffer = bytearray(remainder)
            raw = bytes(line) + b"\n"
            self._handle_raw_frame(raw)

    def _handle_raw_frame(self, raw: bytes) -> None:
        try:
            frame = decode_frame(raw)
        except FrameError as error:
            sequence = recover_sequence(raw)
            if sequence is not None:
                self._send(sequence, "NACK", error.reason)
            self.get_logger().warning(f"Rejected serial frame: {error.reason}")
            return

        if frame.source != "CAR":
            self._send(frame.sequence, "NACK", "FORMAT")
            return

        key = (frame.sequence, frame.message_type, frame.value)
        cached = self.completed.get(key)
        if cached is not None:
            self.serial.write(cached)
            self.completed.move_to_end(key)
            return

        if frame.message_type == "RESET":
            if frame.value != "1":
                self._send(frame.sequence, "NACK", "VALUE")
                return
            self.pending = None
            self.completed.clear()
            self._send_ack(frame)
        elif frame.message_type == "PING":
            if frame.value == "0":
                self._send_ack(frame)
            else:
                self._send(frame.sequence, "NACK", "VALUE")
        elif frame.message_type == "POS":
            self._handle_position(frame)
        elif frame.message_type == "MISSION":
            self._handle_mission(frame)
        else:
            self._send(frame.sequence, "NACK", "TYPE")

    def _handle_position(self, frame: Frame) -> None:
        if frame.value not in {"A", "B", "C", "D"}:
            self._send(frame.sequence, "NACK", "VALUE")
            return
        self.position_publisher.publish(String(data=frame.value))
        reply = self._send_ack(frame)
        self._cache((frame.sequence, frame.message_type, frame.value), reply)

    def _handle_mission(self, frame: Frame) -> None:
        if frame.value not in {"1", "2"}:
            self._send(frame.sequence, "NACK", "VALUE")
            return
        mission = int(frame.value)
        if mission == 2 and not self.mission_2_enabled:
            reply = self._send(frame.sequence, "NACK", "UNSUPPORTED")
            self._cache((frame.sequence, frame.message_type, frame.value), reply)
            return

        if self.pending is not None:
            if self.pending.sequence == frame.sequence and self.pending.mission == mission:
                self._send_ack(frame)
            else:
                self._send(frame.sequence, "NACK", "BUSY")
            return
        if self.command_publisher.get_subscription_count() < 1:
            reply = self._send(frame.sequence, "NACK", "NO_SUB")
            self._cache((frame.sequence, frame.message_type, frame.value), reply)
            return

        self.pending = PendingMission(frame.sequence, mission)
        self.mission_publisher.publish(String(data=f"MISSION_{mission}"))
        self.command_publisher.publish(String(data=f"Set off for Task {'One' if mission == 1 else 'Two'}"))
        self._send_ack(frame)
        self.get_logger().info(f"Queued mission {mission}, sequence {frame.sequence:04X}")

    def _on_drone_state(self, message: String) -> None:
        if self.pending is None:
            return
        mission = self.pending.mission
        expected = f"Task {'One' if mission == 1 else 'Two'} Takeoff Authorized"
        if message.data == expected:
            self._finish_pending("READY", f"MISSION:{mission}")
            return

        lower = message.data.lower()
        reason = None
        if "rejected: busy" in lower:
            reason = "BUSY"
        elif "not landed" in lower:
            reason = "NOT_LANDED"
        elif "arm rejected" in lower:
            reason = "ARM_REJECTED"
        elif "arm timeout" in lower:
            reason = "ARM_TIMEOUT"
        elif "px4 not ready" in lower or "failsafe" in lower:
            reason = "PX4_NOT_READY"
        elif "rejected" in lower or "failed" in lower:
            reason = "CONTROLLER"
        if reason is not None:
            self._finish_pending("NACK", reason)

    def _finish_pending(self, message_type: str, value: str) -> None:
        pending = self.pending
        if pending is None:
            return
        reply = self._send(pending.sequence, message_type, value)
        key = (pending.sequence, "MISSION", str(pending.mission))
        self._cache(key, reply)
        self.pending = None
        self.get_logger().info(f"Mission result {message_type},{value}")

    def _send_ack(self, frame: Frame) -> bytes:
        return self._send(frame.sequence, "ACK", f"{frame.message_type}:{frame.value}")

    def _send(self, sequence: int, message_type: str, value: str) -> bytes:
        reply = encode_frame("RPI", sequence, message_type, value)
        self.serial.write(reply)
        return reply

    def _cache(self, key: tuple[int, str, str], reply: bytes) -> None:
        self.completed[key] = reply
        self.completed.move_to_end(key)
        while len(self.completed) > self.cache_size:
            self.completed.popitem(last=False)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CarSerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
