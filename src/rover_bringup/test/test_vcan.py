import json
import os
import socket
import struct
import time
import unittest
from pathlib import Path

import launch_testing
import rclpy
from geometry_msgs.msg import Twist
from launch.launch_description import LaunchDescription
from launch_ros.actions import Node as LaunchNode
from nav_msgs.msg import Odometry
from rclpy.node import Node

FRAME = struct.Struct("=IB3x8s")
BODY = struct.Struct("<hhBBBB")
INTERFACE = os.environ.get("ROVER_CAN_INTERFACE", "rovercan0")


def generate_test_description() -> LaunchDescription:
    return LaunchDescription(
        [
            LaunchNode(
                package="rover_core",
                executable="can_bridge",
                parameters=[{"interface": INTERFACE, "use_sim_time": True}],
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestVirtualCan(unittest.TestCase):
    def test_motor_watchdog_with_frozen_ros_time(self) -> None:
        rclpy.init()
        self.addCleanup(rclpy.try_shutdown)
        with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as can:
            can.bind((INTERFACE,))
            can.setblocking(False)
            can.setsockopt(
                socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, struct.pack("=II", 0x200, 0x7FF)
            )
            node = Node("vcan_acceptance")
            try:
                self.run_scenario(node, can)
            finally:
                node.destroy_node()

    def run_scenario(self, node: Node, can: socket.socket) -> None:
        publisher = node.create_publisher(Twist, "/cmd_vel", 1)
        telemetry: list[Odometry] = []
        node.create_subscription(Odometry, "/wheel/odom", telemetry.append, 10)
        command = Twist()
        command.linear.x = 0.26
        deadline = time.monotonic() + 9
        while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        self.assertGreater(publisher.get_subscription_count(), 0)

        sequence = 0
        last_command = time.monotonic()
        active_seen = False
        last_feedback = 0.0
        moving_until = last_command + 0.55
        zero_latency = None
        expected = (400, 400)
        while time.monotonic() < moving_until + 0.55:
            now = time.monotonic()
            if now - last_feedback >= 0.02:
                can.send(FRAME.pack(0x201, 8, BODY.pack(400, 400, sequence, 0, 1, 0)))
                sequence = (sequence + 1) % 256
                last_feedback = now
            if now < moving_until and now - last_command >= 0.036:
                publisher.publish(command)
                last_command = time.monotonic()
            for timestamp, wheels in self.receive_commands(can):
                if wheels == expected:
                    active_seen = True
                    self.assertIsNone(zero_latency, "Expired commands must stay stopped")
                if (
                    active_seen
                    and timestamp >= moving_until
                    and wheels == (0, 0)
                    and zero_latency is None
                ):
                    zero_latency = timestamp - last_command
            rclpy.spin_once(node, timeout_sec=0.005)

        self.assertTrue(active_seen)
        self.assertIsNotNone(zero_latency)
        assert zero_latency is not None
        self.assertGreaterEqual(zero_latency, 0.22)
        self.assertLessEqual(zero_latency, 0.35)
        self.assertTrue(telemetry)
        self.assertAlmostEqual(telemetry[-1].twist.twist.linear.x, 0.26)
        self.assertEqual(telemetry[-1].header.stamp.sec, 0)
        self.assertEqual(telemetry[-1].header.stamp.nanosec, 0)

        sequence = (sequence - 1) % 256
        report = {"command_timeout_to_zero_ms": zero_latency * 1000}
        for scenario, limit in (("fault", 0.12), ("stuck_counter", 0.35)):
            active_seen = False
            fault_at = None
            fault_stop = None
            start = time.monotonic()
            while time.monotonic() < start + 0.9:
                now = time.monotonic()
                if now - last_feedback >= 0.02:
                    # Keep sending commands during both interlock failures.
                    failed = now - start > 0.35
                    fault = 4 if failed and scenario == "fault" else 0
                    if not failed or scenario != "stuck_counter":
                        sequence = (sequence + 1) % 256
                    can.send(FRAME.pack(0x201, 8, BODY.pack(400, 400, sequence, fault, 1, 0)))
                    last_feedback = now
                    if failed and fault_at is None:
                        fault_at = now
                    publisher.publish(command)
                for timestamp, wheels in self.receive_commands(can):
                    if wheels == expected:
                        self.assertIsNone(fault_stop, f"{scenario} restarted motion")
                        active_seen = True
                    if (
                        active_seen
                        and fault_at is not None
                        and wheels == (0, 0)
                        and fault_stop is None
                    ):
                        fault_stop = timestamp - fault_at
                rclpy.spin_once(node, timeout_sec=0.005)
            self.assertTrue(active_seen, f"{scenario} never moved")
            self.assertIsNotNone(fault_stop, f"{scenario} never stopped")
            assert fault_stop is not None
            self.assertLessEqual(fault_stop, limit)
            report[f"{scenario}_to_zero_ms"] = fault_stop * 1000
        print(f"ROVER_CAN_RESULT {json.dumps(report)}", flush=True)
        if output := os.environ.get("ROVER_RESULTS_DIR"):
            (Path(output) / "vcan.json").write_text(json.dumps(report, indent=2) + "\n")

    def receive_commands(self, can: socket.socket) -> list[tuple[float, tuple[int, int]]]:
        commands: list[tuple[float, tuple[int, int]]] = []
        while True:
            try:
                frame = can.recv(FRAME.size)
            except BlockingIOError:
                return commands
            frame_id, size, data = FRAME.unpack(frame)
            self.assertEqual((frame_id, size), (0x200, 8))
            left, right, _, reserved, version, tail = BODY.unpack(data)
            self.assertEqual((reserved, version, tail), (0, 1, 0))
            commands.append((time.monotonic(), (left, right)))
