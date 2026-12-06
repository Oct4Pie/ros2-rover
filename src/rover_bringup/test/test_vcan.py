import errno
import json
import math
import os
import signal
import socket
import struct
import subprocess
import time
import unittest
from pathlib import Path
from typing import Literal

import launch_testing
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import Twist
from launch.launch_description import LaunchDescription
from launch_ros.actions import Node as LaunchNode
from launch_testing.proc_info_handler import ActiveProcInfoHandler
from nav_msgs.msg import Odometry
from rclpy.node import Node

FRAME = struct.Struct("=IB3x8s")
BODY = struct.Struct("<hhBBBB")
INTERFACE = os.environ.get("ROVER_CAN_INTERFACE", "rovercan0")


def generate_test_description() -> tuple[LaunchDescription, dict[str, LaunchNode]]:
    bridge = LaunchNode(
        package="rover_core",
        executable="can_bridge",
        parameters=[{"interface": INTERFACE, "use_sim_time": True}],
    )
    return LaunchDescription([bridge, launch_testing.actions.ReadyToTest()]), {
        "bridge": bridge
    }


class TestVirtualCan(unittest.TestCase):
    def setUp(self) -> None:
        rclpy.init()
        self.addCleanup(rclpy.try_shutdown)
        self.can = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.addCleanup(self.can.close)
        self.can.bind((INTERFACE,))
        self.can.setblocking(False)
        self.can.setsockopt(
            socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, struct.pack("=II", 0x200, 0x7FF)
        )
        self.node = Node("vcan_acceptance")
        self.addCleanup(self.node.destroy_node)

    def test_motor_watchdog_with_frozen_ros_time(self) -> None:
        self.run_scenario(self.node, self.can)

    def test_queued_feedback(
        self, proc_info: ActiveProcInfoHandler, bridge: LaunchNode
    ) -> None:
        proc_info.assertWaitForStartup(bridge)
        pid = proc_info[bridge].pid
        publisher = self.node.create_publisher(Twist, "/cmd_vel", 1)
        deadline = time.monotonic() + 9
        while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.assertGreater(publisher.get_subscription_count(), 0)
        self.receive_commands(self.can)

        os.kill(pid, signal.SIGSTOP)
        try:
            deadline = time.monotonic() + 2
            while (
                not Path(f"/proc/{pid}/status")
                .read_text()
                .split("State:")[1]
                .lstrip()
                .startswith("T")
            ):
                self.assertLess(time.monotonic(), deadline)
                time.sleep(0.005)
            self.can.send(FRAME.pack(0x201, 8, BODY.pack(400, 400, 101, 0, 1, 0)))
            time.sleep(0.30)
        finally:
            os.kill(pid, signal.SIGCONT)

        command = Twist()
        command.linear.x = 0.26
        wheels: list[tuple[int, int]] = []
        deadline = time.monotonic() + 0.16
        while time.monotonic() < deadline:
            publisher.publish(command)
            rclpy.spin_once(self.node, timeout_sec=0.01)
            wheels.extend(wheel for _, wheel in self.receive_commands(self.can))
        self.assertEqual(set(wheels), {(0, 0)})

    def test_recovery_requires_fresh_inputs(self) -> None:
        publisher = self.node.create_publisher(Twist, "/cmd_vel", 1)
        diagnostics: list[DiagnosticStatus] = []

        def capture_diagnostics(msg: DiagnosticArray) -> None:
            diagnostics.extend(msg.status)

        self.node.create_subscription(
            DiagnosticArray, "/diagnostics", capture_diagnostics, 10
        )
        deadline = time.monotonic() + 9
        while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.assertGreater(publisher.get_subscription_count(), 0)

        sequence = 253

        def exchange(
            duration: float,
            speed: float | None,
            feedback: Literal["healthy", "fault", "duplicate", "bad_version", "none"],
            *,
            link_down: bool = False,
        ) -> list[tuple[int, int]]:
            nonlocal sequence
            wheels: list[tuple[int, int]] = []
            deadline = time.monotonic() + duration
            next_send = 0.0
            while (now := time.monotonic()) < deadline:
                if now >= next_send:
                    if feedback != "none":
                        if feedback not in ("duplicate", "fault"):
                            sequence = (sequence + 1) % 256
                        fault = 4 if feedback == "fault" else 0
                        version = 2 if feedback == "bad_version" else 1
                        self.can.send(
                            FRAME.pack(
                                0x201,
                                8,
                                BODY.pack(400, 400, sequence, fault, version, 0),
                            )
                        )
                    if speed is not None:
                        command = Twist()
                        command.linear.x = speed
                        publisher.publish(command)
                    next_send = now + 0.02
                try:
                    wheels.extend(wheel for _, wheel in self.receive_commands(self.can))
                except OSError as error:
                    if not link_down or error.errno != errno.ENETDOWN:
                        raise
                rclpy.spin_once(self.node, timeout_sec=0.005)
            return wheels

        stopped, moving = (0, 0), (400, 400)
        exchange(0.32, None, "none")
        self.assertEqual(set(exchange(0.12, 0.26, "none")), {stopped})
        self.assertEqual(set(exchange(0.12, None, "healthy")), {stopped})
        self.assertIn(moving, exchange(0.12, 0.26, "healthy"))

        # Even a fault on a repeated counter must stop motion. Healthy duplicates
        # then arrive well inside the watchdog window, so timeout alone cannot pass.
        self.assertIn(stopped, exchange(0.10, 0.26, "fault"))
        self.assertEqual(set(exchange(0.10, 0.26, "duplicate")), {stopped})
        self.assertEqual(set(exchange(0.12, None, "healthy")), {stopped})
        self.assertIn(moving, exchange(0.12, 0.26, "healthy"))

        self.assertIn(stopped, exchange(0.12, math.nan, "healthy"))
        self.assertEqual(set(exchange(0.12, None, "healthy")), {stopped})
        self.assertIn(moving, exchange(0.12, 0.26, "healthy"))

        self.assertIn(stopped, exchange(0.34, 0.26, "bad_version"))
        self.assertEqual(set(exchange(0.12, 0.26, "bad_version")), {stopped})
        self.assertEqual(set(exchange(0.12, None, "healthy")), {stopped})
        self.assertIn(moving, exchange(0.12, 0.26, "healthy"))

        diagnostics.clear()
        subprocess.run(["ip", "link", "set", "dev", INTERFACE, "down"], check=True)
        try:
            exchange(0.34, 0.26, "none", link_down=True)
            self.assertTrue(
                any(
                    status.level == DiagnosticStatus.ERROR
                    and status.message == "CAN I/O error"
                    for status in diagnostics
                ),
                f"Expected a transport error with the link down, saw {diagnostics}",
            )
        finally:
            subprocess.run(["ip", "link", "set", "dev", INTERFACE, "up"], check=True)
        self.assertEqual(set(exchange(0.12, None, "healthy")), {stopped})
        self.assertIn(moving, exchange(0.12, 0.26, "healthy"))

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
                    self.assertIsNone(
                        zero_latency, "Expired commands must stay stopped"
                    )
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
                    failed = now - start > 0.35
                    fault = 4 if failed and scenario == "fault" else 0
                    if not failed or scenario != "stuck_counter":
                        sequence = (sequence + 1) % 256
                    can.send(
                        FRAME.pack(0x201, 8, BODY.pack(400, 400, sequence, fault, 1, 0))
                    )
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

    def receive_commands(
        self, can: socket.socket
    ) -> list[tuple[float, tuple[int, int]]]:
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
