import json
import math
import os
import signal
import subprocess
import tempfile
import time
import unittest
from collections.abc import Callable
from pathlib import Path

import launch_testing
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description import LaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rover_bringup_tools.evaluation import Point, score
from std_msgs.msg import String


def generate_test_description() -> LaunchDescription:
    share = Path(get_package_share_directory("rover_bringup"))
    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(share / "launch" / "sim.launch.py"))
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


def stamp_of(msg: Odometry) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9


def map_goal(node: Node, x: float, y: float, yaw: float) -> NavigateToPose.Goal:
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = "map"
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x = x
    goal.pose.pose.position.y = y
    goal.pose.pose.orientation.z = math.sin(yaw / 2)
    goal.pose.pose.orientation.w = math.cos(yaw / 2)
    return goal


class TestNavigation(unittest.TestCase):
    def test_patrol_and_localization(self) -> None:
        share = Path(get_package_share_directory("rover_bringup"))
        goals = yaml.safe_load((share / "config" / "waypoints.yaml").read_text())[
            "waypoints"
        ]
        rclpy.init()
        try:
            node = Node(
                "patrol_acceptance",
                parameter_overrides=[Parameter("use_sim_time", value=True)],
            )
            try:
                self.run_patrol(node, goals)
            finally:
                node.destroy_node()
        finally:
            rclpy.try_shutdown()

    def test_patrol_cli_timeout(self) -> None:
        with tempfile.TemporaryDirectory(prefix="rover-waypoints-test-") as directory:
            route = Path(directory) / "route.yaml"
            route.write_text("waypoints: [[2.5, 2.5, 0.0]]\n", encoding="utf-8")
            patrol = subprocess.run(
                [
                    "ros2",
                    "run",
                    "rover_bringup",
                    "patrol",
                    "--waypoints",
                    str(route),
                    "--timeout",
                    "0.5",
                    "--ros-args",
                    "-p",
                    "use_sim_time:=true",
                ],
                capture_output=True,
                text=True,
                timeout=75,
            )
            output = patrol.stdout + patrol.stderr
            self.assertEqual(patrol.returncode, 1, output)
            self.assertIn("timed out, cancellation confirmed", output)

    def test_sim_mcap_readback(self) -> None:
        root = Path(__file__).resolve().parents[3]
        with tempfile.TemporaryDirectory(prefix="rover-record-test-") as directory:
            bag = Path(directory) / "workshop run"
            recorder = subprocess.Popen(
                [str(root / "scripts" / "record-bag.sh"), str(bag)], cwd=root
            )
            try:
                deadline = time.monotonic() + 8
                while not list(bag.glob("*.mcap")):
                    self.assertIsNone(
                        recorder.poll(), "Recorder exited before creating an MCAP"
                    )
                    self.assertLess(
                        time.monotonic(), deadline, "Recorder did not discover /clock"
                    )
                    time.sleep(0.1)
                time.sleep(3.0)
            finally:
                if recorder.poll() is None:
                    recorder.send_signal(signal.SIGINT)
                    try:
                        recorder.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        recorder.kill()
                        recorder.wait()
                        raise

            self.assertEqual(recorder.returncode, 0)
            info = subprocess.check_output(
                ["ros2", "bag", "info", str(bag)], text=True, timeout=10
            )
            self.assertIn("mcap", info)
            metadata = yaml.safe_load(
                (bag / "metadata.yaml").read_text(encoding="utf-8")
            )
            channels = metadata["rosbag2_bagfile_information"][
                "topics_with_message_count"
            ]
            recorded = {
                channel["topic_metadata"]["name"]
                for channel in channels
                if channel["message_count"] > 0
            }
            self.assertTrue(
                {"/clock", "/map", "/odom", "/scan", "/tf", "/tf_static"} <= recorded
            )

    def run_patrol(self, node: Node, goals: list[list[float]]) -> None:
        streams: dict[str, list[Point]] = {
            name: [] for name in ("truth", "wheel", "custom_ekf", "robot_localization")
        }
        maps: list[OccupancyGrid] = []
        latest_truth: list[Odometry] = []
        metrics: list[dict] = []

        def callback(name: str) -> Callable[[Odometry], None]:
            points = streams[name]

            def capture(msg: Odometry) -> None:
                p = msg.pose.pose.position
                points.append((stamp_of(msg), p.x, p.y))
                if name == "truth":
                    latest_truth[:] = [msg]

            return capture

        for name, topic in (
            ("truth", "/sim/ground_truth"),
            ("wheel", "/wheel/odom"),
            ("custom_ekf", "/odom"),
            ("robot_localization", "/baseline/odom"),
        ):
            node.create_subscription(
                Odometry, topic, callback(name), qos_profile_sensor_data
            )
        node.create_subscription(
            OccupancyGrid,
            "/map",
            lambda msg: maps.__setitem__(slice(None), [msg]),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

        def capture_metrics(msg: String) -> None:
            metrics.append(json.loads(msg.data))

        node.create_subscription(String, "/metrics", capture_metrics, 10)
        action = ActionClient(node, NavigateToPose, "/navigate_to_pose")
        state = node.create_client(GetState, "/bt_navigator/get_state")
        deadline = time.monotonic() + 55.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if (
                maps
                and latest_truth
                and action.server_is_ready()
                and state.service_is_ready()
            ):
                future = state.call_async(GetState.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=0.5)
                if (
                    future.done()
                    and future.result().current_state.id == State.PRIMARY_STATE_ACTIVE
                ):
                    break
                if not future.done():
                    state.remove_pending_request(future)
        else:
            self.fail(
                f"Stack did not become ready, map={bool(maps)}, "
                f"sample counts={ {key: len(value) for key, value in streams.items()} }"
            )
        self.assertIn(100, maps[-1].data)
        self.assertIn(0, maps[-1].data)

        offsets = []
        start = stamp_of(latest_truth[-1])
        for x, y, yaw in goals:
            sent = action.send_goal_async(map_goal(node, x, y, yaw))
            rclpy.spin_until_future_complete(node, sent, timeout_sec=10.0)
            self.assertTrue(sent.done(), f"Action response timed out for {(x, y)}")
            handle = sent.result()
            self.assertTrue(handle.accepted, f"Waypoint {(x, y)} was rejected")
            completion = handle.get_result_async()
            rclpy.spin_until_future_complete(node, completion, timeout_sec=55.0)
            self.assertTrue(completion.done(), f"Waypoint {(x, y)} timed out")
            outcome = completion.result()
            self.assertEqual(
                outcome.status, GoalStatus.STATUS_SUCCEEDED, f"{(x, y)}: {outcome}"
            )
            measurement = latest_truth[-1]
            pose = measurement.pose.pose
            distance = math.hypot(x - pose.position.x, y - pose.position.y)
            azimuth = math.atan2(
                2
                * (
                    pose.orientation.w * pose.orientation.z
                    + pose.orientation.x * pose.orientation.y
                ),
                1 - 2 * (pose.orientation.y**2 + pose.orientation.z**2),
            )
            heading = abs(math.remainder(yaw - azimuth, 2 * math.pi))
            self.assertLessEqual(
                (node.get_clock().now().nanoseconds / 1e9) - stamp_of(measurement),
                0.25,
                "Gazebo truth must still be fresh",
            )
            offsets.append(
                {
                    "goal": [x, y, yaw],
                    "actual_xy_m": [pose.position.x, pose.position.y],
                    "position_m": distance,
                    "heading_rad": heading,
                }
            )
            print(f"WAYPOINT {offsets[-1]}", flush=True)
            self.assertLessEqual(distance, 0.30)
            self.assertLessEqual(heading, 0.35)

        finish = stamp_of(latest_truth[-1])
        truth_stream = streams.pop("truth")
        truth = [point for point in truth_stream if start <= point[0] <= finish]
        result = score(truth, streams)
        self.assertEqual(set(result), set(streams))
        self.assertGreaterEqual(
            result["custom_ekf"]["samples"], max(100, int(0.80 * len(truth)))
        )
        self.assertLess(result["custom_ekf"]["rmse_m"], 0.35)
        self.assertTrue(
            any(window.get("odom", {}).get("interval_count", 0) for window in metrics)
        )
        report = {
            "waypoints": offsets,
            "estimation": result,
            "truth_sample_count": len(truth),
            "simulated_seconds": finish - start,
            "ground_truth_txy": truth,
            "active_metrics": [
                window
                for window in metrics
                if window.get("cmd_vel", {}).get("interval_count", 0) > 20
            ],
        }
        report["cancel_settled_max_motion_m"] = self.cancel_moving_goal(
            node, action, goals[1], truth_stream
        )
        summary = {
            key: value for key, value in report.items() if key != "ground_truth_txy"
        }
        print(f"ROVER_NAVIGATION_RESULT {json.dumps(summary)}", flush=True)
        if output := os.environ.get("ROVER_RESULTS_DIR"):
            (Path(output) / "navigation.json").write_text(
                json.dumps(report, indent=2) + "\n"
            )

    def cancel_moving_goal(
        self, node: Node, action: ActionClient, goal: list[float], truth: list[Point]
    ) -> float:
        def wait_for_truth(predicate: Callable[[], bool], description: str) -> None:
            deadline = time.monotonic() + 20.0
            while not predicate() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            self.assertTrue(predicate(), description)

        _, start_x, start_y = truth[-1]
        sent = action.send_goal_async(map_goal(node, *goal))
        rclpy.spin_until_future_complete(node, sent, timeout_sec=10.0)
        handle = sent.result()
        assert handle is not None, "Cancel scenario goal response timed out"
        self.assertTrue(handle.accepted)
        completion = handle.get_result_async()
        wait_for_truth(
            lambda: math.hypot(truth[-1][1] - start_x, truth[-1][2] - start_y) > 0.08,
            "The chassis never started the return leg",
        )
        self.assertFalse(completion.done(), "The return leg already finished")
        cancel = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(node, cancel, timeout_sec=5.0)
        response = cancel.result()
        assert response is not None, "Nav2 did not respond to the cancel request"
        self.assertIn(
            handle.goal_id,
            [goal_info.goal_id for goal_info in response.goals_canceling],
        )
        rclpy.spin_until_future_complete(node, completion, timeout_sec=10.0)
        outcome = completion.result()
        assert outcome is not None, "Canceled goal did not reach a terminal state"
        self.assertEqual(outcome.status, GoalStatus.STATUS_CANCELED)

        settle_at = truth[-1][0] + 0.35
        wait_for_truth(
            lambda: truth[-1][0] >= settle_at + 0.65,
            "Ground truth stopped after cancel",
        )
        settled = [(x, y) for stamp, x, y in truth if stamp >= settle_at]
        self.assertGreaterEqual(len(settled), 10)
        x0, y0 = settled[0]
        excursion = max(math.hypot(x - x0, y - y0) for x, y in settled)
        self.assertLess(excursion, 0.05, "The chassis kept driving after cancellation")
        return excursion
