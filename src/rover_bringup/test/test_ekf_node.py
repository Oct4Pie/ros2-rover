"""Exercise the installed estimator through DDS with a manually stepped ROS clock."""

import math
import time
import unittest
from collections.abc import Callable

import launch_testing
import rclpy
from builtin_interfaces.msg import Time
from launch.launch_description import LaunchDescription
from launch_ros.actions import Node as LaunchNode
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage


def generate_test_description() -> LaunchDescription:
    return LaunchDescription(
        [
            LaunchNode(
                package="rover_core", executable="ekf_node", parameters=[{"use_sim_time": True}]
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


def stamp(ms: int) -> Time:
    seconds, remainder = divmod(ms, 1000)
    return Time(sec=seconds, nanosec=remainder * 1_000_000)


class TestEkfNode(unittest.TestCase):
    def setUp(self) -> None:
        rclpy.init()
        self.addCleanup(rclpy.try_shutdown)
        self.node = Node("ekf_acceptance")
        self.addCleanup(self.node.destroy_node)
        self.clock = self.node.create_publisher(Clock, "/clock", 10)
        self.wheels = self.node.create_publisher(Odometry, "/wheel/odom", 10)
        self.imu = self.node.create_publisher(Imu, "/imu/data", 10)
        self.odometry: list[Odometry] = []
        self.transforms: list[TFMessage] = []
        output = self.node.create_subscription(Odometry, "/odom", self.odometry.append, 20)
        tf = self.node.create_subscription(TFMessage, "/tf", self.transforms.append, 20)
        self.wait_for(
            lambda: all(pub.get_subscription_count() for pub in (self.clock, self.wheels, self.imu))
            and output.get_publisher_count() > 0
            and tf.get_publisher_count() > 0,
            "EKF topic discovery",
        )
        # Discovery alone does not guarantee delivery of the first best-effort sample.
        # Exchange warm-up observations before sending any one-shot test inputs.
        self.advance(1000)
        deadline = time.monotonic() + 3
        warmup_stamps = [stamp(1400), stamp(1410)]
        while time.monotonic() < deadline:
            self.clock.publish(Clock(clock=stamp(1500)))
            self.wheel(1400, speed=0.0)
            self.gyro(1410)
            self.drain()
            if all(
                any(msg.header.stamp == item for msg in self.odometry) for item in warmup_stamps
            ):
                break
        else:
            self.fail("EKF did not receive both warm-up observations")
        # Rewind the shared process so warm-up observations cannot affect assertions.
        self.advance(1000)
        self.advance(10_000)
        self.odometry.clear()
        self.transforms.clear()

    def wait_for(self, ready: Callable[[], bool], description: str) -> None:
        deadline = time.monotonic() + 3
        while not ready() and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.01)
        self.assertTrue(ready(), description)

    def drain(self, seconds: float = 0.075) -> None:
        # Allow multiple 10 ms wall-timer ticks at the fixed simulation timestamp.
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.005)

    def advance(self, ms: int) -> None:
        self.clock.publish(Clock(clock=stamp(ms)))
        self.drain()

    def wheel(self, ms: int, speed: float = 1.0, turn: float = 0.0) -> None:
        msg = Odometry()
        msg.header.stamp = stamp(ms)
        msg.twist.twist.linear.x = speed
        msg.twist.twist.angular.z = turn
        self.wheels.publish(msg)

    def gyro(self, ms: int, rate: float = 0.0, *, unavailable: bool = False) -> None:
        msg = Imu()
        msg.header.stamp = stamp(ms)
        msg.angular_velocity.z = rate
        if unavailable:
            msg.angular_velocity_covariance[0] = -1.0
        self.imu.publish(msg)

    def sample(self, ms: int) -> Odometry:
        self.advance(ms + 40)
        self.wait_for(
            lambda: bool(self.odometry) and self.odometry[-1].header.stamp == stamp(ms),
            f"Missing odometry at {ms} ms",
        )
        return self.odometry[-1]

    def test_reorders_within_window_keeps_equal_stamps_and_drops_late_data(self) -> None:
        self.advance(10_100)
        self.wheel(10_100, speed=0.0)
        self.drain()
        self.gyro(10_080, rate=0.1)
        self.wheel(10_100, speed=2.0)
        self.drain()
        self.assertEqual(self.odometry, [], "Samples escaped the reorder window")
        self.advance(10_139)
        self.wait_for(lambda: bool(self.odometry), "Missing gyro sample inside cutoff")
        self.assertEqual([msg.header.stamp for msg in self.odometry], [stamp(10_080)])
        self.sample(10_100)
        self.wait_for(lambda: len(self.odometry) >= 3, "Missing second equal-time wheel sample")
        latest = self.odometry[-1]
        self.assertEqual(
            [msg.header.stamp for msg in self.odometry],
            [stamp(10_080), stamp(10_100), stamp(10_100)],
        )
        self.assertAlmostEqual(self.odometry[-2].twist.twist.linear.x, 0.0)
        self.assertGreater(latest.twist.twist.linear.x, 0.8)

        self.wheel(10_090, speed=-10.0)
        self.wheel(10_150, speed=2.0)
        fresh = self.sample(10_150)
        self.assertEqual(len(self.odometry), 4)
        self.assertGreater(fresh.twist.twist.linear.x, 0.8)

    def test_malformed_observations_do_not_publish_or_kill_the_node(self) -> None:
        self.wheel(10_000)
        before = self.sample(10_000)
        self.wheel(-1000)
        malformed = Odometry()
        malformed.header.stamp = Time(sec=9, nanosec=1_070_000_000)
        self.wheels.publish(malformed)
        self.wheel(0)
        self.wheel(10_080, speed=math.nan)
        self.wheel(20_000)
        self.gyro(10_090, rate=3.0, unavailable=True)
        self.wheel(10_081, speed=1e300)
        self.wheel(10_082, turn=-1e300)
        self.gyro(10_083, rate=1e300)
        self.drain()
        self.wheel(10_100, speed=before.twist.twist.linear.x)
        after = self.sample(10_100)
        self.assertEqual(
            [msg.header.stamp for msg in self.odometry], [stamp(10_000), stamp(10_100)]
        )
        self.assertAlmostEqual(after.pose.pose.position.x, before.twist.twist.linear.x * 0.1)
        self.assertAlmostEqual(after.twist.twist.angular.z, 0.0)

    def test_gyro_cannot_keep_expired_wheel_speed_alive(self) -> None:
        self.wheel(10_000)
        speed = self.sample(10_000).twist.twist.linear.x
        self.assertGreater(speed, 0.9)
        self.advance(10_450)
        self.gyro(10_450)
        before = self.sample(10_450).pose.pose.position.x
        self.assertAlmostEqual(before, speed * 0.45)
        self.gyro(10_650)
        expired = self.sample(10_650)
        self.assertAlmostEqual(expired.pose.pose.position.x, speed * 0.5)
        self.assertEqual(expired.twist.twist.linear.x, 0.0)
        self.gyro(10_750)
        self.assertAlmostEqual(self.sample(10_750).pose.pose.position.x, speed * 0.5)
        self.wheel(10_850, speed=-1.0)
        self.assertLess(self.sample(10_850).twist.twist.linear.x, -0.8)

    def test_input_gap_holds_pose_and_rewind_discards_pending_observations(self) -> None:
        self.wheel(10_000, turn=0.5)
        self.sample(10_000)
        self.wheel(10_200, turn=0.5)
        before = self.sample(10_200)
        self.assertGreater(before.pose.pose.position.x, 0.1)
        self.advance(11_000)
        self.gyro(11_000)
        recovered = self.sample(11_000)
        self.assertEqual(recovered.pose.pose.position, before.pose.pose.position)
        self.assertEqual(recovered.twist.twist.linear.x, 0.0)
        self.assertGreater(recovered.pose.covariance[0], before.pose.covariance[0] + 0.5)

        self.wheel(11_200, speed=5.0)
        self.drain()
        self.advance(1000)
        self.wheel(1000)
        reset = self.sample(1000)
        self.assertEqual(reset.pose.pose.position.x, 0.0)
        self.assertEqual((reset.header.frame_id, reset.child_frame_id), ("odom", "base_link"))
        self.advance(11_300)
        self.assertEqual(self.odometry[-1].header.stamp, stamp(1000))
        self.wait_for(
            lambda: any(
                message.transforms[0].header.stamp == stamp(1000) for message in self.transforms
            ),
            "Missing odom to base_link transform after rewind",
        )
        transform = next(
            message.transforms[0]
            for message in self.transforms
            if message.transforms[0].header.stamp == stamp(1000)
        )
        self.assertEqual(transform.header, reset.header)
        self.assertEqual(transform.child_frame_id, reset.child_frame_id)
        self.assertEqual(transform.transform.translation.x, reset.pose.pose.position.x)
        self.assertEqual(transform.transform.rotation, reset.pose.pose.orientation)
