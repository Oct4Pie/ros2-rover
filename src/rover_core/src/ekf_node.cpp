#include <tf2_ros/transform_broadcaster.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <map>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "rover_core/ekf.hpp"

namespace rover {

class EkfNode : public rclcpp::Node {
public:
  EkfNode()
      : Node("rover_ekf"), process_variance_(process_variances()),
        filter_(process_variance_), broadcaster_(*this) {
    odom_frame_ = declare_parameter("odom_frame", "odom");
    base_frame_ = declare_parameter("base_frame", "base_link");
    speed_variance_ = variance("wheel_speed_variance", 0.0025);
    rate_variance_ = variance("wheel_rate_variance", 0.025);
    gyro_variance_ = variance("gyro_variance", 0.0004);
    publisher_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    wheels_ = create_subscription<nav_msgs::msg::Odometry>(
        "wheel/odom", rclcpp::SensorDataQoS(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
          queue(msg->header.stamp,
                {true, msg->twist.twist.linear.x, msg->twist.twist.angular.z});
        });
    imu_ = create_subscription<sensor_msgs::msg::Imu>(
        "imu/data", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
          if (msg->angular_velocity_covariance[0] != -1.) {
            queue(msg->header.stamp, {false, msg->angular_velocity.z, 0.0});
          }
        });
    timer_ =
        create_wall_timer(std::chrono::milliseconds(10), [this] { process(); });
  }

private:
  struct Observation {
    bool wheels;
    double first;
    double second;
  };

  double variance(const std::string &name, double fallback) {
    const double value = declare_parameter(name, fallback);
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument(name + " must be finite and positive");
    }
    return value;
  }

  Ekf::State process_variances() {
    const auto defaults = Ekf::default_process_variance();
    const auto values = declare_parameter(
        "process_variance",
        std::vector<double>(defaults.data(), defaults.data() + Ekf::Count));
    if (values.size() != Ekf::Count) {
      throw std::invalid_argument("process_variance must contain six values");
    }
    return Eigen::Map<const Ekf::State>(values.data());
  }

  void queue(const builtin_interfaces::msg::Time &stamp,
             Observation observation) {
    // rclcpp::Time throws for negative seconds and normalizes an oversized
    // nanosecond field.
    if (stamp.sec < 0 || stamp.nanosec >= 1'000'000'000) {
      return;
    }
    const rclcpp::Time time(stamp, get_clock()->get_clock_type());
    const double first_limit = observation.wheels ? 50.0 : 10'000.0;
    if (time.nanoseconds() <= 0 || !std::isfinite(observation.first) ||
        !std::isfinite(observation.second) ||
        std::abs(observation.first) > first_limit ||
        std::abs(observation.second) > 10'000.0 ||
        time > now() + rclcpp::Duration::from_seconds(0.25)) {
      return;
    }
    if (pending_.size() < 512) {
      pending_.emplace(time, observation);
    }
  }

  void process() {
    const auto clock_now = now();
    if (last_clock_ && clock_now < *last_clock_) {
      pending_.clear();
      last_sample_.reset();
      last_wheels_.reset();
      filter_ = Ekf(process_variance_);
    }
    last_clock_ = clock_now;
    // Two independent DDS subscriptions can deliver adjacent sensor stamps out
    // of order.
    const auto ready = clock_now.nanoseconds() - 40'000'000;
    const auto motion_timeout = rclcpp::Duration::from_seconds(0.5);
    while (!pending_.empty() &&
           pending_.begin()->first.nanoseconds() <= ready) {
      const auto [stamp, observation] = *pending_.begin();
      pending_.erase(pending_.begin());
      if (last_sample_ && stamp < *last_sample_) {
        continue;
      }
      if (last_sample_) {
        const auto dt = stamp - *last_sample_;
        if (dt > motion_timeout) {
          filter_.reset_motion(dt.seconds());
          last_wheels_.reset();
        } else if (last_wheels_ && stamp - *last_wheels_ >= motion_timeout) {
          // Predict with wheel velocity only up to its deadline, even when gyro
          // data keeps arriving and the next observation straddles that
          // deadline.
          const auto expiry = *last_wheels_ + motion_timeout;
          filter_.predict((expiry - *last_sample_).seconds());
          filter_.reset_motion(motion_timeout.seconds());
          filter_.predict((stamp - expiry).seconds());
          last_wheels_.reset();
        } else {
          filter_.predict(dt.seconds());
        }
      }
      last_sample_ = stamp;
      if (observation.wheels) {
        last_wheels_ = stamp;
        filter_.observe_wheels(observation.first, observation.second,
                               speed_variance_, rate_variance_);
      } else {
        filter_.observe_gyro(observation.first, gyro_variance_);
      }
      publish(stamp);
    }
  }

  void publish(const rclcpp::Time &stamp) {
    const auto &state = filter_.state();
    const auto &covariance = filter_.covariance();
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = state(Ekf::X);
    odom.pose.pose.position.y = state(Ekf::Y);
    odom.pose.pose.orientation.z = std::sin(state(Ekf::Yaw) / 2.0);
    odom.pose.pose.orientation.w = std::cos(state(Ekf::Yaw) / 2.0);
    odom.twist.twist.linear.x = state(Ekf::Speed);
    odom.twist.twist.angular.z = state(Ekf::TurnRate);
    for (int axis : {2, 3, 4}) {
      odom.pose.covariance[6 * axis + axis] = 1e6;
    }
    for (int axis : {1, 2, 3, 4}) {
      odom.twist.covariance[6 * axis + axis] = 1e6;
    }
    constexpr std::array<int, 3> pose_axes{0, 1, 5};
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        odom.pose.covariance[6 * pose_axes[row] + pose_axes[col]] =
            covariance(row, col);
      }
    }
    odom.twist.covariance[0] = covariance(Ekf::Speed, Ekf::Speed);
    odom.twist.covariance[5] = covariance(Ekf::Speed, Ekf::TurnRate);
    odom.twist.covariance[30] = covariance(Ekf::TurnRate, Ekf::Speed);
    odom.twist.covariance[35] = covariance(Ekf::TurnRate, Ekf::TurnRate);
    publisher_->publish(odom);

    geometry_msgs::msg::TransformStamped transform;
    transform.header = odom.header;
    transform.child_frame_id = base_frame_;
    transform.transform.translation.x = state(Ekf::X);
    transform.transform.translation.y = state(Ekf::Y);
    transform.transform.rotation = odom.pose.pose.orientation;
    broadcaster_.sendTransform(transform);
  }

  const Ekf::State process_variance_;
  Ekf filter_;
  tf2_ros::TransformBroadcaster broadcaster_;
  std::string odom_frame_, base_frame_;
  double speed_variance_, rate_variance_, gyro_variance_;
  std::optional<rclcpp::Time> last_clock_, last_sample_, last_wheels_;
  std::multimap<rclcpp::Time, Observation> pending_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheels_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_;
  rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace rover

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rover::EkfNode>());
  rclcpp::shutdown();
}
