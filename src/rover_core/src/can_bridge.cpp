#include <cmath>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <numbers>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>

#include "rover_core/can_protocol.hpp"
#include "rover_core/socketcan.hpp"

namespace rover {
using namespace std::chrono_literals;
constexpr auto kFeedbackTimeout = 250ms;

class CanBridge : public rclcpp::Node {
public:
  CanBridge()
      : Node("can_bridge"), interface_(declare_parameter("interface", "can0")),
        radius_(geometry("wheel_radius", 0.065)),
        track_(geometry("wheel_track", 0.32)), bus_(interface_),
        watchdog_(250ms) {
    odometry_ = create_publisher<nav_msgs::msg::Odometry>("wheel/odom", 10);
    diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        "diagnostics", 10);
    commands_ = create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", rclcpp::QoS(1),
        [this](geometry_msgs::msg::Twist::ConstSharedPtr cmd) {
          const auto received = Watchdog::Clock::now();
          if (!feedback_healthy(received) || !std::isfinite(cmd->linear.x) ||
              !std::isfinite(cmd->angular.z) ||
              std::abs(cmd->linear.x) > 10.0 ||
              std::abs(cmd->angular.z) > 20.0) {
            watchdog_.stop();
            return;
          }
          watchdog_.command(inverse_kinematics(cmd->linear.x, cmd->angular.z,
                                               track_, radius_),
                            received);
        });
    timer_ = create_wall_timer(20ms, [this] { tick(); });
  }

  ~CanBridge() override {
    try {
      bus_.send(encode_command({}, command_sequence_++));
    } catch (const std::exception &error) {
      RCLCPP_ERROR(get_logger(), "Final CAN stop failed: %s", error.what());
    }
  }

private:
  double geometry(const char *name, double fallback) {
    const auto value = declare_parameter(name, fallback);
    if (!std::isfinite(value) || value < 0.01 || value > 2.0) {
      throw std::invalid_argument(std::string(name) +
                                  " must be between 0.01 and 2 metres");
    }
    return value;
  }

  bool feedback_healthy(Watchdog::Time time) const {
    return last_feedback_ && time - *last_feedback_ < kFeedbackTimeout &&
           fault_bits_ == 0;
  }

  void tick() {
    try {
      // Bound work per tick even when the receive queue is continuously full.
      for (int count = 0; count < 32; ++count) {
        const auto frame = bus_.receive();
        if (!frame) {
          break;
        }
        if (const auto feedback = decode_feedback(frame->frame)) {
          // Linux supplies a realtime timestamp. Measure its age once and use
          // steady time for the watchdog from here on.
          const auto received = Watchdog::Clock::now();
          const auto age = std::chrono::system_clock::now() - frame->timestamp;
          if (age >= 0ns && age < kFeedbackTimeout) {
            const auto arrived =
                received -
                std::chrono::duration_cast<Watchdog::Clock::duration>(age);
            if (!last_feedback_ || arrived >= *last_feedback_) {
              receive_feedback(*feedback, arrived);
            }
          }
        }
      }
    } catch (const std::exception &error) {
      transport_error_ = true;
      watchdog_.stop();
      RCLCPP_ERROR_THROTTLE(get_logger(), log_clock_, 2000, "%s", error.what());
    }

    const auto current = Watchdog::Clock::now();
    if (!feedback_healthy(current)) {
      watchdog_.stop();
    }
    try {
      bus_.send(encode_command(watchdog_.output(current), command_sequence_++));
    } catch (const std::exception &error) {
      transport_error_ = true;
      watchdog_.stop();
      RCLCPP_ERROR_THROTTLE(get_logger(), log_clock_, 2000, "%s", error.what());
    }
    if (++diagnostics_ticks_ == 10) {
      diagnostics_ticks_ = 0;
      publish_diagnostics(current);
      transport_error_ = false;
    }
  }

  void receive_feedback(const Feedback &feedback, Watchdog::Time received) {
    if (feedback.faults != 0 || !feedback_healthy(received)) {
      watchdog_.stop();
    }
    if (last_feedback_ && feedback.sequence == feedback_sequence_) {
      // A stuck counter cannot restore motion or clear a reported controller
      // fault.
      fault_bits_ |= feedback.faults;
      return;
    }
    fault_bits_ = feedback.faults;
    const double dt =
        last_feedback_
            ? std::chrono::duration<double>(received - *last_feedback_).count()
            : 0.0;
    last_feedback_ = received;
    feedback_sequence_ = feedback.sequence;

    const double speed =
        radius_ * (feedback.velocity.left + feedback.velocity.right) / 2.0;
    const double turn =
        radius_ * (feedback.velocity.right - feedback.velocity.left) / track_;
    if (dt < std::chrono::duration<double>(kFeedbackTimeout).count()) {
      x_ += speed * dt * std::cos(yaw_ + turn * dt / 2.0);
      y_ += speed * dt * std::sin(yaw_ + turn * dt / 2.0);
      yaw_ = std::remainder(yaw_ + turn * dt, 2.0 * std::numbers::pi);
    }

    nav_msgs::msg::Odometry msg;
    msg.header.stamp = now();
    msg.header.frame_id = "odom";
    msg.child_frame_id = "base_link";
    msg.pose.pose.position.x = x_;
    msg.pose.pose.position.y = y_;
    msg.pose.pose.orientation.z = std::sin(yaw_ / 2.0);
    msg.pose.pose.orientation.w = std::cos(yaw_ / 2.0);
    msg.twist.twist.linear.x = speed;
    msg.twist.twist.angular.z = turn;
    msg.twist.covariance[0] = 0.0025;
    msg.twist.covariance[35] = 0.025;
    odometry_->publish(msg);
  }

  void publish_diagnostics(Watchdog::Time time) {
    using Status = diagnostic_msgs::msg::DiagnosticStatus;
    Status status;
    status.name = "rover/motor_bus";
    status.hardware_id = interface_;
    if (transport_error_ || !feedback_healthy(time)) {
      status.level = Status::ERROR;
      status.message = transport_error_ ? "CAN I/O error"
                                        : "Feedback stale or controller fault";
    } else if (!watchdog_.active(time)) {
      status.level = Status::WARN;
      status.message = "Zero output, command missing or invalid";
    } else {
      status.level = Status::OK;
      status.message = "Command and feedback current";
    }
    diagnostic_msgs::msg::KeyValue faults;
    faults.key = "fault_bits";
    faults.value = std::to_string(fault_bits_);
    status.values.push_back(faults);
    diagnostic_msgs::msg::DiagnosticArray msg;
    msg.header.stamp = now();
    msg.status.push_back(status);
    diagnostics_->publish(msg);
  }

  std::string interface_;
  double radius_;
  double track_;
  SocketCan bus_;
  Watchdog watchdog_;
  std::optional<Watchdog::Time> last_feedback_;
  std::uint8_t command_sequence_ = 0;
  std::uint8_t feedback_sequence_ = 0;
  std::uint8_t fault_bits_ = 0;
  int diagnostics_ticks_ = 0;
  bool transport_error_ = false;
  rclcpp::Clock log_clock_{RCL_STEADY_TIME};
  double x_ = 0.0, y_ = 0.0, yaw_ = 0.0;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
      diagnostics_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr commands_;
  rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace rover

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<rover::CanBridge>());
  } catch (const std::exception &error) {
    RCLCPP_FATAL(rclcpp::get_logger("can_bridge"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
}
