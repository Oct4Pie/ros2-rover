#include "rover_core/can_protocol.hpp"

#include <algorithm>
#include <cmath>

namespace rover {
namespace {

constexpr double kScale = 100.0;
constexpr double kMaxWheelRate = 16.0;
constexpr std::uint8_t kProtocolVersion = 1;

void write_rate(std::uint8_t *bytes, double rate) {
  const auto encoded = static_cast<std::uint16_t>(std::lround(rate * kScale));
  bytes[0] = static_cast<std::uint8_t>(encoded);
  bytes[1] = static_cast<std::uint8_t>(encoded >> 8);
}

double read_rate(const std::uint8_t *bytes) {
  const int raw = bytes[0] | (bytes[1] << 8);
  return (raw >= 32768 ? raw - 65536 : raw) / kScale;
}

} // namespace

can_frame encode_command(Wheels velocity, std::uint8_t sequence) {
  can_frame frame{};
  frame.can_id = kCommandId;
  frame.len = 8;
  write_rate(frame.data, velocity.left);
  write_rate(frame.data + 2, velocity.right);
  frame.data[4] = sequence;
  frame.data[6] = kProtocolVersion;
  return frame;
}

std::optional<Feedback> decode_feedback(const can_frame &frame) {
  if (frame.can_id != kFeedbackId || frame.len != 8 ||
      frame.data[6] != kProtocolVersion || frame.data[7] != 0) {
    return std::nullopt;
  }
  const Wheels velocity{read_rate(frame.data), read_rate(frame.data + 2)};
  if (std::abs(velocity.left) > kMaxWheelRate ||
      std::abs(velocity.right) > kMaxWheelRate) {
    return std::nullopt;
  }
  return Feedback{velocity, frame.data[4], frame.data[5]};
}

Wheels inverse_kinematics(double forward, double yaw_rate, double track,
                          double radius) {
  const double left = (forward - yaw_rate * track / 2.0) / radius;
  const double right = (forward + yaw_rate * track / 2.0) / radius;
  const double scale = std::max(
      {1.0, std::abs(left) / kMaxWheelRate, std::abs(right) / kMaxWheelRate});
  return {left / scale, right / scale};
}

void Watchdog::command(Wheels velocity, Time received) {
  if (!std::isfinite(velocity.left) || !std::isfinite(velocity.right)) {
    stop();
    return;
  }
  velocity_ = velocity;
  received_ = received;
}

bool Watchdog::active(Time now) const {
  return received_ && now - *received_ < timeout_;
}

Wheels Watchdog::output(Time now) const {
  return active(now) ? velocity_ : Wheels{};
}

} // namespace rover
