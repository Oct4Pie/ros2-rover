#pragma once

#include <linux/can.h>

#include <chrono>
#include <cstdint>
#include <optional>

namespace rover {

inline constexpr canid_t kCommandId = 0x200;
inline constexpr canid_t kFeedbackId = 0x201;

struct Wheels {
  double left = 0.0;
  double right = 0.0;
};

struct Feedback {
  Wheels velocity;
  std::uint8_t sequence;
  std::uint8_t faults;
};

can_frame encode_command(Wheels velocity, std::uint8_t sequence);
std::optional<Feedback> decode_feedback(const can_frame &frame);
Wheels inverse_kinematics(double forward, double yaw_rate, double track,
                          double radius);

class Watchdog {
public:
  using Clock = std::chrono::steady_clock;
  using Time = Clock::time_point;

  explicit Watchdog(Clock::duration timeout) : timeout_(timeout) {}
  void command(Wheels velocity, Time received);
  void stop() { received_.reset(); }
  bool active(Time now) const;
  Wheels output(Time now) const;

private:
  Clock::duration timeout_;
  Wheels velocity_;
  std::optional<Time> received_;
};

} // namespace rover
