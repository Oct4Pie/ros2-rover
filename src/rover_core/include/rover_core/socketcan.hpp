#pragma once

#include <linux/can.h>

#include <chrono>
#include <optional>
#include <string>

namespace rover {

struct ReceivedCanFrame {
  can_frame frame;
  std::chrono::system_clock::time_point timestamp;
};

class SocketCan {
 public:
  explicit SocketCan(const std::string& interface);
  ~SocketCan();
  SocketCan(const SocketCan&) = delete;
  SocketCan& operator=(const SocketCan&) = delete;

  void send(const can_frame& frame) const;
  std::optional<ReceivedCanFrame> receive() const;

 private:
  int fd_;
};

}  // namespace rover
