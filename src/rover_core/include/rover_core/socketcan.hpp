#pragma once

#include <linux/can.h>

#include <optional>
#include <string>

namespace rover {

class SocketCan {
 public:
  explicit SocketCan(const std::string& interface);
  ~SocketCan();
  SocketCan(const SocketCan&) = delete;
  SocketCan& operator=(const SocketCan&) = delete;

  void send(const can_frame& frame) const;
  std::optional<can_frame> receive() const;

 private:
  int fd_;
};

}  // namespace rover
