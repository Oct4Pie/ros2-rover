#include "rover_core/socketcan.hpp"

#include "rover_core/can_protocol.hpp"

#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <stdexcept>
#include <system_error>

namespace rover {
namespace {

[[noreturn]] void io_error(const char* operation) {
  throw std::system_error(errno, std::generic_category(), operation);
}

int open_socket(const std::string& interface) {
  const auto index = if_nametoindex(interface.c_str());
  if (index == 0) {
    io_error("CAN interface lookup");
  }
  const int fd = socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
  if (fd < 0) {
    io_error("open CAN socket");
  }
  try {
    const can_filter filter{kFeedbackId, CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG};
    if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter)) < 0) {
      io_error("set CAN filter");
    }
    sockaddr_can address{};
    address.can_family = AF_CAN;
    address.can_ifindex = static_cast<int>(index);
    if (bind(fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) < 0) {
      io_error("bind CAN socket");
    }
  } catch (...) {
    close(fd);
    throw;
  }
  return fd;
}

}  // namespace

SocketCan::SocketCan(const std::string& interface) : fd_(open_socket(interface)) {}
SocketCan::~SocketCan() { close(fd_); }

void SocketCan::send(const can_frame& frame) const {
  const auto size = write(fd_, &frame, sizeof(frame));
  if (size < 0) {
    io_error("write CAN frame");
  }
  if (size != sizeof(frame)) {
    throw std::runtime_error("short CAN write");
  }
}

std::optional<can_frame> SocketCan::receive() const {
  can_frame frame{};
  const auto size = read(fd_, &frame, sizeof(frame));
  if (size < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
    return std::nullopt;
  }
  if (size < 0) {
    io_error("read CAN frame");
  }
  if (size != sizeof(frame)) {
    throw std::runtime_error("short CAN read");
  }
  return frame;
}

}  // namespace rover
