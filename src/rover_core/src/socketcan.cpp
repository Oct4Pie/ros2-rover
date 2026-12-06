#include "rover_core/socketcan.hpp"

#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <system_error>

#include "rover_core/can_protocol.hpp"

namespace rover {
namespace {

[[noreturn]] void io_error(const char *operation) {
  throw std::system_error(errno, std::generic_category(), operation);
}

} // namespace

SocketCan::SocketCan(const std::string &interface) {
  const auto index = if_nametoindex(interface.c_str());
  if (index == 0) {
    io_error("CAN interface lookup");
  }
  const int fd =
      socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
  if (fd < 0) {
    io_error("open CAN socket");
  }
  try {
    const can_filter filter{kFeedbackId,
                            CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG};
    if (setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter)) <
        0) {
      io_error("set CAN filter");
    }
    const int enabled = 1;
    if (setsockopt(fd, SOL_SOCKET, SO_TIMESTAMPNS, &enabled, sizeof(enabled)) <
        0) {
      io_error("enable CAN receive timestamps");
    }
    sockaddr_can address{};
    address.can_family = AF_CAN;
    address.can_ifindex = static_cast<int>(index);
    if (bind(fd, reinterpret_cast<const sockaddr *>(&address),
             sizeof(address)) < 0) {
      io_error("bind CAN socket");
    }
  } catch (...) {
    close(fd);
    throw;
  }
  fd_ = fd;
}

SocketCan::~SocketCan() { close(fd_); }

void SocketCan::send(const can_frame &frame) const {
  const auto size = write(fd_, &frame, sizeof(frame));
  if (size < 0) {
    io_error("write CAN frame");
  }
  if (size != sizeof(frame)) {
    throw std::runtime_error("short CAN write");
  }
}

std::optional<ReceivedCanFrame> SocketCan::receive() const {
  can_frame frame{};
  iovec payload{&frame, sizeof(frame)};
  alignas(cmsghdr) char control[CMSG_SPACE(sizeof(timespec))]{};
  msghdr message{};
  message.msg_iov = &payload;
  message.msg_iovlen = 1;
  message.msg_control = control;
  message.msg_controllen = sizeof(control);
  const auto size = recvmsg(fd_, &message, 0);
  if (size < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
    return std::nullopt;
  }
  if (size < 0) {
    io_error("read CAN frame");
  }
  if (size != sizeof(frame)) {
    throw std::runtime_error("short CAN read");
  }
  for (auto *header = CMSG_FIRSTHDR(&message); header;
       header = CMSG_NXTHDR(&message, header)) {
    if (header->cmsg_level == SOL_SOCKET &&
        header->cmsg_type == SCM_TIMESTAMPNS &&
        header->cmsg_len == CMSG_LEN(sizeof(timespec))) {
      timespec stamp{};
      std::memcpy(&stamp, CMSG_DATA(header), sizeof(stamp));
      return ReceivedCanFrame{frame,
                              std::chrono::system_clock::time_point(
                                  std::chrono::seconds(stamp.tv_sec) +
                                  std::chrono::nanoseconds(stamp.tv_nsec))};
    }
  }
  throw std::runtime_error("CAN frame missing kernel timestamp");
}

} // namespace rover
