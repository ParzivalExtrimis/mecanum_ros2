// Copyright 2026 Aryan Hegde
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "mecanum_hardware/serial_port.hpp"

#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <string>

namespace mecanum_hardware
{

namespace
{

constexpr char kTcpPrefix[] = "tcp://";
constexpr int kTcpConnectTimeoutMs = 3000;

speed_t to_speed(int baud)
{
  switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 500000: return B500000;
    case 921600: return B921600;
    case 1000000: return B1000000;
    case 1500000: return B1500000;
    case 2000000: return B2000000;
    case 3000000: return B3000000;
    case 4000000: return B4000000;
    default: return 0;
  }
}

}  // namespace

SerialPort::~SerialPort()
{
  close();
}

bool SerialPort::open(const std::string & device, int baud)
{
  close();
  if (device.rfind(kTcpPrefix, 0) == 0) {
    const std::string address = device.substr(sizeof(kTcpPrefix) - 1);
    const auto colon = address.rfind(':');
    if (colon == std::string::npos || colon == 0 || colon + 1 == address.size()) {
      error_ = device + ": expected tcp://host:port";
      return false;
    }
    return open_tcp(address.substr(0, colon), address.substr(colon + 1));
  }
  const speed_t speed = to_speed(baud);
  if (speed == 0) {
    error_ = "unsupported baud rate " + std::to_string(baud);
    return false;
  }
  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
  if (fd_ < 0) {
    error_ = device + ": " + std::strerror(errno);
    return false;
  }
  termios tty{};
  if (tcgetattr(fd_, &tty) != 0) {
    error_ = device + ": tcgetattr: " + std::strerror(errno);
    close();
    return false;
  }
  cfmakeraw(&tty);
  tty.c_cflag |= CLOCAL | CREAD;
  tty.c_cflag &= ~(CSTOPB | CRTSCTS | PARENB);
  // Keep DTR/RTS as they are after opening: toggling them resets the DevKitC.
  tty.c_cflag &= ~HUPCL;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;
  cfsetispeed(&tty, speed);
  cfsetospeed(&tty, speed);
  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    error_ = device + ": tcsetattr: " + std::strerror(errno);
    close();
    return false;
  }
  tcflush(fd_, TCIOFLUSH);
  return true;
}

bool SerialPort::open_tcp(const std::string & host, const std::string & port)
{
  const std::string where = "tcp://" + host + ":" + port;
  addrinfo hints{};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  addrinfo * found = nullptr;
  const int rc = ::getaddrinfo(host.c_str(), port.c_str(), &hints, &found);
  if (rc != 0) {
    error_ = where + ": " + ::gai_strerror(rc);
    return false;
  }
  error_ = where + ": no address";
  for (addrinfo * a = found; a != nullptr; a = a->ai_next) {
    const int fd = ::socket(a->ai_family, a->ai_socktype | SOCK_CLOEXEC | SOCK_NONBLOCK,
        a->ai_protocol);
    if (fd < 0) {
      error_ = where + ": socket: " + std::strerror(errno);
      continue;
    }
    // Connect without blocking past the timeout, then switch back to blocking I/O.
    int result = ::connect(fd, a->ai_addr, a->ai_addrlen);
    if (result != 0 && errno == EINPROGRESS) {
      pollfd pfd{fd, POLLOUT, 0};
      result = ::poll(&pfd, 1, kTcpConnectTimeoutMs);
      if (result == 1) {
        int so_error = 0;
        socklen_t size = sizeof(so_error);
        ::getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_error, &size);
        errno = so_error;
        result = so_error == 0 ? 0 : -1;
      } else {
        errno = result == 0 ? ETIMEDOUT : errno;
        result = -1;
      }
    }
    if (result != 0) {
      error_ = where + ": connect: " + std::strerror(errno);
      ::close(fd);
      continue;
    }
    ::fcntl(fd, F_SETFL, ::fcntl(fd, F_GETFL) & ~O_NONBLOCK);
    const int on = 1;
    ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &on, sizeof(on));
    ::setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &on, sizeof(on));
    const int idle_s = 2;
    const int interval_s = 1;
    const int count = 3;
    ::setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle_s, sizeof(idle_s));
    ::setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &interval_s, sizeof(interval_s));
    ::setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &count, sizeof(count));
    fd_ = fd;
    socket_ = true;
    error_.clear();
    break;
  }
  ::freeaddrinfo(found);
  return fd_ >= 0;
}

void SerialPort::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  socket_ = false;
}

bool SerialPort::write(const std::uint8_t * data, std::size_t len)
{
  std::size_t done = 0;
  while (done < len) {
    // MSG_NOSIGNAL: a closed connection is an error here, not a SIGPIPE.
    const ssize_t n = socket_ ? ::send(fd_, data + done, len - done, MSG_NOSIGNAL) :
      ::write(fd_, data + done, len - done);
    if (n < 0) {
      if (errno == EINTR || errno == EAGAIN) {
        continue;
      }
      error_ = std::string("write: ") + std::strerror(errno);
      return false;
    }
    done += static_cast<std::size_t>(n);
  }
  return true;
}

int SerialPort::read(std::uint8_t * buffer, std::size_t len, int timeout_ms)
{
  if (fd_ < 0) {
    return -1;
  }
  pollfd pfd{fd_, POLLIN, 0};
  const int ready = ::poll(&pfd, 1, timeout_ms);
  if (ready < 0) {
    if (errno == EINTR) {
      return 0;
    }
    error_ = std::string("poll: ") + std::strerror(errno);
    return -1;
  }
  if (ready == 0) {
    return 0;
  }
  if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
    error_ = socket_ ? "the connection to the ESP32 dropped" :
      "the port closed (device unplugged?)";
    return -1;
  }
  const ssize_t n = ::read(fd_, buffer, len);
  if (n < 0) {
    if (errno == EINTR || errno == EAGAIN) {
      return 0;
    }
    error_ = std::string("read: ") + std::strerror(errno);
    return -1;
  }
  if (n == 0 && socket_) {
    error_ = "the ESP32 closed the connection";
    return -1;
  }
  return static_cast<int>(n);
}

}  // namespace mecanum_hardware
