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

// SerialPort's tcp:// link (the drive ESP32's WiFi build), against a local listener.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <vector>

#include "mecanum_hardware/serial_port.hpp"

namespace
{

// A listening socket on 127.0.0.1 with a kernel-chosen port.
class Listener
{
public:
  Listener()
  {
    fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0;
    ::bind(fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr));
    ::listen(fd_, 1);
    socklen_t size = sizeof(addr);
    ::getsockname(fd_, reinterpret_cast<sockaddr *>(&addr), &size);
    port_ = ntohs(addr.sin_port);
  }
  ~Listener() {::close(fd_);}
  int accept() {return ::accept(fd_, nullptr, nullptr);}
  std::string url() const {return "tcp://127.0.0.1:" + std::to_string(port_);}
  int port() const {return port_;}

private:
  int fd_{-1};
  int port_{0};
};

}  // namespace

TEST(SerialPortTcp, ConnectsAndRoundTrips)
{
  Listener listener;
  mecanum_hardware::SerialPort port;
  ASSERT_TRUE(port.open(listener.url(), 921600)) << port.error();
  EXPECT_TRUE(port.is_socket());
  const int peer = listener.accept();
  ASSERT_GE(peer, 0);

  const std::vector<std::uint8_t> out{0x01, 0x00, 0xFF, 0x7E};
  ASSERT_TRUE(port.write(out.data(), out.size()));
  std::vector<std::uint8_t> got(16);
  ASSERT_EQ(::read(peer, got.data(), got.size()), static_cast<ssize_t>(out.size()));
  got.resize(out.size());
  EXPECT_EQ(got, out);

  const std::vector<std::uint8_t> in{0x30, 0x00, 0x11};
  ASSERT_EQ(::write(peer, in.data(), in.size()), static_cast<ssize_t>(in.size()));
  std::vector<std::uint8_t> buffer(16);
  const int n = port.read(buffer.data(), buffer.size(), 500);
  ASSERT_EQ(n, static_cast<int>(in.size()));
  buffer.resize(n);
  EXPECT_EQ(buffer, in);

  // Nothing pending: a timeout, not an error.
  EXPECT_EQ(port.read(buffer.data(), buffer.size(), 20), 0);
  ::close(peer);
}

TEST(SerialPortTcp, PeerCloseIsLinkLoss)
{
  Listener listener;
  mecanum_hardware::SerialPort port;
  ASSERT_TRUE(port.open(listener.url(), 921600)) << port.error();
  const int peer = listener.accept();
  ASSERT_GE(peer, 0);
  ::close(peer);
  std::vector<std::uint8_t> buffer(16);
  EXPECT_EQ(port.read(buffer.data(), buffer.size(), 500), -1);
  // Writing to the closed connection fails instead of raising SIGPIPE.
  const std::vector<std::uint8_t> out(64, 0x55);
  bool failed = false;
  for (int i = 0; i < 50 && !failed; ++i) {
    failed = !port.write(out.data(), out.size());
  }
  EXPECT_TRUE(failed);
}

TEST(SerialPortTcp, RefusedAndMalformed)
{
  int free_port = 0;
  {
    Listener listener;
    free_port = listener.port();
  }  // closed: nothing listens there now
  mecanum_hardware::SerialPort port;
  EXPECT_FALSE(port.open("tcp://127.0.0.1:" + std::to_string(free_port), 921600));
  EXPECT_FALSE(port.error().empty());
  EXPECT_FALSE(port.open("tcp://127.0.0.1", 921600));
  EXPECT_FALSE(port.open("tcp://:3333", 921600));
  EXPECT_FALSE(port.is_open());
}
