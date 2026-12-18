// The transport, against real sockets on the loopback interface. No Python
// counterpart: the Python transport was never tested, which is how its
// reconnect counter came to never move.
//
// Linux only, like the transport itself.

#include <gtest/gtest.h>

#ifdef __linux__

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <functional>
#include <thread>

#include "omniscan_bridge/core/ping_protocol.hpp"
#include "omniscan_bridge/core/transport.hpp"

namespace pp = omniscan_bridge::pp;
using omniscan_bridge::TcpTransport;
using omniscan_bridge::UdpTransport;

namespace
{

/// Poll until `done` or the deadline; a socket test must not hang the suite.
bool eventually(const std::function<bool()> & done, double timeout_s = 5.0)
{
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::duration<double>(timeout_s);
  while (std::chrono::steady_clock::now() < deadline) {
    if (done()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return done();
}

/// A loopback socket bound to an ephemeral port.
struct Server
{
  explicit Server(int type)
  {
    fd = ::socket(AF_INET, type, 0);
    const int one = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    ::bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof addr);
    socklen_t len = sizeof addr;
    ::getsockname(fd, reinterpret_cast<sockaddr *>(&addr), &len);
    port = ntohs(addr.sin_port);
    timeval tv{2, 0};
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    if (type == SOCK_STREAM) {
      ::listen(fd, 4);
    }
  }
  ~Server() {::close(fd);}

  int fd = -1;
  std::uint16_t port = 0;
};

pp::Bytes a_frame()
{
  pp::AttitudeReport att;
  att.utc_msec = 1700000000000ULL;
  return pp::encode_attitude_report(att);
}

}  // namespace

TEST(Transport, UdpAnnouncesItselfReceivesAndSends)
{
  Server server(SOCK_DGRAM);
  UdpTransport transport("127.0.0.1", server.port, 256, 0.1);
  transport.start();

  // The empty datagram is how the device learns where to send.
  sockaddr_in client{};
  socklen_t len = sizeof client;
  char buf[2048];
  ASSERT_GE(
    ::recvfrom(server.fd, buf, sizeof buf, 0, reinterpret_cast<sockaddr *>(&client), &len), 0);

  const auto frame = a_frame();
  ::sendto(server.fd, frame.data(), frame.size(), 0, reinterpret_cast<sockaddr *>(&client), len);

  std::vector<pp::Bytes> chunks;
  ASSERT_TRUE(eventually([&] {
      for (auto & c : transport.read()) {
        chunks.push_back(std::move(c));
      }
      return !chunks.empty();
    }));
  EXPECT_EQ(chunks.front(), frame);
  EXPECT_TRUE(transport.connected());
  EXPECT_LT(transport.seconds_since_data(), 1.0);

  // And a command frame goes back the other way.
  ASSERT_TRUE(transport.send(frame));
  ssize_t n = 0;
  do {
    n = ::recv(server.fd, buf, sizeof buf, 0);  // skip keepalives
  } while (n == 0);
  ASSERT_EQ(n, static_cast<ssize_t>(frame.size()));
  transport.stop();
}

TEST(Transport, TheQueueDropsTheOldestAndCountsIt)
{
  // A stale point cloud is worse than a missing one, and unbounded growth on
  // a Jetson mid-mission is worse than both.
  Server server(SOCK_DGRAM);
  UdpTransport transport("127.0.0.1", server.port, 2, 0.1);
  transport.start();

  sockaddr_in client{};
  socklen_t len = sizeof client;
  char buf[64];
  ASSERT_GE(
    ::recvfrom(server.fd, buf, sizeof buf, 0, reinterpret_cast<sockaddr *>(&client), &len), 0);
  for (std::uint8_t i = 1; i <= 5; ++i) {
    ::sendto(server.fd, &i, 1, 0, reinterpret_cast<sockaddr *>(&client), len);
  }
  ASSERT_TRUE(eventually([&] {return transport.stats().datagrams_received == 5;}));

  const auto chunks = transport.read();
  ASSERT_EQ(chunks.size(), 2U);
  EXPECT_EQ(chunks[0], pp::Bytes{4});
  EXPECT_EQ(chunks[1], pp::Bytes{5});
  EXPECT_EQ(transport.stats().chunks_dropped, 3U);
  transport.stop();
}

TEST(Transport, ATcpReconnectIsCounted)
{
  // The node re-sends the ping parameters when this moves, because a sonar
  // that rebooted mid-mission came back with its defaults.
  Server server(SOCK_STREAM);
  TcpTransport transport("127.0.0.1", server.port, 256, 0.1);
  transport.start();

  const int first = ::accept(server.fd, nullptr, nullptr);
  ASSERT_GE(first, 0);
  const auto frame = a_frame();
  ::send(first, frame.data(), frame.size(), 0);
  ASSERT_TRUE(eventually([&] {return transport.connected();}));
  EXPECT_EQ(transport.stats().reconnects, 0U);

  ::close(first);  // the peer goes away
  const int second = ::accept(server.fd, nullptr, nullptr);
  ASSERT_GE(second, 0) << "the transport must reconnect without being asked";
  EXPECT_TRUE(eventually([&] {return transport.stats().reconnects == 1;}));
  ::close(second);
  transport.stop();
}

TEST(Transport, NothingSentWhileThereIsNoSocket)
{
  TcpTransport transport("127.0.0.1", 1, 256, 0.1);  // nothing listens on port 1
  EXPECT_FALSE(transport.send(a_frame()));
  EXPECT_FALSE(transport.connected());
}

#endif  // __linux__
