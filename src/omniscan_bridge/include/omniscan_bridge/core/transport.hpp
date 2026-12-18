// Network transport for the Omniscan 3D.
//
// The sonar sits on Ethernet and talks Ping Protocol on port 62312. Two rules
// shape this:
//
// 1. **Never block the ROS executor on a socket read.** A reader thread fills
//    a bounded queue; the node drains it from a timer. If the sonar stops
//    talking, the node keeps running and says so rather than freezing.
// 2. **Reconnect without being asked.** Nobody is aboard the vessel. A cable
//    that glitches at 200 m offshore must recover on its own.
//
// The queue is bounded on purpose. If the consumer ever falls behind, the
// right failure is to drop the oldest data and count it — a stale point cloud
// is worse than a missing one, and unbounded growth on a Jetson mid-mission is
// worse than both.
//
// POSIX sockets: this runs on the Jetson, under Linux.

#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "omniscan_bridge/core/ping_protocol.hpp"

namespace omniscan_bridge
{

struct TransportStats
{
  std::uint64_t bytes_received = 0;
  std::uint64_t datagrams_received = 0;
  /// Chunks dropped because the consumer fell behind. Never silent.
  std::uint64_t chunks_dropped = 0;
  std::uint64_t connect_attempts = 0;
  /// Sockets opened after the first one. The node re-sends the ping
  /// parameters whenever this moves, because a device that rebooted came back
  /// with its defaults.
  std::uint64_t reconnects = 0;
};

class SonarTransport
{
public:
  SonarTransport(
    std::string host, std::uint16_t port,
    std::size_t queue_size = 256,
    double reconnect_interval_s = 2.0,
    double rx_timeout_s = 3.0);
  virtual ~SonarTransport();

  SonarTransport(const SonarTransport &) = delete;
  SonarTransport & operator=(const SonarTransport &) = delete;

  void start();
  /// Stops the reader thread and waits for it. Every subclass destructor calls
  /// this, so the thread never outlives the object whose methods it runs.
  void stop();

  /// Socket open *and* data arriving recently. An open socket that has gone
  /// quiet is not a working sonar, and saying otherwise would be exactly the
  /// kind of comfortable lie this system must not tell.
  bool connected() const;
  /// Infinity until the first byte arrives.
  double seconds_since_data() const;

  /// Drain what has arrived. Never blocks.
  std::vector<pp::Bytes> read(std::size_t max_chunks = 64);
  /// Send a command frame. Returns whether it went out.
  bool send(const pp::Bytes & data);

  TransportStats stats() const;
  const std::string & host() const {return host_;}
  std::uint16_t port() const {return port_;}
  /// "udp" or "tcp", for the log line.
  virtual const char * kind() const = 0;

protected:
  enum class Rx { Data, Nothing, Closed };

  /// Open a socket and return its descriptor, or -1.
  virtual int open_socket() = 0;
  /// Read into `out`. Data, Nothing for "nothing this cycle", or Closed for
  /// "the peer closed or the socket failed". Collapsing Nothing and Closed is
  /// what causes a spurious reconnect loop.
  virtual Rx receive(int fd, pp::Bytes & out) = 0;
  virtual bool send_on(int fd, const pp::Bytes & data) = 0;

  /// Resolve `host:port` for IPv4. False when the name does not resolve.
  bool resolve(void * sockaddr_in_out) const;

  std::string host_;
  std::uint16_t port_;

private:
  void run();
  void publish(pp::Bytes && data);
  /// Sleep, but wake at once if stop() is called.
  void sleep_unless_stopped(double seconds);
  void close_socket(int fd);

  std::size_t queue_size_;
  double reconnect_interval_s_;
  double rx_timeout_s_;

  mutable std::mutex mutex_;  // guards fd_, queue_ and stats_
  int fd_ = -1;
  bool ever_connected_ = false;
  std::deque<pp::Bytes> queue_;
  TransportStats stats_;
  /// Steady-clock seconds of the last byte received; 0 until the first.
  std::atomic<double> last_rx_s_{0.0};

  std::atomic<bool> stop_{false};
  std::mutex wake_mutex_;
  std::condition_variable wake_;
  std::thread thread_;
};

/// Ping Protocol over UDP — the Omniscan's normal mode. Each datagram carries
/// whole frames, but the parser is byte-stream oriented anyway, so a device
/// that splits a frame across datagrams still works.
class UdpTransport : public SonarTransport
{
public:
  using SonarTransport::SonarTransport;
  ~UdpTransport() override;
  const char * kind() const override {return "udp";}

  double keepalive_interval_s = 1.0;

protected:
  int open_socket() override;
  Rx receive(int fd, pp::Bytes & out) override;
  bool send_on(int fd, const pp::Bytes & data) override;

private:
  void announce(int fd);
  double last_keepalive_s_ = 0.0;
};

/// Ping Protocol over TCP, for devices or bridges configured that way.
class TcpTransport : public SonarTransport
{
public:
  using SonarTransport::SonarTransport;
  ~TcpTransport() override;
  const char * kind() const override {return "tcp";}

protected:
  int open_socket() override;
  Rx receive(int fd, pp::Bytes & out) override;
  bool send_on(int fd, const pp::Bytes & data) override;
};

/// Build the transport the `transport` parameter names; anything but "tcp"
/// (case-insensitive) is UDP, the device's normal mode.
std::unique_ptr<SonarTransport> make_transport(
  const std::string & kind, const std::string & host, std::uint16_t port);

}  // namespace omniscan_bridge
