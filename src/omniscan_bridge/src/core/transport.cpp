#include "omniscan_bridge/core/transport.hpp"

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <limits>
#include <utility>

#include "omniscan_bridge/core/status.hpp"

namespace omniscan_bridge
{

namespace
{

void set_timeout(int fd, int option, double seconds)
{
  timeval tv{};
  tv.tv_sec = static_cast<time_t>(seconds);
  tv.tv_usec = static_cast<suseconds_t>((seconds - static_cast<double>(tv.tv_sec)) * 1e6);
  ::setsockopt(fd, SOL_SOCKET, option, &tv, sizeof tv);
}

bool transient(int err)
{
  return err == EAGAIN || err == EWOULDBLOCK || err == EINTR;
}

constexpr std::size_t kMaxDatagram = 65535;

}  // namespace

// -- SonarTransport ------------------------------------------------------------

SonarTransport::SonarTransport(
  std::string host, std::uint16_t port, std::size_t queue_size,
  double reconnect_interval_s, double rx_timeout_s)
: host_(std::move(host)),
  port_(port),
  queue_size_(queue_size),
  reconnect_interval_s_(reconnect_interval_s),
  rx_timeout_s_(rx_timeout_s)
{
}

SonarTransport::~SonarTransport()
{
  // Subclasses have already stopped the thread; this only covers a subclass
  // that forgot, and by then it is too late to be safe — hence the rule in
  // the header.
  stop();
}

void SonarTransport::start()
{
  if (thread_.joinable()) {
    return;
  }
  stop_ = false;
  thread_ = std::thread([this] {run();});
}

void SonarTransport::stop()
{
  stop_ = true;
  {
    std::lock_guard<std::mutex> lock(wake_mutex_);
  }
  wake_.notify_all();
  if (thread_.joinable()) {
    // The reader wakes within its 0.5 s receive timeout, or the 2 s TCP
    // connect timeout, and sees the flag. The socket is closed by the thread
    // that owns it, never from here: closing a descriptor another thread is
    // blocked on lets the number be reused under it.
    thread_.join();
  }
}

bool SonarTransport::connected() const
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (fd_ < 0) {
      return false;
    }
  }
  const double last = last_rx_s_.load();
  if (last == 0.0) {
    return false;
  }
  return monotonic_now_s() - last < rx_timeout_s_;
}

double SonarTransport::seconds_since_data() const
{
  const double last = last_rx_s_.load();
  if (last == 0.0) {
    return std::numeric_limits<double>::infinity();
  }
  return monotonic_now_s() - last;
}

std::vector<pp::Bytes> SonarTransport::read(std::size_t max_chunks)
{
  std::vector<pp::Bytes> out;
  std::lock_guard<std::mutex> lock(mutex_);
  while (!queue_.empty() && out.size() < max_chunks) {
    out.push_back(std::move(queue_.front()));
    queue_.pop_front();
  }
  return out;
}

bool SonarTransport::send(const pp::Bytes & data)
{
  // Held across the send so the reader thread cannot close the descriptor
  // underneath it.
  std::lock_guard<std::mutex> lock(mutex_);
  if (fd_ < 0) {
    return false;
  }
  return send_on(fd_, data);
}

TransportStats SonarTransport::stats() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return stats_;
}

bool SonarTransport::resolve(void * sockaddr_in_out) const
{
  addrinfo hints{};
  hints.ai_family = AF_INET;
  addrinfo * result = nullptr;
  if (::getaddrinfo(host_.c_str(), nullptr, &hints, &result) != 0 || result == nullptr) {
    return false;
  }
  auto * addr = static_cast<sockaddr_in *>(sockaddr_in_out);
  std::memcpy(addr, result->ai_addr, sizeof(sockaddr_in));
  addr->sin_port = htons(port_);
  ::freeaddrinfo(result);
  return true;
}

void SonarTransport::publish(pp::Bytes && data)
{
  last_rx_s_ = monotonic_now_s();
  std::lock_guard<std::mutex> lock(mutex_);
  stats_.bytes_received += data.size();
  ++stats_.datagrams_received;
  queue_.push_back(std::move(data));
  if (queue_.size() > queue_size_) {
    // Drop the oldest, keep the newest, and count it.
    queue_.pop_front();
    ++stats_.chunks_dropped;
  }
}

void SonarTransport::sleep_unless_stopped(double seconds)
{
  std::unique_lock<std::mutex> lock(wake_mutex_);
  wake_.wait_for(
    lock, std::chrono::duration<double>(seconds), [this] {return stop_.load();});
}

void SonarTransport::close_socket(int fd)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (fd_ == fd) {
    fd_ = -1;
  }
  ::close(fd);
}

void SonarTransport::run()
{
  while (!stop_) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ++stats_.connect_attempts;
    }
    const int fd = open_socket();
    if (fd < 0) {
      sleep_unless_stopped(reconnect_interval_s_);
      continue;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      // Counted against having connected before, not against a socket still
      // being open: the previous one is always closed by the time we get
      // here, which is why the Python version's count never moved.
      if (ever_connected_) {
        ++stats_.reconnects;
      }
      ever_connected_ = true;
      fd_ = fd;
    }

    pp::Bytes chunk;
    while (!stop_) {
      const Rx r = receive(fd, chunk);
      if (r == Rx::Data) {
        publish(std::move(chunk));
        chunk = pp::Bytes{};
      } else if (r == Rx::Closed) {
        break;
      }
    }
    close_socket(fd);
    sleep_unless_stopped(reconnect_interval_s_);
  }
}

// -- UDP -------------------------------------------------------------------------

UdpTransport::~UdpTransport() {stop();}

void UdpTransport::announce(int fd)
{
  // UDP has no handshake; the device learns our address from the first packet
  // we send, so an empty datagram is how we announce ourselves.
  sockaddr_in addr{};
  if (resolve(&addr)) {
    ::sendto(fd, "", 0, 0, reinterpret_cast<const sockaddr *>(&addr), sizeof addr);
  }
  last_keepalive_s_ = monotonic_now_s();
}

int UdpTransport::open_socket()
{
  sockaddr_in addr{};
  if (!resolve(&addr)) {
    return -1;
  }
  const int fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
  if (fd < 0) {
    return -1;
  }
  set_timeout(fd, SO_RCVTIMEO, 0.5);
  if (::sendto(fd, "", 0, 0, reinterpret_cast<const sockaddr *>(&addr), sizeof addr) < 0) {
    ::close(fd);
    return -1;
  }
  last_keepalive_s_ = monotonic_now_s();
  return fd;
}

SonarTransport::Rx UdpTransport::receive(int fd, pp::Bytes & out)
{
  if (monotonic_now_s() - last_keepalive_s_ > keepalive_interval_s) {
    announce(fd);
  }
  out.resize(kMaxDatagram);
  const ssize_t n = ::recvfrom(fd, out.data(), out.size(), 0, nullptr, nullptr);
  if (n > 0) {
    out.resize(static_cast<std::size_t>(n));
    return Rx::Data;
  }
  out.clear();
  if (n == 0 || transient(errno)) {
    return Rx::Nothing;  // UDP has no connection to lose; quiet is normal
  }
  // ECONNREFUSED is ICMP port unreachable: the device is not there yet.
  return Rx::Closed;
}

bool UdpTransport::send_on(int fd, const pp::Bytes & data)
{
  sockaddr_in addr{};
  if (!resolve(&addr)) {
    return false;
  }
  const ssize_t n = ::sendto(
    fd, data.data(), data.size(), 0, reinterpret_cast<const sockaddr *>(&addr), sizeof addr);
  return n == static_cast<ssize_t>(data.size());
}

// -- TCP -------------------------------------------------------------------------

TcpTransport::~TcpTransport() {stop();}

int TcpTransport::open_socket()
{
  sockaddr_in addr{};
  if (!resolve(&addr)) {
    return -1;
  }
  const int fd = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
  if (fd < 0) {
    return -1;
  }
  // On Linux, connect() honours the send timeout: this is the 2 s connect
  // timeout, and it also bounds a send to a peer that has stopped reading.
  set_timeout(fd, SO_SNDTIMEO, 2.0);
  if (::connect(fd, reinterpret_cast<const sockaddr *>(&addr), sizeof addr) < 0) {
    ::close(fd);
    return -1;
  }
  set_timeout(fd, SO_RCVTIMEO, 0.5);
  return fd;
}

SonarTransport::Rx TcpTransport::receive(int fd, pp::Bytes & out)
{
  out.resize(kMaxDatagram);
  const ssize_t n = ::recv(fd, out.data(), out.size(), 0);
  if (n > 0) {
    out.resize(static_cast<std::size_t>(n));
    return Rx::Data;
  }
  out.clear();
  if (n < 0 && transient(errno)) {
    return Rx::Nothing;
  }
  return Rx::Closed;  // zero here genuinely means "peer closed"
}

bool TcpTransport::send_on(int fd, const pp::Bytes & data)
{
  std::size_t sent = 0;
  while (sent < data.size()) {
    const ssize_t n = ::send(fd, data.data() + sent, data.size() - sent, MSG_NOSIGNAL);
    if (n < 0) {
      if (errno == EINTR) {
        continue;
      }
      return false;
    }
    sent += static_cast<std::size_t>(n);
  }
  return true;
}

// -- factory -----------------------------------------------------------------------

std::unique_ptr<SonarTransport> make_transport(
  const std::string & kind, const std::string & host, std::uint16_t port)
{
  std::string lower = kind;
  std::transform(
    lower.begin(), lower.end(), lower.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  if (lower == "tcp") {
    return std::make_unique<TcpTransport>(host, port);
  }
  return std::make_unique<UdpTransport>(host, port);
}

}  // namespace omniscan_bridge
