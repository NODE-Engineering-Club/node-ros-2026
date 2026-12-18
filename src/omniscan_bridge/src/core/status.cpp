#include "omniscan_bridge/core/status.hpp"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <vector>

namespace omniscan_bridge
{

namespace
{
constexpr std::size_t kClockOffsetWindow = 20;
}  // namespace

double monotonic_now_s()
{
  using std::chrono::duration;
  using std::chrono::steady_clock;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

std::int64_t utc_now_ms()
{
  using std::chrono::duration_cast;
  using std::chrono::milliseconds;
  using std::chrono::system_clock;
  return duration_cast<milliseconds>(system_clock::now().time_since_epoch()).count();
}

// -- SonarHealth ---------------------------------------------------------------

bool SonarHealth::clock_ok() const
{
  return std::llabs(clock_offset_ms) < CLOCK_OFFSET_WARN_MS;
}

bool SonarHealth::clock_compromised() const
{
  return std::llabs(clock_offset_ms) >= CLOCK_OFFSET_ALARM_MS;
}

bool SonarHealth::ping_rate_ok() const
{
  if (commanded_ping_rate_hz <= 0.0) {
    return true;
  }
  return actual_ping_rate_hz / commanded_ping_rate_hz > 0.8;
}

// -- SonarHealthTracker --------------------------------------------------------

SonarHealthTracker::SonarHealthTracker(double window_s)
: window_s_(window_s)
{
}

void SonarHealthTracker::on_point_set(
  std::uint64_t utc_msec, std::uint32_t num_points, std::uint32_t num_valid,
  double speed_of_sound, std::optional<double> now_monotonic,
  std::optional<std::int64_t> now_utc_ms)
{
  const double now = now_monotonic ? *now_monotonic : monotonic_now_s();
  ping_times_.push_back(now);
  trim(now);

  points_per_ping_ = num_points;
  valid_points_per_ping_ = num_valid;
  speed_of_sound_ = speed_of_sound;

  // A ping with a zero timestamp means the sonar's clock is unset, which is a
  // different fault from a drifting clock and must not be averaged into the
  // offset as if it were a 1.7-trillion-millisecond error.
  if (utc_msec > 0) {
    const std::int64_t wall = now_utc_ms ? *now_utc_ms : utc_now_ms();
    clock_offsets_.push_back(static_cast<std::int64_t>(utc_msec) - wall);
    while (clock_offsets_.size() > kClockOffsetWindow) {
      clock_offsets_.pop_front();
    }
  }
}

void SonarHealthTracker::on_attitude(double pitch_deg, double roll_deg)
{
  pitch_deg_ = pitch_deg;
  roll_deg_ = roll_deg;
}

void SonarHealthTracker::on_parameters_commanded(double range_m, int gain, double ping_rate_hz)
{
  range_setting_m_ = range_m;
  gain_setting_ = gain;
  commanded_ping_rate_hz_ = ping_rate_hz;
}

void SonarHealthTracker::on_end_ping(
  double realized_ping_rate_hz, std::optional<int> gain_index,
  std::optional<double> range_end_m)
{
  if (realized_ping_rate_hz > 0.0) {
    realized_ping_rate_hz_ = realized_ping_rate_hz;
  }
  if (gain_index) {
    gain_setting_ = *gain_index;
  }
  // The device also reports the range window it actually used, which in
  // auto-range mode is the only way to know what it is.
  if (range_end_m && *range_end_m > 0.0) {
    range_setting_m_ = *range_end_m;
  }
}

void SonarHealthTracker::trim(double now)
{
  while (!ping_times_.empty() && now - ping_times_.front() > window_s_) {
    ping_times_.pop_front();
  }
}

bool SonarHealthTracker::recently_active(std::optional<double> now_monotonic)
{
  // A device figure is only current while pings are still arriving.
  trim(now_monotonic ? *now_monotonic : monotonic_now_s());
  return ping_times_.size() >= 2;
}

double SonarHealthTracker::ping_rate_hz(std::optional<double> now_monotonic)
{
  // Falls back to measurement so the panel is not blank before the first
  // END_PING_INFO, and so a device that never sends one still reports.
  if (realized_ping_rate_hz_ && recently_active(now_monotonic)) {
    return *realized_ping_rate_hz_;
  }
  return measured_ping_rate_hz(now_monotonic);
}

double SonarHealthTracker::measured_ping_rate_hz(std::optional<double> now_monotonic)
{
  trim(now_monotonic ? *now_monotonic : monotonic_now_s());
  if (ping_times_.size() < 2) {
    return 0.0;
  }
  const double span = ping_times_.back() - ping_times_.front();
  return span > 0.0 ? static_cast<double>(ping_times_.size() - 1) / span : 0.0;
}

std::int64_t SonarHealthTracker::clock_offset_ms() const
{
  if (clock_offsets_.empty()) {
    return 0;
  }
  std::vector<std::int64_t> ordered(clock_offsets_.begin(), clock_offsets_.end());
  std::sort(ordered.begin(), ordered.end());
  return ordered[ordered.size() / 2];
}

SonarHealth SonarHealthTracker::health(
  bool connected, double packet_loss_ratio, std::uint64_t packets_parsed,
  std::uint64_t checksum_errors, std::uint64_t bytes_discarded,
  double seconds_since_data, std::optional<double> now_monotonic)
{
  SonarHealth h;
  h.connected = connected;
  h.actual_ping_rate_hz = ping_rate_hz(now_monotonic);
  h.commanded_ping_rate_hz = commanded_ping_rate_hz_;
  h.points_per_ping = points_per_ping_;
  h.valid_points_per_ping = valid_points_per_ping_;
  h.speed_of_sound = speed_of_sound_;
  h.range_setting_m = range_setting_m_;
  h.gain_setting = gain_setting_;
  h.packet_loss_ratio = packet_loss_ratio;
  h.clock_offset_ms = clock_offset_ms();
  h.pitch_deg = pitch_deg_;
  h.roll_deg = roll_deg_;
  h.packets_parsed = packets_parsed;
  h.checksum_errors = checksum_errors;
  h.bytes_discarded = bytes_discarded;
  h.seconds_since_data = seconds_since_data;
  h.rate_from_device = realized_ping_rate_hz_.has_value() && recently_active(now_monotonic);
  return h;
}

}  // namespace omniscan_bridge
