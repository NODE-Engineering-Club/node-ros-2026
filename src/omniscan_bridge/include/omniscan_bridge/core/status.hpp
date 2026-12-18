// Sonar health accounting.
//
// Everything the sonar health panel shows, computed here so it can be tested
// without a sonar, a socket or ROS.
//
// The field that matters most is the least obvious one. `clock_offset_ms` is
// the difference between the sonar's `utc_msec` and the Jetson's clock. The
// whole post-mission fusion strategy rests on it staying small. If it drifts
// and nobody notices, the survey is not degraded, it is **worthless**, and
// nobody finds out until the data is opened back home. So it is measured
// continuously and surfaced as an alarm, not buried in a debug topic.

#pragma once

#include <cstdint>
#include <deque>
#include <limits>
#include <optional>

namespace omniscan_bridge
{

/// Beyond this the operator is warned; beyond the alarm threshold the data
/// should be considered compromised. Mirrors mission_defaults.yaml and
/// `omniscan_bridge/core/status.py`.
constexpr std::int64_t CLOCK_OFFSET_WARN_MS = 250;
constexpr std::int64_t CLOCK_OFFSET_ALARM_MS = 1000;

/// A snapshot of everything the panel and the diagnostics need.
struct SonarHealth
{
  bool connected = false;
  double actual_ping_rate_hz = 0.0;
  double commanded_ping_rate_hz = 0.0;
  std::uint32_t points_per_ping = 0;
  std::uint32_t valid_points_per_ping = 0;
  double speed_of_sound = 0.0;
  double range_setting_m = 0.0;
  /// -1 is auto gain.
  int gain_setting = 0;
  double packet_loss_ratio = 0.0;
  std::int64_t clock_offset_ms = 0;
  double pitch_deg = 0.0;
  double roll_deg = 0.0;
  std::uint64_t packets_parsed = 0;
  std::uint64_t checksum_errors = 0;
  std::uint64_t bytes_discarded = 0;
  double seconds_since_data = std::numeric_limits<double>::infinity();
  /// True when the ping rate comes from the device's own END_PING_INFO rather
  /// than from timing arrivals here. The device's figure is the better one:
  /// ours also measures the network.
  bool rate_from_device = false;

  bool clock_ok() const;
  /// True when data recorded now cannot be trusted to georeference.
  bool clock_compromised() const;
  /// Actual within 20% of commanded. Divergence is a real symptom: the sonar
  /// reduces its rate on its own when the range setting demands it.
  bool ping_rate_ok() const;
};

/// Rolling measurement of sonar behaviour.
///
/// Rates are measured over a window rather than derived from the commanded
/// setting: the point of the panel is to show what the sonar is *doing*.
/// Every `now_*` argument is injectable for tests and defaults to the clock.
class SonarHealthTracker
{
public:
  explicit SonarHealthTracker(double window_s = 5.0);

  void on_point_set(
    std::uint64_t utc_msec, std::uint32_t num_points, std::uint32_t num_valid,
    double speed_of_sound,
    std::optional<double> now_monotonic = std::nullopt,
    std::optional<std::int64_t> now_utc_ms = std::nullopt);
  void on_attitude(double pitch_deg, double roll_deg);
  void on_parameters_commanded(double range_m, int gain, double ping_rate_hz);
  /// The device's own account of the ping it just finished. Preferred over
  /// timing arrivals here, because a rate measured at this end also measures
  /// the network.
  void on_end_ping(
    double realized_ping_rate_hz,
    std::optional<int> gain_index = std::nullopt,
    std::optional<double> range_end_m = std::nullopt);

  /// The device's realized rate where we have it, otherwise measured.
  double ping_rate_hz(std::optional<double> now_monotonic = std::nullopt);
  double measured_ping_rate_hz(std::optional<double> now_monotonic = std::nullopt);
  /// Median, so one late packet cannot raise a clock alarm on its own.
  std::int64_t clock_offset_ms() const;

  SonarHealth health(
    bool connected, double packet_loss_ratio, std::uint64_t packets_parsed,
    std::uint64_t checksum_errors, std::uint64_t bytes_discarded,
    double seconds_since_data, std::optional<double> now_monotonic = std::nullopt);

  double roll_deg() const {return roll_deg_;}
  double pitch_deg() const {return pitch_deg_;}

private:
  void trim(double now);
  bool recently_active(std::optional<double> now_monotonic);

  double window_s_;
  std::deque<double> ping_times_;
  std::deque<std::int64_t> clock_offsets_;  // the last 20

  std::uint32_t points_per_ping_ = 0;
  std::uint32_t valid_points_per_ping_ = 0;
  double speed_of_sound_ = 0.0;
  double pitch_deg_ = 0.0;
  double roll_deg_ = 0.0;
  double commanded_ping_rate_hz_ = 0.0;
  double range_setting_m_ = 0.0;
  int gain_setting_ = 0;
  /// From END_PING_INFO; empty until the device has told us.
  std::optional<double> realized_ping_rate_hz_;
};

/// Seconds on the steady clock, the time base every `now_monotonic` uses.
double monotonic_now_s();
/// Wall-clock UTC milliseconds since the epoch.
std::int64_t utc_now_ms();

}  // namespace omniscan_bridge
