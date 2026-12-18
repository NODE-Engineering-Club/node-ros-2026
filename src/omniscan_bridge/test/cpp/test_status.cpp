// Sonar health accounting, especially the clock offset. Ported from
// test_status.py.

#include <gtest/gtest.h>

#include <cstdlib>

#include "omniscan_bridge/core/status.hpp"

using omniscan_bridge::CLOCK_OFFSET_ALARM_MS;
using omniscan_bridge::CLOCK_OFFSET_WARN_MS;
using omniscan_bridge::SonarHealthTracker;

namespace
{

double feed_pings(
  SonarHealthTracker & t, int count, double period_s = 0.2, std::int64_t offset_ms = 0,
  double start = 100.0, std::int64_t utc0 = 1700000000000LL)
{
  for (int i = 0; i < count; ++i) {
    const double now = start + i * period_s;
    const std::int64_t wall = utc0 + static_cast<std::int64_t>(i * period_s * 1000);
    t.on_point_set(static_cast<std::uint64_t>(wall + offset_ms), 256, 200, 1500.0, now, wall);
  }
  return start + (count - 1) * period_s;
}

}  // namespace

TEST(Status, PingRateIsMeasuredNotAssumed)
{
  SonarHealthTracker t;
  const double now = feed_pings(t, 20, 0.2);
  EXPECT_NEAR(t.ping_rate_hz(now), 5.0, 0.25);
}

TEST(Status, PingRateFallsToZeroWhenPingsStop)
{
  // An open socket that has gone quiet is not a working sonar.
  SonarHealthTracker t(2.0);
  const double now = feed_pings(t, 10, 0.1);
  EXPECT_GT(t.ping_rate_hz(now), 5.0);
  EXPECT_EQ(t.ping_rate_hz(now + 30.0), 0.0);
}

TEST(Status, CommandedVersusActualDivergenceIsVisible)
{
  SonarHealthTracker t;
  t.on_parameters_commanded(30.0, 4, 20.0);
  const double now = feed_pings(t, 20, 0.2);  // actually 5 Hz
  const auto h = t.health(true, 0.0, 100, 0, 0, 0.1, now);
  EXPECT_EQ(h.commanded_ping_rate_hz, 20.0);
  EXPECT_NEAR(h.actual_ping_rate_hz, 5.0, 0.25);
  EXPECT_FALSE(h.ping_rate_ok());
}

TEST(Status, ASynchronisedClockReportsNoOffset)
{
  SonarHealthTracker t;
  const double now = feed_pings(t, 10);
  EXPECT_EQ(t.clock_offset_ms(), 0);
  EXPECT_TRUE(t.health(true, 0, 0, 0, 0, 0.1, now).clock_ok());
}

TEST(Status, ClockDriftIsDetectedAndEscalates)
{
  // A bad clock does not degrade the survey, it destroys it.
  SonarHealthTracker warn;
  feed_pings(warn, 10, 0.2, CLOCK_OFFSET_WARN_MS + 50);
  const auto h = warn.health(true, 0, 0, 0, 0, 0.1, 200.0);
  EXPECT_FALSE(h.clock_ok());
  EXPECT_FALSE(h.clock_compromised());

  SonarHealthTracker bad;
  feed_pings(bad, 10, 0.2, CLOCK_OFFSET_ALARM_MS + 500);
  EXPECT_TRUE(bad.health(true, 0, 0, 0, 0, 0.1, 200.0).clock_compromised());
}

TEST(Status, OneLatePacketCannotRaiseAClockAlarmOnItsOwn)
{
  // The offset is a median precisely so a single outlier does not cry wolf.
  SonarHealthTracker t;
  feed_pings(t, 15, 0.2, 10);
  t.on_point_set(1700000099999ULL, 256, 200, 1500.0, 200.0, 1700000000000LL);
  EXPECT_LT(std::llabs(t.clock_offset_ms()), CLOCK_OFFSET_WARN_MS);
}

TEST(Status, AnUnsetSonarClockIsNotAveragedInAsAHugeDrift)
{
  SonarHealthTracker t;
  t.on_point_set(0, 256, 200, 1500.0, 100.0, 1700000000000LL);
  EXPECT_EQ(t.clock_offset_ms(), 0);
}

TEST(Status, AttitudeIsCarriedThrough)
{
  SonarHealthTracker t;
  t.on_attitude(-2.5, 7.25);
  const auto h = t.health(true, 0, 0, 0, 0, 0.1, 100.0);
  EXPECT_EQ(h.pitch_deg, -2.5);
  EXPECT_EQ(h.roll_deg, 7.25);
}

TEST(Status, TheDevicesOwnPingRateIsPreferredOverOurMeasurement)
{
  SonarHealthTracker t;
  const double now = feed_pings(t, 20, 0.2);  // measures 5 Hz
  EXPECT_NEAR(t.measured_ping_rate_hz(now), 5.0, 0.25);

  t.on_end_ping(4.2, 3, 27.5);
  const auto h = t.health(true, 0, 0, 0, 0, 0.1, now);
  EXPECT_NEAR(h.actual_ping_rate_hz, 4.2, 1e-9);
  EXPECT_TRUE(h.rate_from_device);
  // In auto-range mode the device's figure is the only way to know the range.
  EXPECT_NEAR(h.range_setting_m, 27.5, 1e-9);
  EXPECT_EQ(h.gain_setting, 3);
}

TEST(Status, AStaleDeviceFigureIsNotReportedAsCurrent)
{
  SonarHealthTracker t(2.0);
  const double now = feed_pings(t, 10, 0.1);
  t.on_end_ping(5.0);
  EXPECT_NEAR(t.ping_rate_hz(now), 5.0, 1e-9);
  EXPECT_EQ(t.ping_rate_hz(now + 60.0), 0.0);
}

TEST(Status, AutoGainIsCarriedAsMinusOne)
{
  // The health snapshot keeps -1; only the uint8 message field has to map it.
  SonarHealthTracker t;
  t.on_parameters_commanded(30.0, -1, 5.0);
  EXPECT_EQ(t.health(true, 0, 0, 0, 0, 0.1, 100.0).gain_setting, -1);
}
