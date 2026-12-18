// Synthetic sonar stream in, vessel-frame points out — the stage 1 acceptance
// criterion, run without a sonar, a socket or ROS. The C++ counterpart of
// test_end_to_end.py. That one draws its stream from asket_sim, which is
// Python; this one builds a flat seabed of its own, so the expected depths are
// exact rather than plausible.

#include <gtest/gtest.h>

#include <cmath>
#include <variant>
#include <vector>

#include "omniscan_bridge/core/geometry.hpp"
#include "omniscan_bridge/core/parser.hpp"
#include "omniscan_bridge/core/ping_protocol.hpp"
#include "omniscan_bridge/core/status.hpp"

namespace pp = omniscan_bridge::pp;
using omniscan_bridge::PingParser;
using omniscan_bridge::point_set_to_vessel_frame;
using omniscan_bridge::SonarHealthTracker;
using omniscan_bridge::SonarMounting;
using omniscan_bridge::VesselPoint;

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kDepth = 18.0;    // flat seabed below the transducer
constexpr double kSos = 1500.0;
constexpr std::uint64_t kUtc0 = 1700000000000ULL;

/// One ping over a flat seabed, as a sonar tilted `tilt_deg` would see it:
/// beams whose slant range reaches the bottom are BOTTOM, the steepest few are
/// water column, and the near-horizontal ones see nothing.
pp::PointSet flat_seabed_ping(std::uint32_t ping_number, double tilt_deg, int beams = 256)
{
  pp::PointSet ps;
  ps.ping_number = ping_number;
  ps.speed_of_sound = static_cast<float>(kSos);
  ps.utc_msec = kUtc0 + ping_number * 200ULL;
  for (int i = 0; i < beams; ++i) {
    // -30..+60 degrees: tilted 35, the fan runs from 5 degrees starboard of
    // vertical out past the horizon, so the far beams see nothing and none of
    // it reaches the port side.
    const double angle = (-30.0 + 90.0 * i / (beams - 1)) * kPi / 180.0;
    // Angle of this beam from vertical, once the head is tilted.
    const double from_vertical = angle + tilt_deg * kPi / 180.0;
    pp::Point p;
    p.angle_rad = static_cast<float>(angle);
    if (std::cos(from_vertical) > 0.2) {
      const double range = kDepth / std::cos(from_vertical);
      p.tof_s = static_cast<float>(2.0 * range / kSos);
      p.power = 0.5F;
      p.pt_type = (i % 50 == 0) ? pp::PT_TYPE_WATER_COLUMN : pp::PT_TYPE_BOTTOM;
    }
    ps.points.push_back(p);
  }
  return ps;
}

pp::Bytes synthetic_stream(int pings, double tilt_deg)
{
  pp::Bytes out;
  for (int i = 1; i <= pings; ++i) {
    const auto ping = pp::encode_point_set(flat_seabed_ping(static_cast<std::uint32_t>(i), tilt_deg));
    out.insert(out.end(), ping.begin(), ping.end());
    pp::AttitudeReport att;  // level
    att.utc_msec = kUtc0 + static_cast<std::uint64_t>(i) * 200ULL;
    const auto a = pp::encode_attitude_report(att);
    out.insert(out.end(), a.begin(), a.end());
  }
  return out;
}

struct Pipeline
{
  PingParser parser;
  SonarHealthTracker tracker;
  std::vector<std::vector<VesselPoint>> clouds;
  double now = 0.0;
};

/// Parse a stream the way the node does, and keep the point clouds.
void feed_through(Pipeline & r, const pp::Bytes & stream, const SonarMounting & mounting)
{
  for (const auto & [frame, message] : r.parser.feed_and_decode(stream)) {
    (void)frame;
    if (const auto * ps = std::get_if<pp::PointSet>(&message)) {
      r.now += 0.2;
      r.tracker.on_point_set(
        ps->utc_msec, static_cast<std::uint32_t>(ps->points.size()),
        static_cast<std::uint32_t>(ps->bottom_count()), ps->speed_of_sound, r.now,
        static_cast<std::int64_t>(ps->utc_msec));
      r.clouds.push_back(
        point_set_to_vessel_frame(*ps, mounting, r.tracker.roll_deg(), r.tracker.pitch_deg()));
    } else if (const auto * att = std::get_if<pp::AttitudeReport>(&message)) {
      r.tracker.on_attitude(att->pitch_deg(), att->roll_deg());
    }
  }
}

SonarMounting flush_starboard()
{
  SonarMounting m;
  m.tilt_deg = 35.0;
  m.lever_x_m = 0.0;
  m.lever_y_m = 0.0;
  m.lever_z_m = 0.0;
  return m;
}

}  // namespace

TEST(EndToEnd, ACleanStreamProducesTheSeabedItWasMadeFrom)
{
  Pipeline r;
  feed_through(r, synthetic_stream(40, 35.0), flush_starboard());

  ASSERT_EQ(r.clouds.size(), 40U);
  EXPECT_EQ(r.parser.stats().checksum_errors, 0U);
  EXPECT_EQ(r.parser.stats().bytes_discarded, 0U);
  EXPECT_EQ(r.parser.stats().packet_loss_ratio(), 0.0);

  for (const auto & cloud : r.clouds) {
    ASSERT_FALSE(cloud.empty());
    for (const auto & p : cloud) {
      // The seabed is flat at 18 m, so every point must land on it.
      EXPECT_NEAR(p.z, -kDepth, 1e-3) << "every detection must be on the seabed";
      EXPECT_LT(p.y, 0.5) << "a starboard install must not paint the port side";
      EXPECT_GE(p.power, 0.0);
      EXPECT_LE(p.power, 1.0);
    }
  }
}

TEST(EndToEnd, WaterColumnPointsNeverReachTheBathymetry)
{
  Pipeline r;
  const auto ping = flat_seabed_ping(1, 35.0);
  feed_through(r, pp::encode_point_set(ping), flush_starboard());
  ASSERT_EQ(r.clouds.size(), 1U);
  EXPECT_EQ(r.clouds[0].size(), ping.bottom_count());
}

TEST(EndToEnd, HealthMatchesTheStreamThatProducedIt)
{
  Pipeline r;
  feed_through(r, synthetic_stream(30, 35.0), flush_starboard());
  const auto h = r.tracker.health(
    true, r.parser.stats().packet_loss_ratio(), r.parser.stats().frames_parsed,
    r.parser.stats().checksum_errors, r.parser.stats().bytes_discarded, 0.1, r.now);
  EXPECT_EQ(h.points_per_ping, 256U);
  EXPECT_GT(h.valid_points_per_ping, 0U);
  EXPECT_LE(h.valid_points_per_ping, 256U);
  EXPECT_NEAR(h.speed_of_sound, 1500.0, 1e-9);
  EXPECT_TRUE(h.clock_ok());
  EXPECT_EQ(h.packets_parsed, 60U);  // 30 point sets + 30 attitude reports
  EXPECT_NEAR(h.actual_ping_rate_hz, 5.0, 0.25);
}

TEST(EndToEnd, ADamagedStreamStillYieldsMostOfTheSurvey)
{
  // Bytes lost and corrupted frames: the parser must resynchronise, and the
  // damage must show up in the counters rather than as a silent hole.
  const auto clean = synthetic_stream(40, 35.0);
  auto damaged = clean;
  damaged.erase(damaged.begin() + 5000, damaged.begin() + 5600);
  damaged[20000] ^= 0xFF;
  damaged[60000] ^= 0xFF;

  Pipeline clean_run;
  feed_through(clean_run, clean, flush_starboard());
  Pipeline r;
  feed_through(r, damaged, flush_starboard());

  EXPECT_GT(r.parser.stats().bytes_discarded, 0U);
  EXPECT_GE(r.parser.stats().checksum_errors, 1U);
  EXPECT_GE(r.clouds.size(), clean_run.clouds.size() - 6);
  EXPECT_GT(r.parser.stats().packet_loss_ratio(), 0.0);
}

TEST(EndToEnd, AStreamFedInSmallPiecesGivesTheSameResult)
{
  // UDP datagrams and TCP reads split the stream wherever they like.
  const auto stream = synthetic_stream(10, 35.0);
  Pipeline whole;
  feed_through(whole, stream, flush_starboard());

  Pipeline pieces;
  for (std::size_t i = 0; i < stream.size(); i += 333) {
    const auto end = std::min(stream.size(), i + 333);
    feed_through(pieces, pp::Bytes(stream.begin() + static_cast<std::ptrdiff_t>(i),
      stream.begin() + static_cast<std::ptrdiff_t>(end)), flush_starboard());
  }
  ASSERT_EQ(pieces.clouds.size(), whole.clouds.size());
  for (std::size_t i = 0; i < whole.clouds.size(); ++i) {
    EXPECT_EQ(pieces.clouds[i].size(), whole.clouds[i].size());
  }
}

TEST(EndToEnd, ClockDriftInTheStreamIsDetectedDownstream)
{
  // The sonar's clock runs 40 ms fast per second; the tracker must see it from
  // the bytes alone, with the Jetson's own clock as the honest reference.
  PingParser parser;
  SonarHealthTracker tracker;
  for (std::uint32_t i = 1; i <= 150; ++i) {  // 30 s at 5 Hz
    auto ps = flat_seabed_ping(i, 35.0, 16);
    const std::uint64_t wall = kUtc0 + i * 200ULL;
    ps.utc_msec = wall + static_cast<std::uint64_t>(40.0 * (i * 0.2));
    for (const auto & [frame, message] : parser.feed_and_decode(pp::encode_point_set(ps))) {
      (void)frame;
      const auto & decoded = std::get<pp::PointSet>(message);
      tracker.on_point_set(
        decoded.utc_msec, 16, 1, decoded.speed_of_sound, i * 0.2,
        static_cast<std::int64_t>(wall));
    }
  }
  EXPECT_FALSE(tracker.health(true, 0, 0, 0, 0, 0.1, 30.0).clock_ok());
}
