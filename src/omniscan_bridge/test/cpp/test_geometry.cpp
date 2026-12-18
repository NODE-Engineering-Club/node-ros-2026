// Sensor frame to vessel frame. The sonar reports angles and times; everything
// about where those detections actually are is asserted here. Ported from
// test_geometry.py.

#include <gtest/gtest.h>

#include <cmath>

#include "omniscan_bridge/core/geometry.hpp"

namespace pp = omniscan_bridge::pp;
using omniscan_bridge::point_set_to_vessel_frame;
using omniscan_bridge::range_from_tof;
using omniscan_bridge::sensor_to_vessel;
using omniscan_bridge::SonarMounting;
using omniscan_bridge::swath_extent;

namespace
{

double rad(double d) {return d * 3.14159265358979323846 / 180.0;}

/// No lever arm, so the rotation can be checked on its own.
SonarMounting flush(double tilt_deg)
{
  SonarMounting m;
  m.tilt_deg = tilt_deg;
  m.lever_x_m = 0.0;
  m.lever_y_m = 0.0;
  m.lever_z_m = 0.0;
  return m;
}

pp::PointSet one_ping(float sos, std::vector<pp::Point> points)
{
  pp::PointSet ps;
  ps.ping_number = 1;
  ps.speed_of_sound = sos;
  ps.points = std::move(points);
  return ps;
}

}  // namespace

TEST(Geometry, TimeOfFlightIsTwoWay)
{
  // Forgetting the factor of two doubles every depth in the survey.
  EXPECT_DOUBLE_EQ(range_from_tof(0.02, 1500.0), 15.0);
}

TEST(Geometry, TheSonarsOwnSpeedOfSoundIsUsed)
{
  // Assuming 1500 when the sonar used 1520 puts a 20 m bottom 27 cm out.
  const auto out = point_set_to_vessel_frame(one_ping(1520.0F, {{0.0F, 0.02F, 1.0F, 1}}), flush(0));
  ASSERT_EQ(out.size(), 1U);
  EXPECT_NEAR(-out[0].z, 15.2, 1e-5);
}

TEST(Geometry, ZeroTiltPointsStraightDown)
{
  const auto v = sensor_to_vessel(0.0, 20.0, flush(0));
  EXPECT_EQ(v.x, 0.0);
  EXPECT_NEAR(v.y, 0.0, 1e-12);
  EXPECT_NEAR(v.z, -20.0, 1e-12) << "z is up in REP-103, so down is negative";
}

TEST(Geometry, MountingTiltSwingsTheBoresightToStarboard)
{
  const auto v = sensor_to_vessel(0.0, 20.0, flush(35.0));
  EXPECT_EQ(v.x, 0.0);
  EXPECT_NEAR(v.y, -20.0 * std::sin(rad(35.0)), 1e-9);  // -y = starboard
  EXPECT_NEAR(v.z, -20.0 * std::cos(rad(35.0)), 1e-9);
  EXPECT_NEAR(std::hypot(v.y, v.z), 20.0, 1e-9) << "tilt must not change the range";
}

TEST(Geometry, APortInstallPutsTheSwathOnTheOtherSide)
{
  const auto stbd = sensor_to_vessel(0.0, 20.0, flush(35.0));
  const auto port = sensor_to_vessel(0.0, 20.0, flush(-35.0));
  EXPECT_LT(stbd.y, 0.0);
  EXPECT_GT(port.y, 0.0);
}

TEST(Geometry, TheLeverArmIsApplied)
{
  SonarMounting m;
  m.tilt_deg = 0.0;
  m.lever_x_m = -0.2;
  m.lever_y_m = -0.35;
  m.lever_z_m = -0.15;
  const auto v = sensor_to_vessel(0.0, 0.0, m);
  EXPECT_NEAR(v.x, -0.2, 1e-12);
  EXPECT_NEAR(v.y, -0.35, 1e-12);
  EXPECT_NEAR(v.z, -0.15, 1e-12);
}

TEST(Geometry, VesselRollMovesTheSwath)
{
  const auto m = flush(30.0);
  const auto level = sensor_to_vessel(0.0, 20.0, m, 0.0);
  const auto rolled = sensor_to_vessel(0.0, 20.0, m, 10.0);
  EXPECT_GT(std::abs(rolled.y - level.y), 1.0);
  EXPECT_NEAR(std::hypot(rolled.y, rolled.z), std::hypot(level.y, level.z), 1e-9);
}

TEST(Geometry, RollOfExactlyTheTiltPutsTheBeamFlatOutSideways)
{
  const auto v = sensor_to_vessel(0.0, 10.0, flush(45.0), -45.0);
  EXPECT_NEAR(v.z, 0.0, 1e-9);
  EXPECT_NEAR(v.y, -10.0, 1e-9);
}

TEST(Geometry, BeamsWithNoDetectionAreDroppedNotPlacedOnTheHull)
{
  const auto out = point_set_to_vessel_frame(
    one_ping(1500.0F, {{0.0F, 0.0F, 0.0F, 0}, {0.1F, 0.02F, 0.8F, 1}}), SonarMounting{});
  EXPECT_EQ(out.size(), 1U);
}

TEST(Geometry, AZeroSpeedOfSoundYieldsNothingRatherThanGarbage)
{
  EXPECT_TRUE(
    point_set_to_vessel_frame(one_ping(0.0F, {{0.0F, 0.02F, 1.0F, 1}}), SonarMounting{}).empty());
}

TEST(Geometry, PointsBeyondTheRangeSettingAreDropped)
{
  const auto out = point_set_to_vessel_frame(
    one_ping(1500.0F, {{0.0F, 0.02F, 1.0F, 1}, {0.0F, 0.2F, 1.0F, 1}}), SonarMounting{}, 0.0,
    0.0, 30.0);
  EXPECT_EQ(out.size(), 1U);
}

TEST(Geometry, SwathExtentReportsWhatWasEnsonified)
{
  std::vector<pp::Point> points;
  for (const float a : {-0.3F, 0.0F, 0.3F}) {
    points.push_back({a, 20.0F * 2.0F / 1500.0F, 1.0F, 1});
  }
  const auto e = swath_extent(point_set_to_vessel_frame(one_ping(1500.0F, points), flush(35.0)));
  EXPECT_GT(e.nearest_lateral, 0.0);
  EXPECT_LT(e.nearest_lateral, e.farthest_lateral);
  EXPECT_GT(e.mean_depth, 0.0);
}

TEST(Geometry, AnEmptyPingReportsZeroExtentSoTheOverlayShowsAGap)
{
  const auto e = swath_extent({});
  EXPECT_EQ(e.nearest_lateral, 0.0);
  EXPECT_EQ(e.farthest_lateral, 0.0);
  EXPECT_EQ(e.mean_depth, 0.0);
}
