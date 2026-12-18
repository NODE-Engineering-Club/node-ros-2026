#include "omniscan_bridge/core/geometry.hpp"

#include <algorithm>
#include <cmath>

namespace omniscan_bridge
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

double radians(double deg) {return deg * kPi / 180.0;}

/// Roll: rotation about the forward axis, starboard-down positive.
void rotate_x(double & y, double & z, double roll)
{
  const double ny = y * std::cos(roll) - z * std::sin(roll);
  const double nz = y * std::sin(roll) + z * std::cos(roll);
  y = ny;
  z = nz;
}

/// Pitch: rotation about the port axis, nose-up positive.
void rotate_pitch(double & x, double & z, double pitch)
{
  const double nx = x * std::cos(pitch) + z * std::sin(pitch);
  const double nz = -x * std::sin(pitch) + z * std::cos(pitch);
  x = nx;
  z = nz;
}

/// Yaw: rotation about the up axis, counter-clockwise positive.
void rotate_z(double & x, double & y, double yaw)
{
  const double nx = x * std::cos(yaw) - y * std::sin(yaw);
  const double ny = x * std::sin(yaw) + y * std::cos(yaw);
  x = nx;
  y = ny;
}

}  // namespace

bool SonarMounting::operator==(const SonarMounting & o) const
{
  return tilt_deg == o.tilt_deg && yaw_deg == o.yaw_deg && pitch_deg == o.pitch_deg &&
         lever_x_m == o.lever_x_m && lever_y_m == o.lever_y_m && lever_z_m == o.lever_z_m &&
         side == o.side;
}

double range_from_tof(double tof_s, double speed_of_sound_ms)
{
  return tof_s * speed_of_sound_ms / 2.0;
}

Vec3 sensor_to_vessel(
  double angle_rad, double range_m, const SonarMounting & mounting,
  double roll_deg, double pitch_deg)
{
  // 1. Sensor frame, exactly as the brief defines it.
  const double y_s = range_m * std::sin(angle_rad);  // lateral
  const double z_s = range_m * std::cos(angle_rad);  // along the boresight

  // 2. Mounting tilt, about the vessel's forward axis. With zero tilt the
  //    boresight points straight down, so the sensor's +z maps to vessel -z.
  //    Lateral is positive to starboard, depth positive downwards.
  const double tilt = radians(mounting.tilt_deg);
  const double lateral_stbd = y_s * std::cos(tilt) + z_s * std::sin(tilt);
  const double depth = z_s * std::cos(tilt) - y_s * std::sin(tilt);

  // Into REP-103: x forward, y port, z up.
  Vec3 v{0.0, -lateral_stbd, -depth};

  // 3. Fixed mounting yaw and pitch of the head itself.
  if (mounting.yaw_deg != 0.0) {
    rotate_z(v.x, v.y, radians(-mounting.yaw_deg));
  }
  if (mounting.pitch_deg != 0.0) {
    rotate_pitch(v.x, v.z, radians(mounting.pitch_deg));
  }

  // 4. Lever arm from the GNSS antenna. Applied before vessel attitude,
  //    because the transducer rotates with the hull about the antenna.
  v.x += mounting.lever_x_m;
  v.y += mounting.lever_y_m;
  v.z += mounting.lever_z_m;

  // 5. Vessel attitude at the instant of the ping.
  if (roll_deg != 0.0) {
    rotate_x(v.y, v.z, radians(roll_deg));
  }
  if (pitch_deg != 0.0) {
    rotate_pitch(v.x, v.z, radians(pitch_deg));
  }
  return v;
}

std::vector<VesselPoint> point_set_to_vessel_frame(
  const pp::PointSet & point_set, const SonarMounting & mounting,
  double roll_deg, double pitch_deg,
  std::optional<double> max_range_m,
  std::optional<double> speed_of_sound_override)
{
  // As in the Python, a zero override means "not given".
  const double sos = (speed_of_sound_override && *speed_of_sound_override != 0.0) ?
    *speed_of_sound_override : static_cast<double>(point_set.speed_of_sound);
  // Written as a negation so a NaN speed of sound also yields nothing.
  if (!(sos > 0.0)) {
    return {};
  }

  std::vector<VesselPoint> out;
  out.reserve(point_set.points.size());
  for (const auto & p : point_set.points) {
    if (!p.is_bottom()) {
      continue;
    }
    const double rng = range_from_tof(p.tof_s, sos);
    if (rng <= 0.0 || (max_range_m && rng > *max_range_m)) {
      continue;
    }
    const Vec3 v = sensor_to_vessel(p.angle_rad, rng, mounting, roll_deg, pitch_deg);
    out.push_back({v.x, v.y, v.z, static_cast<double>(p.power)});
  }
  return out;
}

SwathExtent swath_extent(const std::vector<VesselPoint> & points)
{
  if (points.empty()) {
    return {};
  }
  SwathExtent e;
  e.nearest_lateral = std::abs(points.front().y);
  e.farthest_lateral = e.nearest_lateral;
  double depth_sum = 0.0;
  for (const auto & p : points) {
    e.nearest_lateral = std::min(e.nearest_lateral, std::abs(p.y));
    e.farthest_lateral = std::max(e.farthest_lateral, std::abs(p.y));
    depth_sum += -p.z;
  }
  e.mean_depth = depth_sum / static_cast<double>(points.size());
  return e;
}

}  // namespace omniscan_bridge
