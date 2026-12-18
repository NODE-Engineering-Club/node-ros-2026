// Sensor frame to vessel frame.
//
// The sonar reports an **angle** and a **time of flight**. It knows nothing
// about where it is or which way it points; turning that into a point on the
// vessel is our job, and this is where it happens.
//
// Georeferencing is deliberately *not* here. The bridge publishes vessel-frame
// points; position and heading are recorded alongside the raw stream and
// merged afterwards (brief, section 5). Mixing the two would couple sonar
// output to GNSS availability, and a dropout would then corrupt the point
// cloud instead of merely annotating it.
//
// Sensor frame, as the brief defines it:
//
//     range = tof * speed_of_sound / 2
//     y     = range * sin(angle)      // lateral
//     z     = range * cos(angle)      // along the sensor boresight
//
// Vessel frame is REP-103: x forward, y port, z up, origin at the GNSS antenna.
//
// Order of operations:
//   1. sensor angle/tof -> sensor-frame (y, z)
//   2. rotate by the mounting tilt about the vessel's forward axis
//   3. rotate by the mounting yaw and pitch, if the transducer is not square
//   4. translate by the lever arm from the GNSS antenna
//   5. rotate by the vessel attitude (roll, pitch) at the instant of the ping
//
// Steps 2-4 are fixed installation geometry. Step 5 changes every ping.

#pragma once

#include <optional>
#include <string>
#include <vector>

#include "omniscan_bridge/core/ping_protocol.hpp"

namespace omniscan_bridge
{

/// Where the transducer is and which way it looks. All values PROVISIONAL
/// until measured — see docs/open_questions.md Q2.
struct SonarMounting
{
  /// Downward tilt of the fan's centre from vertical, degrees. Positive tilts
  /// towards starboard, matching a starboard-looking install.
  double tilt_deg = 35.0;
  /// Rotation about the vertical axis, degrees, if the head is not square to
  /// the hull. Positive is clockwise seen from above.
  double yaw_deg = 0.0;
  /// Nose-up pitch of the head, degrees.
  double pitch_deg = 0.0;

  /// Lever arm from the GNSS antenna to the transducer, in vessel frame
  /// (x forward, y port, z up), metres.
  double lever_x_m = -0.20;
  double lever_y_m = -0.35;  // negative y = starboard
  double lever_z_m = -0.15;  // below the antenna

  /// Which side the fan looks at. Only used for sanity checks and for the
  /// coverage overlay; the tilt sign is what actually steers the geometry.
  std::string side = "starboard";

  bool operator==(const SonarMounting & other) const;
};

struct Vec3
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

/// One seabed detection in the vessel frame.
struct VesselPoint
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double power = 0.0;
};

/// Two-way time of flight to one-way range, in metres. The factor of two is
/// why the speed of sound travels with every ping: assuming 1500 m/s when the
/// sonar used 1520 puts a 20 m bottom 27 cm out, across the whole survey.
double range_from_tof(double tof_s, double speed_of_sound_ms);

/// One beam's detection, from sensor angle/range to a vessel-frame point.
Vec3 sensor_to_vessel(
  double angle_rad, double range_m, const SonarMounting & mounting,
  double roll_deg = 0.0, double pitch_deg = 0.0);

/// A whole ping in the vessel frame.
///
/// Only bottom points are kept. Beams with no detection are dropped rather
/// than emitted at range zero, where they would sit on the hull and read as a
/// boulder underneath the boat. `speed_of_sound_override` exists only for
/// testing against a known value; in operation the sonar's own figure is used,
/// because it is the one it actually applied.
std::vector<VesselPoint> point_set_to_vessel_frame(
  const pp::PointSet & point_set, const SonarMounting & mounting,
  double roll_deg = 0.0, double pitch_deg = 0.0,
  std::optional<double> max_range_m = std::nullopt,
  std::optional<double> speed_of_sound_override = std::nullopt);

/// Nearest lateral, farthest lateral and mean depth for one ping: how wide the
/// swath actually was, not how wide the range setting says it could have
/// been. An empty ping returns zeros, which the overlay renders as a gap.
struct SwathExtent
{
  double nearest_lateral = 0.0;
  double farthest_lateral = 0.0;
  double mean_depth = 0.0;
};
SwathExtent swath_extent(const std::vector<VesselPoint> & points);

}  // namespace omniscan_bridge
