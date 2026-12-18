// Cerulean **Ping Protocol** codec.
//
// No ROS, no third-party dependency. The C++ twin of
// `omniscan_bridge/core/ping_protocol.py`, which stays in the tree because
// mission_recorder, asket_sim and gui_backend still import it. The two must
// describe the same bytes: `test/cpp/test_ping_protocol.cpp` pins the layouts
// below against frames produced by the Python encoder.
//
// Every layout is transcribed from Cerulean's published documentation
// (docs.ceruleansonar.com). Two things those pages do not state, and which are
// therefore assumptions:
//
// * **Endianness.** Little-endian, as in the Blue Robotics protocol this
//   descends from. A wrong guess fails immediately: a big-endian `num_points`
//   would be astronomically large and the length cross-check would reject it.
//   Every field is assembled byte by byte below, so the host's own byte order
//   never matters.
// * **`vec3`.** Not in the nomenclature table; taken as three `float`, the only
//   reading consistent with the documented fixed payload sizes.
//
// Frame layout — "Universal Packet Format", confirmed against the table:
//
//     offset      size  field
//     ----------  ----  ---------------------------------------------
//     0           1     'B'  (0x42)
//     1           1     'R'  (0x52)
//     2-3         2     N, number of bytes in the payload
//     4-5         2     packet_id
//     6           1     src_device_id
//     7           1     dst_device_id
//     8..8+N-1    N     payload
//     8+N..8+N+1  2     checksum: sum of bytes 0..8+N-1, truncated to 16 bits
//
// The checksum is weak — it will not catch a transposition — which is why the
// parser also validates declared counts against payload lengths.

#pragma once

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

namespace omniscan_bridge::pp
{

using Bytes = std::vector<std::uint8_t>;

// -- frame constants ---------------------------------------------------------

constexpr std::uint8_t START_BYTE_1 = 'B';
constexpr std::uint8_t START_BYTE_2 = 'R';
constexpr std::size_t HEADER_SIZE = 8;
constexpr std::size_t CHECKSUM_SIZE = 2;
/// The length field is a uint16, so this is the protocol's own ceiling.
constexpr std::size_t MAX_PAYLOAD_LENGTH = 65535;
/// Default port for the Omniscan 3D.
constexpr std::uint16_t DEFAULT_PORT = 62312;

// Message IDs, from the published index of packet types.
constexpr std::uint16_t MSG_NOP = 0;
constexpr std::uint16_t MSG_ACK = 1;
constexpr std::uint16_t MSG_NACK = 2;
constexpr std::uint16_t MSG_ASCII_TEXT = 3;
constexpr std::uint16_t MSG_DEVICE_INFORMATION = 4;
constexpr std::uint16_t MSG_GENERAL_REQUEST = 6;
constexpr std::uint16_t MSG_NMEA_WRAPPER = 109;
constexpr std::uint16_t MSG_MAVLINK_WRAPPER = 150;
constexpr std::uint16_t MSG_ATTITUDE_REPORT = 504;
constexpr std::uint16_t MSG_END_PING_INFO = 3010;
constexpr std::uint16_t MSG_OS3D_SET_PING_PARAMETERS = 3024;
constexpr std::uint16_t MSG_OS3D_POINT_SET = 3104;

// -- point classification ----------------------------------------------------

/// `pt_type` values, per the OS3D_POINT_SET definition.
constexpr std::uint8_t PT_TYPE_UNCLASSIFIED = 0;
constexpr std::uint8_t PT_TYPE_BOTTOM = 1;
constexpr std::uint8_t PT_TYPE_WATER_COLUMN = 2;

// -- payload sizes -----------------------------------------------------------

/// atof_point_t: float angle (rad), float tof (s), float pwr, u8 pt_type, u8[3].
constexpr std::size_t POINT_SIZE = 16;
/// OS3D_POINT_SET (3104) header, then `num_points` x POINT_SIZE.
constexpr std::size_t POINT_SET_HEADER_SIZE = 80;
/// ATTITUDE_REPORT (504): vec3 up_vec | vec3 reserved | u64 utc_msec |
/// u32 pwr_up_msec | u8 channel_number.
constexpr std::size_t ATTITUDE_SIZE = 37;
/// END_PING_INFO (3010).
constexpr std::size_t END_PING_INFO_SIZE = 80;
/// OS3D_SET_PING_PARAMETERS (3024).
constexpr std::size_t SET_PING_PARAMETERS_SIZE = 36;

/// Thrown when a payload cannot be decoded as the message it claims to be, or
/// when an outbound message would carry a value the device does not accept.
class PingProtocolError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

// -- decoded message types ---------------------------------------------------

/// A checksum-valid frame, payload still undecoded.
struct Frame
{
  std::uint16_t message_id = 0;
  std::uint8_t src_device_id = 0;
  std::uint8_t dst_device_id = 0;
  Bytes payload;

  std::string name() const;
};

/// One beam's detection, in the sensor frame.
struct Point
{
  float angle_rad = 0.0F;
  float tof_s = 0.0F;
  float power = 0.0F;
  std::uint8_t pt_type = PT_TYPE_UNCLASSIFIED;

  /// Only a bottom detection is seabed. An unclassified point is one the
  /// sonar could not place, and a water-column point is a fish, a thermocline
  /// or a wake: painting either as seabed would put features in the
  /// bathymetry that are not on the bottom.
  bool is_bottom() const {return pt_type == PT_TYPE_BOTTOM;}
};

struct PointSet
{
  std::uint32_t ping_number = 0;
  float speed_of_sound = 0.0F;
  std::uint64_t utc_msec = 0;
  std::vector<Point> points;
  std::uint32_t pwr_up_msec = 0;
  std::uint8_t version = 1;
  std::uint8_t device_number = 0;
  /// Power levels the sonar itself considers strong / reasonable / liberal:
  /// the device's own opinion of its data quality.
  float pwr_threshold_high = 0.0F;
  float pwr_threshold_med = 0.0F;
  float pwr_threshold_low = 0.0F;
  /// True when `num_points` disagreed with the payload length. The points
  /// present are still returned — a truncated ping is more useful than none —
  /// but the caller must treat the ping as suspect.
  bool length_mismatch = false;

  std::size_t bottom_count() const;
};

/// Device attitude, reported as the world up vector in the device frame
/// (x forward, y port, z up). Roll and pitch are derived from it.
struct AttitudeReport
{
  float up_x = 0.0F;
  float up_y = 0.0F;
  float up_z = 1.0F;
  std::uint64_t utc_msec = 0;
  std::uint32_t pwr_up_msec = 0;
  std::uint8_t channel_number = 0;

  /// Rotation about the forward axis, port-up positive (REP-103).
  double roll_deg() const;
  /// Rotation about the port axis, nose-up positive.
  double pitch_deg() const;
};

struct EndPingInfo
{
  std::uint32_t ping_number = 0;
  /// The rate the sonar actually achieved, which is not always the one it was
  /// asked for — a long range forces a slower ping.
  float ping_hz_realized = 0.0F;
  float range_start_m = 0.0F;
  float range_end_m = 0.0F;
  std::int32_t gain_index = 0;
  std::uint64_t utc_msec = 0;
  std::uint32_t pwr_up_msec = 0;
  float up_x = 0.0F;
  float up_y = 0.0F;
  float up_z = 1.0F;
  float water_degc = -1000.0F;
  float water_bar = -1000.0F;
  std::uint16_t pulse_usec = 0;
  std::uint16_t n_range_bins = 0;
  std::uint16_t samples_per_range_bin = 0;
  std::uint8_t device_number = 0;

  /// -1000 is the documented "no sensor present" value, not a reading.
  bool has_water_temperature() const {return water_degc > -999.0F;}
};

/// Outbound settings for OS3D_SET_PING_PARAMETERS.
struct PingParameters
{
  /// Start of the recorded range window. Ignored in auto-range mode.
  float start_m = 0.0F;
  /// End of the range window. **Zero means the sonar tracks the bottom
  /// itself**, which is not the same as "no range".
  float end_m = 0.0F;
  float speed_of_sound = 1500.0F;
  /// -1 is auto gain and is what Cerulean recommend; 0..10 is manual.
  std::int16_t gain_index = -1;
  /// The wire carries a period, not a rate: pings per second = 1000 / this.
  std::int16_t msec_per_ping = 200;
  bool ping_enable = true;
  /// Used by SonarView; not generally useful to us and it costs bandwidth.
  bool enable_channel_data = false;
  /// **Must be true or no angle/time-of-flight points are produced at all.**
  bool enable_atof_data = true;
  /// Production-test field; the documentation says set it to 450000.
  std::int32_t target_ping_hz = 450000;
  /// Range resolution, 200..1000 inclusive.
  std::uint16_t n_range_steps = 400;
  /// Pulse length in range steps; 1.5 is the recommended value.
  float pulse_len_steps = 1.5F;

  double ping_rate_hz() const;

  /// Default parameters at the given rate. The period is rounded half to even
  /// and clamped to what the int16 field can carry, as the Python does.
  static PingParameters from_rate(double ping_rate_hz);
};

/// What `decode_payload` can return. `std::monostate` is a message we do not
/// consume, which is not an error: the device sends more than we need.
using Message = std::variant<std::monostate, PointSet, AttitudeReport, EndPingInfo>;

// -- checksum ----------------------------------------------------------------

/// Sum of all bytes in the packet up to the checksum, truncated to 16 bits.
std::uint16_t checksum(const std::uint8_t * data, std::size_t size);

// -- encoding ----------------------------------------------------------------

/// Wrap a payload in a Ping Protocol frame, checksum included.
Bytes encode_frame(
  std::uint16_t message_id, const Bytes & payload,
  std::uint8_t src_device_id = 0, std::uint8_t dst_device_id = 0);

Bytes encode_point_set(const PointSet & ps);
Bytes encode_attitude_report(const AttitudeReport & att);
Bytes encode_end_ping_info(const EndPingInfo & info);
/// Refuses a gain outside -1..10 or a range resolution outside 200..1000.
Bytes encode_set_ping_parameters(const PingParameters & params);

// -- payload decoding --------------------------------------------------------

/// Cross-checks the declared `num_points` against the bytes actually present.
/// A mismatch is flagged rather than trusted: a wrong layout assumption would
/// otherwise produce a plausible-looking cloud of nonsense.
PointSet decode_point_set(const Bytes & payload);
AttitudeReport decode_attitude_report(const Bytes & payload);
EndPingInfo decode_end_ping_info(const Bytes & payload);
/// Only the simulated device needs this, but it means the encoder is
/// round-trip tested rather than merely asserted about.
PingParameters decode_set_ping_parameters(const Bytes & payload);

/// Decode the messages this bridge consumes. Throws PingProtocolError when a
/// payload is too short for the message it claims to be.
Message decode_payload(const Frame & frame);

}  // namespace omniscan_bridge::pp
