#include "omniscan_bridge/core/ping_protocol.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>

namespace omniscan_bridge::pp
{

namespace
{

// Little-endian field access, byte by byte, so the host's byte order never
// enters into it.

class Writer
{
public:
  explicit Writer(Bytes & out)
  : out_(out) {}

  void u8(std::uint8_t v) {out_.push_back(v);}
  void u16(std::uint16_t v)
  {
    u8(static_cast<std::uint8_t>(v & 0xFFU));
    u8(static_cast<std::uint8_t>((v >> 8U) & 0xFFU));
  }
  void u32(std::uint32_t v)
  {
    for (unsigned shift = 0; shift < 32; shift += 8) {
      u8(static_cast<std::uint8_t>((v >> shift) & 0xFFU));
    }
  }
  void u64(std::uint64_t v)
  {
    for (unsigned shift = 0; shift < 64; shift += 8) {
      u8(static_cast<std::uint8_t>((v >> shift) & 0xFFU));
    }
  }
  void i16(std::int16_t v) {u16(static_cast<std::uint16_t>(v));}
  void i32(std::int32_t v) {u32(static_cast<std::uint32_t>(v));}
  void f32(float v)
  {
    std::uint32_t bits = 0;
    std::memcpy(&bits, &v, sizeof bits);
    u32(bits);
  }
  void zeros(std::size_t n) {out_.insert(out_.end(), n, 0);}

private:
  Bytes & out_;
};

class Reader
{
public:
  Reader(const Bytes & in, std::size_t offset)
  : in_(in), pos_(offset) {}

  std::uint8_t u8() {return in_[pos_++];}
  std::uint16_t u16()
  {
    const auto lo = static_cast<std::uint16_t>(u8());
    const auto hi = static_cast<std::uint16_t>(u8());
    return static_cast<std::uint16_t>(lo | (hi << 8U));
  }
  std::uint32_t u32()
  {
    std::uint32_t v = 0;
    for (unsigned shift = 0; shift < 32; shift += 8) {
      v |= static_cast<std::uint32_t>(u8()) << shift;
    }
    return v;
  }
  std::uint64_t u64()
  {
    std::uint64_t v = 0;
    for (unsigned shift = 0; shift < 64; shift += 8) {
      v |= static_cast<std::uint64_t>(u8()) << shift;
    }
    return v;
  }
  std::int16_t i16() {return static_cast<std::int16_t>(u16());}
  std::int32_t i32() {return static_cast<std::int32_t>(u32());}
  float f32()
  {
    const std::uint32_t bits = u32();
    float v = 0.0F;
    std::memcpy(&v, &bits, sizeof v);
    return v;
  }
  void skip(std::size_t n) {pos_ += n;}

private:
  const Bytes & in_;
  std::size_t pos_;
};

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

}  // namespace

// -- message types -----------------------------------------------------------

std::string Frame::name() const
{
  switch (message_id) {
    case MSG_NOP: return "NOP";
    case MSG_ACK: return "ACK";
    case MSG_NACK: return "NACK";
    case MSG_ASCII_TEXT: return "ASCII_TEXT";
    case MSG_DEVICE_INFORMATION: return "DEVICE_INFORMATION";
    case MSG_GENERAL_REQUEST: return "GENERAL_REQUEST";
    case MSG_NMEA_WRAPPER: return "NMEA_WRAPPER";
    case MSG_MAVLINK_WRAPPER: return "MAVLINK_WRAPPER";
    case MSG_ATTITUDE_REPORT: return "ATTITUDE_REPORT";
    case MSG_END_PING_INFO: return "END_PING_INFO";
    case MSG_OS3D_SET_PING_PARAMETERS: return "OS3D_SET_PING_PARAMETERS";
    case MSG_OS3D_POINT_SET: return "OS3D_POINT_SET";
    default: return "UNKNOWN_" + std::to_string(message_id);
  }
}

std::size_t PointSet::bottom_count() const
{
  return static_cast<std::size_t>(
    std::count_if(points.begin(), points.end(), [](const Point & p) {return p.is_bottom();}));
}

double AttitudeReport::roll_deg() const
{
  return std::atan2(static_cast<double>(up_y), static_cast<double>(up_z)) * kRadToDeg;
}

double AttitudeReport::pitch_deg() const
{
  const double s = std::clamp(-static_cast<double>(up_x), -1.0, 1.0);
  return std::asin(s) * kRadToDeg;
}

double PingParameters::ping_rate_hz() const
{
  return msec_per_ping != 0 ? 1000.0 / msec_per_ping : 0.0;
}

PingParameters PingParameters::from_rate(double ping_rate_hz)
{
  PingParameters p;
  // std::nearbyint rounds half to even under the default rounding mode, which
  // is what Python's round() does: 400 Hz is 2.5 ms and must become 2, not 3.
  // Clamped as a double first: a rate of 1e-12 Hz is a period no integer type
  // holds, and converting it unclamped would be undefined behaviour.
  const double period = ping_rate_hz > 0.0 ? std::nearbyint(1000.0 / ping_rate_hz) : 1000.0;
  const double msec = std::clamp(period, 1.0, 32767.0);
  p.msec_per_ping = static_cast<std::int16_t>(msec);
  return p;
}

// -- checksum ----------------------------------------------------------------

std::uint16_t checksum(const std::uint8_t * data, std::size_t size)
{
  std::uint32_t sum = 0;
  for (std::size_t i = 0; i < size; ++i) {
    sum += data[i];
  }
  return static_cast<std::uint16_t>(sum & 0xFFFFU);
}

// -- encoding ----------------------------------------------------------------

Bytes encode_frame(
  std::uint16_t message_id, const Bytes & payload,
  std::uint8_t src_device_id, std::uint8_t dst_device_id)
{
  if (payload.size() > MAX_PAYLOAD_LENGTH) {
    throw PingProtocolError(
            "payload of " + std::to_string(payload.size()) +
            " bytes exceeds the field width");
  }
  Bytes out;
  out.reserve(HEADER_SIZE + payload.size() + CHECKSUM_SIZE);
  Writer w(out);
  w.u8(START_BYTE_1);
  w.u8(START_BYTE_2);
  w.u16(static_cast<std::uint16_t>(payload.size()));
  w.u16(message_id);
  w.u8(src_device_id);
  w.u8(dst_device_id);
  out.insert(out.end(), payload.begin(), payload.end());
  w.u16(checksum(out.data(), out.size()));
  return out;
}

Bytes encode_point_set(const PointSet & ps)
{
  Bytes payload;
  payload.reserve(POINT_SET_HEADER_SIZE + ps.points.size() * POINT_SIZE);
  Writer w(payload);
  //   u32 ping_number | float sos_mps | u16 num_points | u16 unused
  //   u32 unused | u64 utc_msec | u32 pwr_up_msec
  //   u8 version | u8 device_number | u8 unused | u8 reserved
  //   float pwr_threshold_high | float pwr_threshold_med | float pwr_threshold_low
  //   u32 reserved[9]
  w.u32(ps.ping_number);
  w.f32(ps.speed_of_sound);
  w.u16(static_cast<std::uint16_t>(ps.points.size()));
  w.u16(0);
  w.u32(0);
  w.u64(ps.utc_msec);
  w.u32(ps.pwr_up_msec);
  w.u8(ps.version);
  w.u8(ps.device_number);
  w.u8(0);
  w.u8(0);
  w.f32(ps.pwr_threshold_high);
  w.f32(ps.pwr_threshold_med);
  w.f32(ps.pwr_threshold_low);
  w.zeros(9 * 4);
  for (const auto & p : ps.points) {
    w.f32(p.angle_rad);
    w.f32(p.tof_s);
    w.f32(p.power);
    w.u8(p.pt_type);
    w.zeros(3);
  }
  return encode_frame(MSG_OS3D_POINT_SET, payload);
}

Bytes encode_attitude_report(const AttitudeReport & att)
{
  Bytes payload;
  Writer w(payload);
  w.f32(att.up_x);
  w.f32(att.up_y);
  w.f32(att.up_z);
  w.zeros(3 * 4);  // vec3 reserved
  w.u64(att.utc_msec);
  w.u32(att.pwr_up_msec);
  w.u8(att.channel_number);
  return encode_frame(MSG_ATTITUDE_REPORT, payload);
}

Bytes encode_end_ping_info(const EndPingInfo & info)
{
  Bytes payload;
  Writer w(payload);
  w.u32(0);  // reserved
  w.f32(info.range_start_m);
  w.f32(info.range_end_m);
  w.f32(info.up_x);
  w.f32(info.up_y);
  w.f32(info.up_z);
  w.u32(info.ping_number);
  w.f32(info.water_degc);
  w.f32(info.water_bar);
  w.f32(0.0F);  // heave
  w.zeros(3 * 4);  // vec3 magnetometer
  w.f32(info.ping_hz_realized);
  w.i32(info.gain_index);
  w.u16(info.pulse_usec);
  w.u16(info.n_range_bins);
  w.u16(info.samples_per_range_bin);
  w.u8(info.device_number);
  w.u8(0);
  w.u32(info.pwr_up_msec);
  w.u64(info.utc_msec);
  return encode_frame(MSG_END_PING_INFO, payload);
}

Bytes encode_set_ping_parameters(const PingParameters & params)
{
  if (params.gain_index < -1 || params.gain_index > 10) {
    throw PingProtocolError(
            "gain_index " + std::to_string(params.gain_index) +
            " out of range: -1 for auto, or 0..10");
  }
  if (params.n_range_steps < 200 || params.n_range_steps > 1000) {
    throw PingProtocolError(
            "n_range_steps " + std::to_string(params.n_range_steps) +
            " out of range 200..1000");
  }
  Bytes payload;
  Writer w(payload);
  w.f32(params.start_m);
  w.f32(params.end_m);
  w.f32(params.speed_of_sound);
  w.i16(params.gain_index);
  w.i16(params.msec_per_ping);
  w.u16(0);  // reserved
  w.u8(0);   // diagnostic
  w.u8(params.ping_enable ? 1 : 0);
  w.u8(params.enable_channel_data ? 1 : 0);
  w.u8(0);   // raw
  w.u8(0);   // reserved
  w.u8(params.enable_atof_data ? 1 : 0);
  w.i32(params.target_ping_hz);
  w.u16(params.n_range_steps);
  w.u16(0);  // reserved
  w.f32(params.pulse_len_steps);
  return encode_frame(MSG_OS3D_SET_PING_PARAMETERS, payload);
}

// -- decoding ----------------------------------------------------------------

PointSet decode_point_set(const Bytes & payload)
{
  if (payload.size() < POINT_SET_HEADER_SIZE) {
    throw PingProtocolError(
            "point set payload of " + std::to_string(payload.size()) +
            " bytes is shorter than its " + std::to_string(POINT_SET_HEADER_SIZE) +
            "-byte header");
  }
  Reader r(payload, 0);
  PointSet ps;
  ps.ping_number = r.u32();
  ps.speed_of_sound = r.f32();
  const std::uint16_t declared = r.u16();
  r.skip(2 + 4);
  ps.utc_msec = r.u64();
  ps.pwr_up_msec = r.u32();
  ps.version = r.u8();
  ps.device_number = r.u8();
  r.skip(2);
  ps.pwr_threshold_high = r.f32();
  ps.pwr_threshold_med = r.f32();
  ps.pwr_threshold_low = r.f32();

  const std::size_t available = (payload.size() - POINT_SET_HEADER_SIZE) / POINT_SIZE;
  ps.length_mismatch = available != declared;
  const std::size_t count = std::min<std::size_t>(declared, available);

  ps.points.reserve(count);
  for (std::size_t i = 0; i < count; ++i) {
    Reader pr(payload, POINT_SET_HEADER_SIZE + i * POINT_SIZE);
    Point p;
    p.angle_rad = pr.f32();
    p.tof_s = pr.f32();
    p.power = pr.f32();
    p.pt_type = pr.u8();
    ps.points.push_back(p);
  }
  return ps;
}

AttitudeReport decode_attitude_report(const Bytes & payload)
{
  if (payload.size() < ATTITUDE_SIZE) {
    throw PingProtocolError("attitude report payload too short");
  }
  Reader r(payload, 0);
  AttitudeReport att;
  att.up_x = r.f32();
  att.up_y = r.f32();
  att.up_z = r.f32();
  r.skip(3 * 4);
  att.utc_msec = r.u64();
  att.pwr_up_msec = r.u32();
  att.channel_number = r.u8();
  return att;
}

EndPingInfo decode_end_ping_info(const Bytes & payload)
{
  if (payload.size() < END_PING_INFO_SIZE) {
    throw PingProtocolError("end ping info payload too short");
  }
  Reader r(payload, 0);
  EndPingInfo info;
  r.skip(4);
  info.range_start_m = r.f32();
  info.range_end_m = r.f32();
  info.up_x = r.f32();
  info.up_y = r.f32();
  info.up_z = r.f32();
  info.ping_number = r.u32();
  info.water_degc = r.f32();
  info.water_bar = r.f32();
  r.skip(4 + 3 * 4);  // heave, magnetometer
  info.ping_hz_realized = r.f32();
  info.gain_index = r.i32();
  info.pulse_usec = r.u16();
  info.n_range_bins = r.u16();
  info.samples_per_range_bin = r.u16();
  info.device_number = r.u8();
  r.skip(1);
  info.pwr_up_msec = r.u32();
  info.utc_msec = r.u64();
  return info;
}

PingParameters decode_set_ping_parameters(const Bytes & payload)
{
  if (payload.size() < SET_PING_PARAMETERS_SIZE) {
    throw PingProtocolError("set ping parameters payload too short");
  }
  Reader r(payload, 0);
  PingParameters p;
  p.start_m = r.f32();
  p.end_m = r.f32();
  p.speed_of_sound = r.f32();
  p.gain_index = r.i16();
  p.msec_per_ping = r.i16();
  r.skip(2 + 1);  // reserved, diagnostic
  p.ping_enable = r.u8() != 0;
  p.enable_channel_data = r.u8() != 0;
  r.skip(1 + 1);  // raw, reserved
  p.enable_atof_data = r.u8() != 0;
  p.target_ping_hz = r.i32();
  p.n_range_steps = r.u16();
  r.skip(2);
  p.pulse_len_steps = r.f32();
  return p;
}

Message decode_payload(const Frame & frame)
{
  switch (frame.message_id) {
    case MSG_OS3D_POINT_SET: return decode_point_set(frame.payload);
    case MSG_ATTITUDE_REPORT: return decode_attitude_report(frame.payload);
    case MSG_END_PING_INFO: return decode_end_ping_info(frame.payload);
    default: return std::monostate{};
  }
}

}  // namespace omniscan_bridge::pp
