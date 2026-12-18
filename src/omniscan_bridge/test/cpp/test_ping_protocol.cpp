// The wire codec: framing, checksums, and every message we encode or decode.
// Ported from test_ping_protocol.py, plus the one thing only this side can
// check: that the C++ codec writes and reads the very bytes the Python does.

#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "omniscan_bridge/core/ping_protocol.hpp"
#include "test_util.hpp"

namespace pp = omniscan_bridge::pp;
using omniscan_bridge::test::from_hex;
using omniscan_bridge::test::payload_of;

namespace
{
double deg(double rad) {return rad * 180.0 / 3.14159265358979323846;}
double rad(double d) {return d * 3.14159265358979323846 / 180.0;}
}  // namespace

// -- the same bytes as the Python --------------------------------------------
//
// Each frame below was produced by `omniscan_bridge.core.ping_protocol` (the
// Python encoder) from the same values. mission_recorder, asket_sim and the
// SonarView merge still use that encoder, so if these ever differ one side has
// changed a layout and the other has not.

TEST(SameBytesAsPython, PointSet)
{
  pp::PointSet ps;
  ps.ping_number = 42;
  ps.speed_of_sound = 1503.5F;
  ps.utc_msec = 1700000000123ULL;
  ps.points = {{-0.5F, 0.021F, 0.9F, 1}, {0.0F, 0.0F, 0.0F, 0}};
  ps.pwr_threshold_high = 0.9F;
  ps.device_number = 1;
  EXPECT_EQ(
    pp::encode_point_set(ps),
    from_hex(
      "42527000200c00002a00000000f0bb4402000000000000007b68e5cf8b0100000000000001010000"
      "6666663f00000000000000000000000000000000000000000000000000000000000000000000000000"
      "00000000000000000000bf3108ac3c6666663f0100000000000000000000000000000000000000330b"));
}

TEST(SameBytesAsPython, AttitudeReport)
{
  pp::AttitudeReport att;
  att.up_x = 0.1F;
  att.up_y = 0.2F;
  att.up_z = 0.97F;
  att.utc_msec = 1700000000000ULL;
  att.pwr_up_msec = 5;
  att.channel_number = 2;
  EXPECT_EQ(
    pp::encode_attitude_report(att),
    from_hex(
      "42522500f8010000cdcccc3dcdcc4c3eec51783f0000000000000000000000000068e5cf8b01000005"
      "000000021a0b"));
}

TEST(SameBytesAsPython, EndPingInfo)
{
  pp::EndPingInfo info;
  info.ping_number = 7;
  info.ping_hz_realized = 4.2F;
  info.range_end_m = 27.5F;
  info.gain_index = 3;
  info.utc_msec = 1700000000000ULL;
  info.n_range_bins = 400;
  info.samples_per_range_bin = 4;
  info.pulse_usec = 50;
  info.device_number = 1;
  info.pwr_up_msec = 9;
  EXPECT_EQ(
    pp::encode_end_ping_info(info),
    from_hex(
      "42525000c20b000000000000000000000000dc4100000000000000000000803f0700000000007ac400"
      "007ac40000000000000000000000000000000066668640030000003200900104000100090000000068"
      "e5cf8b0100001e0b"));
}

TEST(SameBytesAsPython, SetPingParameters)
{
  auto params = pp::PingParameters::from_rate(5.0);
  params.end_m = 30.0F;
  params.gain_index = 4;
  EXPECT_EQ(
    pp::encode_set_ping_parameters(params),
    from_hex(
      "42522400d00b0000000000000000f0410080bb440400c8000000000100000001d0dd0600900100000000"
      "c03f5408"));
}

TEST(SameBytesAsPython, DecodesWhatPythonEncoded)
{
  const auto frame = from_hex(
    "42525000c20b000000000000000000000000dc4100000000000000000000803f0700000000007ac400"
    "007ac40000000000000000000000000000000066668640030000003200900104000100090000000068"
    "e5cf8b0100001e0b");
  const auto info = pp::decode_end_ping_info(payload_of(frame));
  EXPECT_EQ(info.ping_number, 7U);
  EXPECT_NEAR(info.ping_hz_realized, 4.2, 1e-5);
  EXPECT_FLOAT_EQ(info.range_end_m, 27.5F);
  EXPECT_EQ(info.gain_index, 3);
  EXPECT_EQ(info.utc_msec, 1700000000000ULL);
  EXPECT_EQ(info.pulse_usec, 50);
  EXPECT_EQ(info.pwr_up_msec, 9U);
}

TEST(SameBytesAsPython, PeriodRoundsHalfToEvenAndClamps)
{
  // Python's round(): 2.5 ms becomes 2, not 3.
  EXPECT_EQ(pp::PingParameters::from_rate(400.0).msec_per_ping, 2);
  EXPECT_EQ(pp::PingParameters::from_rate(0.0).msec_per_ping, 1000);
  EXPECT_EQ(pp::PingParameters::from_rate(1e-9).msec_per_ping, 32767);
  EXPECT_EQ(pp::PingParameters::from_rate(3.0).msec_per_ping, 333);
}

// -- ported from test_ping_protocol.py -----------------------------------------

TEST(PingProtocol, FrameLayoutIsWhatTheHeaderSays)
{
  const auto frame = pp::encode_frame(pp::MSG_ATTITUDE_REPORT, {1, 2, 3, 4});
  EXPECT_EQ(frame[0], 'B');
  EXPECT_EQ(frame[1], 'R');
  EXPECT_EQ(frame[2] | (frame[3] << 8), 4);    // payload length
  EXPECT_EQ(frame[4] | (frame[5] << 8), 504);  // message id
  EXPECT_EQ(frame.size(), pp::HEADER_SIZE + 4 + pp::CHECKSUM_SIZE);
}

TEST(PingProtocol, ChecksumCoversEverythingBeforeItself)
{
  const auto frame = pp::encode_frame(pp::MSG_ATTITUDE_REPORT, {0xde, 0xad, 0xbe, 0xef});
  const std::size_t body = frame.size() - 2;
  const int declared = frame[body] | (frame[body + 1] << 8);
  unsigned sum = 0;
  for (std::size_t i = 0; i < body; ++i) {
    sum += frame[i];
  }
  EXPECT_EQ(declared, static_cast<int>(sum & 0xFFFFU));
  EXPECT_EQ(declared, pp::checksum(frame.data(), body));
}

TEST(PingProtocol, PointSetRoundTrip)
{
  pp::PointSet original;
  original.ping_number = 42;
  original.speed_of_sound = 1503.5F;
  original.utc_msec = 1700000000123ULL;
  original.points = {{-0.5F, 0.021F, 0.9F, 1}, {0.0F, 0.0F, 0.0F, 0}, {0.5F, 0.03F, 0.4F, 1}};
  const auto decoded = pp::decode_point_set(payload_of(pp::encode_point_set(original)));

  EXPECT_EQ(decoded.ping_number, 42U);
  EXPECT_EQ(decoded.utc_msec, 1700000000123ULL);
  EXPECT_NEAR(decoded.speed_of_sound, 1503.5, 1e-2);
  EXPECT_FALSE(decoded.length_mismatch);
  ASSERT_EQ(decoded.points.size(), 3U);
  EXPECT_NEAR(decoded.points[0].angle_rad, -0.5, 1e-6);
  EXPECT_EQ(decoded.points[1].pt_type, 0);
}

TEST(PingProtocol, DeclaredCountDisagreeingWithPayloadIsFlaggedNotTrusted)
{
  // A wrong layout assumption must fail loudly, not produce a plausible cloud
  // of nonsense.
  pp::PointSet ps;
  ps.ping_number = 1;
  ps.speed_of_sound = 1500.0F;
  ps.points.assign(4, {0.0F, 0.01F, 1.0F, 1});
  auto payload = payload_of(pp::encode_point_set(ps));
  payload[8] = 99;  // num_points is a u16 at offset 8
  payload[9] = 0;

  const auto decoded = pp::decode_point_set(payload);
  EXPECT_TRUE(decoded.length_mismatch);
  EXPECT_EQ(decoded.points.size(), 4U) << "the points that are there are still usable";
}

TEST(PingProtocol, ThePointSetHeaderIsEightyBytes)
{
  pp::PointSet ps;
  ps.points.assign(3, {0.0F, 0.01F, 1.0F, 1});
  EXPECT_EQ(
    pp::encode_point_set(ps).size(), pp::HEADER_SIZE + 80 + 3 * 16 + pp::CHECKSUM_SIZE);
}

TEST(PingProtocol, PointTypesAreClassificationsNotAPresenceFlag)
{
  // 0 is unclassified, not "no return"; 2 is water column. Only bottom points
  // belong in the bathymetry — a fish is not seabed.
  pp::PointSet ps;
  ps.points = {
    {0.0F, 0.01F, 1.0F, pp::PT_TYPE_UNCLASSIFIED},
    {0.1F, 0.02F, 1.0F, pp::PT_TYPE_BOTTOM},
    {0.2F, 0.03F, 1.0F, pp::PT_TYPE_WATER_COLUMN},
  };
  const auto decoded = pp::decode_point_set(payload_of(pp::encode_point_set(ps)));
  EXPECT_EQ(decoded.points.size(), 3U);
  EXPECT_EQ(decoded.bottom_count(), 1U);
}

TEST(PingProtocol, SpeedOfSoundAndPowerThresholdsSurviveTheRoundTrip)
{
  pp::PointSet ps;
  ps.ping_number = 9;
  ps.speed_of_sound = 1503.5F;
  ps.utc_msec = 1700000000000ULL;
  ps.points = {{0.0F, 0.01F, 1.0F, 1}};
  ps.pwr_threshold_high = 0.9F;
  ps.pwr_threshold_med = 0.5F;
  ps.pwr_threshold_low = 0.2F;
  ps.device_number = 1;
  const auto decoded = pp::decode_point_set(payload_of(pp::encode_point_set(ps)));
  EXPECT_NEAR(decoded.speed_of_sound, 1503.5, 1e-2);
  EXPECT_NEAR(decoded.pwr_threshold_high, 0.9, 1e-6);
  EXPECT_NEAR(decoded.pwr_threshold_low, 0.2, 1e-6);
  EXPECT_EQ(decoded.device_number, 1);
}

TEST(PingProtocol, ShortPayloadThrowsRatherThanGuessing)
{
  EXPECT_THROW(pp::decode_point_set({0, 1, 2}), pp::PingProtocolError);
  EXPECT_THROW(pp::decode_attitude_report({0, 1, 2}), pp::PingProtocolError);
  EXPECT_THROW(pp::decode_end_ping_info({0, 1, 2}), pp::PingProtocolError);
}

TEST(PingProtocol, AttitudeIsAnUpVectorAndAnglesComeOutOfIt)
{
  auto round_trip = [](float x, float y, float z) {
      pp::AttitudeReport a;
      a.up_x = x;
      a.up_y = y;
      a.up_z = z;
      return pp::decode_attitude_report(payload_of(pp::encode_attitude_report(a)));
    };
  const auto level = round_trip(0.0F, 0.0F, 1.0F);
  EXPECT_NEAR(level.roll_deg(), 0.0, 1e-9);
  EXPECT_NEAR(level.pitch_deg(), 0.0, 1e-9);

  // up_y = sin(10 deg) is a 10 degree roll, port up.
  const auto rolled = round_trip(
    0.0F, static_cast<float>(std::sin(rad(10))), static_cast<float>(std::cos(rad(10))));
  EXPECT_NEAR(rolled.roll_deg(), 10.0, 1e-4);
  EXPECT_NEAR(rolled.pitch_deg(), 0.0, 1e-4);

  // up_x = -sin(10 deg) is 10 degrees nose-up.
  const auto pitched = round_trip(
    static_cast<float>(-std::sin(rad(10))), 0.0F, static_cast<float>(std::cos(rad(10))));
  EXPECT_NEAR(pitched.pitch_deg(), 10.0, 1e-4);
  EXPECT_NEAR(pitched.roll_deg(), 0.0, 1e-4);
  (void)deg;
}

TEST(PingProtocol, EndPingInfoCarriesTheRateTheDeviceAchieved)
{
  pp::EndPingInfo in;
  in.ping_number = 7;
  in.ping_hz_realized = 4.2F;
  in.range_end_m = 27.5F;
  in.gain_index = 3;
  in.utc_msec = 1700000000000ULL;
  in.n_range_bins = 400;
  in.samples_per_range_bin = 4;
  const auto info = pp::decode_end_ping_info(payload_of(pp::encode_end_ping_info(in)));
  EXPECT_EQ(info.ping_number, 7U);
  EXPECT_NEAR(info.ping_hz_realized, 4.2, 1e-5);
  EXPECT_FLOAT_EQ(info.range_end_m, 27.5F);
  EXPECT_EQ(info.gain_index, 3);
  EXPECT_EQ(info.utc_msec, 1700000000000ULL);
  EXPECT_FALSE(info.has_water_temperature());  // -1000 means "no sensor"
}

TEST(PingProtocol, PingParametersCarryAPeriodNotARate)
{
  auto params = pp::PingParameters::from_rate(5.0);
  params.end_m = 30.0F;
  EXPECT_EQ(params.msec_per_ping, 200);
  EXPECT_NEAR(params.ping_rate_hz(), 5.0, 1e-9);

  const auto decoded = pp::decode_set_ping_parameters(
    payload_of(pp::encode_set_ping_parameters(params)));
  EXPECT_EQ(decoded.msec_per_ping, 200);
  EXPECT_FLOAT_EQ(decoded.end_m, 30.0F);
}

TEST(PingProtocol, AtofDataIsEnabledByDefault)
{
  // Without it the sonar produces no angle/time-of-flight points at all.
  const auto decoded = pp::decode_set_ping_parameters(
    payload_of(pp::encode_set_ping_parameters(pp::PingParameters{})));
  EXPECT_TRUE(decoded.enable_atof_data);
}

TEST(PingProtocol, PingingIsStoppedWithAFlagNotAZeroRate)
{
  pp::PingParameters params;
  params.ping_enable = false;
  const auto stopped = pp::decode_set_ping_parameters(
    payload_of(pp::encode_set_ping_parameters(params)));
  EXPECT_FALSE(stopped.ping_enable);
  EXPECT_GT(stopped.msec_per_ping, 0) << "the rate is not how you stop it";
}

TEST(PingProtocol, AutoGainIsMinusOneAndOutOfRangeGainIsRejected)
{
  EXPECT_EQ(pp::PingParameters{}.gain_index, -1);  // Cerulean's recommendation
  pp::PingParameters params;
  params.gain_index = 11;
  EXPECT_THROW(pp::encode_set_ping_parameters(params), pp::PingProtocolError);
  params.gain_index = -2;
  EXPECT_THROW(pp::encode_set_ping_parameters(params), pp::PingProtocolError);
}

TEST(PingProtocol, RangeStepsOutsideTheDocumentedBoundsAreRejected)
{
  pp::PingParameters params;
  params.n_range_steps = 100;
  EXPECT_THROW(pp::encode_set_ping_parameters(params), pp::PingProtocolError);
  params.n_range_steps = 1001;
  EXPECT_THROW(pp::encode_set_ping_parameters(params), pp::PingProtocolError);
}

TEST(PingProtocol, UnknownMessageIdsDecodeToNothingRatherThanThrowing)
{
  // The device sends more than we consume. That is not an error.
  pp::Frame frame;
  frame.message_id = 9999;
  frame.payload.assign(8, 0);
  EXPECT_TRUE(std::holds_alternative<std::monostate>(pp::decode_payload(frame)));
}
