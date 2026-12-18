// Parser robustness: partial frames, corruption, truncation, reordering — the
// cases a real link produces and a bench test never does. Ported from
// test_parser.py.

#include <gtest/gtest.h>

#include <variant>

#include "omniscan_bridge/core/parser.hpp"
#include "omniscan_bridge/core/ping_protocol.hpp"
#include "test_util.hpp"

namespace pp = omniscan_bridge::pp;
using omniscan_bridge::PingParser;
using omniscan_bridge::test::concat;
using omniscan_bridge::test::payload_of;

namespace
{

pp::Bytes point_set(std::uint32_t ping_number, int n_points = 8)
{
  pp::PointSet ps;
  ps.ping_number = ping_number;
  ps.speed_of_sound = 1500.0F;
  ps.utc_msec = 1700000000000ULL + ping_number * 200ULL;
  for (int i = 0; i < n_points; ++i) {
    ps.points.push_back({i * 0.01F, 0.02F + i * 1e-4F, 0.5F, 1});
  }
  return pp::encode_point_set(ps);
}

pp::Bytes stream_of(std::uint32_t first, std::uint32_t last)
{
  pp::Bytes out;
  for (std::uint32_t i = first; i <= last; ++i) {
    const auto f = point_set(i);
    out.insert(out.end(), f.begin(), f.end());
  }
  return out;
}

std::uint32_t ping_of(PingParser & parser, const pp::Frame & frame)
{
  return std::get<pp::PointSet>(parser.decode(frame)).ping_number;
}

void decode_all(PingParser & parser, const pp::Bytes & stream)
{
  for (const auto & f : parser.feed(stream)) {
    parser.decode(f);
  }
}

}  // namespace

TEST(Parser, ParsesACleanStream)
{
  PingParser parser;
  const auto frames = parser.feed(stream_of(1, 5));
  ASSERT_EQ(frames.size(), 5U);
  for (const auto & f : frames) {
    EXPECT_EQ(f.message_id, pp::MSG_OS3D_POINT_SET);
  }
  EXPECT_EQ(parser.stats().bytes_discarded, 0U);
  EXPECT_EQ(parser.stats().checksum_errors, 0U);
}

TEST(Parser, AFrameSplitAcrossReadsIsReassembled)
{
  PingParser parser;
  const auto stream = point_set(1);
  for (std::size_t i = 0; i + 1 < stream.size(); ++i) {
    ASSERT_TRUE(parser.feed(&stream[i], 1).empty());
  }
  EXPECT_EQ(parser.feed(&stream.back(), 1).size(), 1U);
}

TEST(Parser, AStartMarkerSplitAcrossReadsSurvives)
{
  // 'B' at the end of one read and 'R' at the start of the next.
  PingParser parser;
  const auto stream = point_set(1);
  EXPECT_TRUE(parser.feed(stream.data(), 1).empty());
  EXPECT_EQ(parser.feed(stream.data() + 1, stream.size() - 1).size(), 1U);
}

TEST(Parser, LeadingRubbishIsDiscardedAndCounted)
{
  PingParser parser;
  const std::string rubbish = std::string("\x00\xff garbage ", 11);
  const pp::Bytes junk(rubbish.begin(), rubbish.end());
  EXPECT_EQ(parser.feed(concat({junk, point_set(1)})).size(), 1U);
  EXPECT_EQ(parser.stats().bytes_discarded, junk.size());
}

TEST(Parser, ACorruptFrameIsRejectedAndTheNextOneStillParses)
{
  // The single most important property: one bad frame must not desynchronise
  // the stream for good.
  PingParser parser;
  auto bad = point_set(2);
  bad[20] ^= 0xFF;  // corrupt a payload byte
  const auto frames = parser.feed(concat({point_set(1), bad, point_set(3)}));

  EXPECT_EQ(parser.stats().checksum_errors, 1U);
  ASSERT_EQ(frames.size(), 2U);
  EXPECT_EQ(ping_of(parser, frames[0]), 1U);
  EXPECT_EQ(ping_of(parser, frames[1]), 3U);
}

TEST(Parser, BytesLostFromTheMiddleOfTheStreamAreSurvived)
{
  PingParser parser;
  auto stream = stream_of(1, 5);
  stream.erase(stream.begin() + 200, stream.begin() + 290);  // a dropped segment
  const auto frames = parser.feed(stream);
  EXPECT_GE(frames.size(), 3U) << "must resynchronise, not give up";
  EXPECT_GT(parser.stats().bytes_discarded, 0U) << "the loss must be visible, not silent";
}

TEST(Parser, AnAbsurdLengthFieldDoesNotWedgeTheParser)
{
  PingParser parser;
  auto bogus = point_set(1);
  bogus[2] = 65000 & 0xFF;  // claim a huge payload
  bogus[3] = 65000 >> 8;
  const auto frames = parser.feed(concat({bogus, point_set(2)}));
  ASSERT_EQ(frames.size(), 1U);
  EXPECT_EQ(ping_of(parser, frames[0]), 2U);
}

TEST(Parser, TheBufferIsBounded)
{
  PingParser parser;
  const pp::Bytes zeros(PingParser::MAX_BUFFER + 10000, 0);
  parser.feed(zeros);
  EXPECT_LE(parser.buffered(), PingParser::MAX_BUFFER);
}

TEST(Parser, NoLossReportedOnACleanSequence)
{
  PingParser parser;
  decode_all(parser, stream_of(1, 20));
  EXPECT_EQ(parser.stats().pings_seen, 20U);
  EXPECT_EQ(parser.stats().pings_missing, 0U);
  EXPECT_EQ(parser.stats().packet_loss_ratio(), 0.0);
}

TEST(Parser, AGapInPingNumbersIsMeasuredAsLoss)
{
  // The sonar increments ping_number whether or not the packet reaches us, so
  // a gap is evidence, not a guess.
  PingParser parser;
  decode_all(parser, concat({point_set(1), point_set(2), point_set(6), point_set(7)}));
  EXPECT_EQ(parser.stats().pings_missing, 3U);  // 3, 4, 5
  EXPECT_EQ(parser.stats().pings_seen, 4U);
  EXPECT_NEAR(parser.stats().packet_loss_ratio(), 3.0 / 7.0, 1e-12);
}

TEST(Parser, ALatePingIsRecognisedAsLateNotAsNew)
{
  PingParser parser;
  decode_all(parser, concat({point_set(1), point_set(3), point_set(2), point_set(4)}));
  EXPECT_EQ(parser.stats().pings_out_of_order, 1U);
  EXPECT_EQ(parser.stats().pings_missing, 0U) << "the gap was filled, not still missing";
}

TEST(Parser, ADuplicatePingIsNotDoubleCounted)
{
  PingParser parser;
  decode_all(parser, concat({point_set(1), point_set(2), point_set(2)}));
  EXPECT_EQ(parser.stats().pings_seen, 2U);
  EXPECT_EQ(parser.stats().pings_out_of_order, 1U);
}

TEST(Parser, ASonarRestartIsNotReportedAsMassivePacketLoss)
{
  PingParser parser;
  decode_all(parser, stream_of(5000, 5004));
  decode_all(parser, concat({point_set(1), point_set(2)}));
  EXPECT_EQ(parser.stats().pings_missing, 0U);
  EXPECT_EQ(parser.stats().packet_loss_ratio(), 0.0);
}

TEST(Parser, ResetClearsStreamStateButKeepsTheTally)
{
  PingParser parser;
  decode_all(parser, concat({point_set(1), point_set(2)}));
  const std::string half = "half a frame \x42\x52";
  parser.feed(pp::Bytes(half.begin(), half.end()));
  parser.reset();
  EXPECT_EQ(parser.buffered(), 0U);
  EXPECT_EQ(parser.stats().pings_seen, 2U);  // cumulative counters survive
}

TEST(Parser, LengthMismatchesAreCountedSeparatelyFromCorruption)
{
  // A persistent mismatch means our layout assumption is wrong (Q8), not that
  // the sonar is faulty. Conflating the two would send someone hunting a cable.
  PingParser parser;
  pp::PointSet ps;
  ps.ping_number = 1;
  ps.speed_of_sound = 1500.0F;
  ps.points.assign(4, {0.0F, 0.01F, 1.0F, 1});
  auto payload = payload_of(pp::encode_point_set(ps));
  payload[8] = 99;
  payload[9] = 0;
  decode_all(parser, pp::encode_frame(pp::MSG_OS3D_POINT_SET, payload));
  EXPECT_EQ(parser.stats().length_mismatches, 1U);
  EXPECT_EQ(parser.stats().checksum_errors, 0U);
}

TEST(Parser, APlausibleButWrongLengthStallsOnlyBriefly)
{
  // A corrupt length inside the plausible range cannot be caught by a bound.
  // It must time out instead of holding the stream forever.
  PingParser parser(200, omniscan_bridge::DEFAULT_MAX_PAYLOAD_LENGTH, 1.0);
  auto bogus = point_set(1);
  bogus[2] = 20000 & 0xFF;
  bogus[3] = 20000 >> 8;

  EXPECT_TRUE(parser.feed(bogus, 100.0).empty());
  EXPECT_TRUE(parser.feed(pp::Bytes{}, 100.5).empty());  // still within the timeout
  const auto frames = parser.feed(point_set(2), 102.0);
  ASSERT_EQ(frames.size(), 1U);
  EXPECT_EQ(ping_of(parser, frames[0]), 2U);
}

TEST(Parser, ASlowLinkDeliveringARealFrameIsNotMistakenForAStall)
{
  PingParser parser(200, omniscan_bridge::DEFAULT_MAX_PAYLOAD_LENGTH, 1.0);
  const auto stream = point_set(1);
  EXPECT_TRUE(parser.feed(stream.data(), 20, 100.0).empty());
  EXPECT_EQ(parser.feed(stream.data() + 20, stream.size() - 20, 100.4).size(), 1U);
}

TEST(Parser, ATooShortPayloadIsADecodeErrorNotACrash)
{
  PingParser parser;
  const auto frames = parser.feed(pp::encode_frame(pp::MSG_OS3D_POINT_SET, {1, 2, 3}));
  ASSERT_EQ(frames.size(), 1U);
  EXPECT_TRUE(std::holds_alternative<std::monostate>(parser.decode(frames[0])));
  EXPECT_EQ(parser.stats().decode_errors, 1U);
}
