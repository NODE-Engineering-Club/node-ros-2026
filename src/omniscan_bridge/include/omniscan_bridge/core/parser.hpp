// Incremental, resynchronising Ping Protocol parser.
//
// Separate from ping_protocol, which only knows how to turn bytes into
// messages and back. This knows how to survive a real link:
//
// * **partial frames** — a frame split across two reads is held until complete;
// * **corruption** — a bad checksum discards that frame and resynchronises on
//   the next plausible start marker, rather than desynchronising for good;
// * **truncation** — bytes lost from the middle of the stream are counted, so a
//   framing problem shows up as a number in the sonar health panel instead of
//   as a mysterious absence of data;
// * **gaps and reordering** — ping numbers are tracked, so packet loss is
//   measured rather than guessed, and a late ping is not mistaken for a new one.
//
// Nothing here blocks and nothing grows without bound. `feed()` is pure: give
// it bytes, get back frames. The socket lives elsewhere.

#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <utility>
#include <vector>

#include "omniscan_bridge/core/ping_protocol.hpp"

namespace omniscan_bridge
{

/// Largest payload we will ever wait for. The protocol permits 65535, but the
/// largest frame this device sends is a point set: 80 bytes of header plus 16
/// per point. Anything past 40 KB is a corrupt length field, not a frame, and
/// bounding it means it resynchronises immediately instead of stalling.
constexpr std::size_t DEFAULT_MAX_PAYLOAD_LENGTH = 40000;

/// A real frame completes within milliseconds. One incomplete for longer than
/// this had a corrupt length inside the plausible range, and we resynchronise
/// rather than wait for bytes that will never come.
constexpr double DEFAULT_STALL_TIMEOUT_S = 2.0;

/// Everything the sonar health panel needs to explain what it is seeing.
struct ParserStats
{
  std::uint64_t frames_parsed = 0;
  std::uint64_t point_sets = 0;
  std::uint64_t checksum_errors = 0;
  /// Bytes thrown away while hunting for a valid frame. Non-zero means the
  /// stream is being damaged somewhere; it is never normal.
  std::uint64_t bytes_discarded = 0;
  /// Frames whose declared point count disagreed with the payload length. A
  /// persistent non-zero value means our layout assumption is wrong — see
  /// docs/open_questions.md Q8 — not that the sonar is faulty.
  std::uint64_t length_mismatches = 0;
  std::uint64_t pings_seen = 0;
  std::uint64_t pings_missing = 0;
  std::uint64_t pings_out_of_order = 0;
  std::uint64_t decode_errors = 0;

  /// Fraction of expected pings that never arrived, 0..1.
  double packet_loss_ratio() const;
};

class PingParser
{
public:
  /// Never buffer more than this while waiting for a frame to complete. A
  /// corrupt length field must not be able to make us hold megabytes.
  static constexpr std::size_t MAX_BUFFER = 4U * 1024U * 1024U;

  explicit PingParser(
    std::size_t loss_window = 200,
    std::size_t max_payload_length = DEFAULT_MAX_PAYLOAD_LENGTH,
    double stall_timeout_s = DEFAULT_STALL_TIMEOUT_S);

  /// Consume bytes, return every complete, checksum-valid frame in them.
  /// `now_s` is a monotonic time in seconds, injectable so the stall guard can
  /// be tested without sleeping; it defaults to the steady clock.
  std::vector<pp::Frame> feed(
    const std::uint8_t * data, std::size_t size,
    std::optional<double> now_s = std::nullopt);
  std::vector<pp::Frame> feed(
    const pp::Bytes & data, std::optional<double> now_s = std::nullopt);

  /// Decode a frame's payload, updating statistics. Returns monostate for
  /// message types we do not consume, and for payloads that fail to decode
  /// (counted in `decode_errors`).
  pp::Message decode(const pp::Frame & frame);

  /// Framing and decoding in one call.
  std::vector<std::pair<pp::Frame, pp::Message>> feed_and_decode(const pp::Bytes & data);

  /// Called on reconnection. Keeps cumulative counters, drops stream state.
  void reset();

  const ParserStats & stats() const {return stats_;}
  /// Bytes currently held waiting for a frame to complete.
  std::size_t buffered() const {return buf_.size() - head_;}

private:
  std::optional<pp::Frame> next_frame();
  void resync();
  void consume(std::size_t n);
  void account_ping(std::uint32_t ping_number);
  void reset_sequence(std::uint32_t ping_number);
  void remember(std::uint32_t ping_number);

  // The unconsumed bytes are buf_[head_..]. Consuming advances head_ and the
  // vector is compacted occasionally, so dropping a frame from the front is
  // not a copy of everything behind it.
  std::vector<std::uint8_t> buf_;
  std::size_t head_ = 0;

  double now_ = 0.0;
  std::size_t max_payload_length_;
  double stall_timeout_s_;
  /// When the frame at the head of the buffer was first seen incomplete.
  std::optional<double> pending_since_;

  ParserStats stats_;
  std::optional<std::uint32_t> last_ping_number_;
  /// Recent ping numbers, so a ping arriving late is recognised as late
  /// rather than counted as a fresh one.
  std::deque<std::uint32_t> recent_pings_;
  std::size_t loss_window_;
};

}  // namespace omniscan_bridge
