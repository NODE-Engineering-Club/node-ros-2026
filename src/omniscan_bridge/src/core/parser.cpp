#include "omniscan_bridge/core/parser.hpp"

#include <algorithm>
#include <chrono>
#include <iterator>

namespace omniscan_bridge
{

namespace
{

double steady_now_s()
{
  using std::chrono::duration;
  using std::chrono::steady_clock;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

}  // namespace

double ParserStats::packet_loss_ratio() const
{
  const std::uint64_t expected = pings_seen + pings_missing;
  return expected != 0 ? static_cast<double>(pings_missing) / static_cast<double>(expected) : 0.0;
}

PingParser::PingParser(
  std::size_t loss_window, std::size_t max_payload_length, double stall_timeout_s)
: max_payload_length_(max_payload_length),
  stall_timeout_s_(stall_timeout_s),
  loss_window_(loss_window)
{
}

// -- framing -------------------------------------------------------------------

std::vector<pp::Frame> PingParser::feed(const pp::Bytes & data, std::optional<double> now_s)
{
  return feed(data.data(), data.size(), now_s);
}

std::vector<pp::Frame> PingParser::feed(
  const std::uint8_t * data, std::size_t size, std::optional<double> now_s)
{
  now_ = now_s ? *now_s : steady_now_s();
  buf_.insert(buf_.end(), data, data + size);
  if (buffered() > MAX_BUFFER) {
    // Keep the tail: the newest bytes are the ones most likely to contain a
    // recoverable frame boundary.
    const std::size_t dropped = buffered() - MAX_BUFFER;
    consume(dropped);
    stats_.bytes_discarded += dropped;
  }

  std::vector<pp::Frame> frames;
  while (auto frame = next_frame()) {
    frames.push_back(std::move(*frame));
  }
  return frames;
}

void PingParser::consume(std::size_t n)
{
  head_ += std::min(n, buffered());
  if (head_ == buf_.size()) {
    buf_.clear();
    head_ = 0;
  } else if (head_ > 64U * 1024U && head_ * 2 > buf_.size()) {
    buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(head_));
    head_ = 0;
  }
}

std::optional<pp::Frame> PingParser::next_frame()
{
  while (true) {
    const auto begin = buf_.begin() + static_cast<std::ptrdiff_t>(head_);
    const auto end = buf_.end();
    static constexpr std::uint8_t marker[] = {pp::START_BYTE_1, pp::START_BYTE_2};
    const auto found = std::search(begin, end, std::begin(marker), std::end(marker));

    if (found == end) {
      // No marker at all. Keep the last byte: it might be the 'B' of a marker
      // split across this read and the next.
      const std::size_t size = buffered();
      const std::size_t keep = (size > 0 && buf_.back() == pp::START_BYTE_1) ? 1 : 0;
      const std::size_t discarded = size - keep;
      if (discarded > 0) {
        stats_.bytes_discarded += discarded;
        consume(discarded);
      }
      return std::nullopt;
    }

    const auto start = static_cast<std::size_t>(found - begin);
    if (start > 0) {
      // Everything before a start marker is rubbish by definition.
      stats_.bytes_discarded += start;
      consume(start);
    }

    if (buffered() < pp::HEADER_SIZE) {
      return std::nullopt;  // header still incomplete
    }

    const std::uint8_t * h = buf_.data() + head_;
    const std::size_t length = static_cast<std::size_t>(h[2]) | (static_cast<std::size_t>(h[3]) << 8U);
    const auto msg_id = static_cast<std::uint16_t>(h[4] | (h[5] << 8U));
    const std::uint8_t src = h[6];
    const std::uint8_t dst = h[7];
    const std::size_t total = pp::HEADER_SIZE + length + pp::CHECKSUM_SIZE;

    if (length > max_payload_length_) {
      // A length no real frame can have. Corrupt: resynchronise now rather
      // than blocking the stream on bytes that never come.
      resync();
      continue;
    }

    if (buffered() < total) {
      // Incomplete. Normal — unless it stays that way, which means the length
      // field was corrupt within the plausible range.
      if (!pending_since_) {
        pending_since_ = now_;
      } else if (now_ - *pending_since_ > stall_timeout_s_) {
        resync();
        pending_since_.reset();
        continue;
      }
      return std::nullopt;
    }

    pending_since_.reset();

    const std::size_t body_size = pp::HEADER_SIZE + length;
    const auto declared = static_cast<std::uint16_t>(h[body_size] | (h[body_size + 1] << 8U));
    if (declared != pp::checksum(h, body_size)) {
      ++stats_.checksum_errors;
      resync();
      continue;
    }

    pp::Frame frame;
    frame.message_id = msg_id;
    frame.src_device_id = src;
    frame.dst_device_id = dst;
    frame.payload.assign(h + pp::HEADER_SIZE, h + body_size);
    consume(total);
    ++stats_.frames_parsed;
    return frame;
  }
}

void PingParser::resync()
{
  // Drop the current start marker and hunt for the next one.
  stats_.bytes_discarded += 2;
  consume(2);
}

// -- decoding ------------------------------------------------------------------

pp::Message PingParser::decode(const pp::Frame & frame)
{
  pp::Message message;
  try {
    message = pp::decode_payload(frame);
  } catch (const pp::PingProtocolError &) {
    ++stats_.decode_errors;
    return std::monostate{};
  }

  if (const auto * ps = std::get_if<pp::PointSet>(&message)) {
    ++stats_.point_sets;
    if (ps->length_mismatch) {
      ++stats_.length_mismatches;
    }
    account_ping(ps->ping_number);
  }
  return message;
}

std::vector<std::pair<pp::Frame, pp::Message>> PingParser::feed_and_decode(const pp::Bytes & data)
{
  std::vector<std::pair<pp::Frame, pp::Message>> out;
  for (auto & frame : feed(data)) {
    auto message = decode(frame);
    out.emplace_back(std::move(frame), std::move(message));
  }
  return out;
}

// -- ping accounting -----------------------------------------------------------

void PingParser::remember(std::uint32_t ping_number)
{
  recent_pings_.push_back(ping_number);
  while (recent_pings_.size() > loss_window_) {
    recent_pings_.pop_front();
  }
}

void PingParser::account_ping(std::uint32_t ping_number)
{
  // The sonar increments ping_number whether or not the packet reaches us, so
  // a gap is real evidence of loss. That makes packet_loss_ratio a measurement
  // rather than an estimate.
  if (!last_ping_number_) {
    ++stats_.pings_seen;
    last_ping_number_ = ping_number;
    remember(ping_number);
    return;
  }
  const std::int64_t last = *last_ping_number_;
  const std::int64_t current = ping_number;

  if (std::find(recent_pings_.begin(), recent_pings_.end(), ping_number) != recent_pings_.end()) {
    ++stats_.pings_out_of_order;
    return;  // a duplicate; do not double-count it
  }

  if (current < last) {
    // Either a late arrival or the sonar restarted its counter.
    if (last - current > static_cast<std::int64_t>(loss_window_)) {
      reset_sequence(ping_number);
    } else {
      ++stats_.pings_out_of_order;
      // It filled a gap we had already counted as missing.
      if (stats_.pings_missing > 0) {
        --stats_.pings_missing;
      }
      ++stats_.pings_seen;
      remember(ping_number);
    }
    return;
  }

  const std::int64_t gap = current - last - 1;
  if (gap > 0) {
    stats_.pings_missing += static_cast<std::uint64_t>(gap);
  }
  ++stats_.pings_seen;
  last_ping_number_ = ping_number;
  remember(ping_number);
}

void PingParser::reset_sequence(std::uint32_t ping_number)
{
  // The sonar restarted. Start counting again rather than reporting a loss of
  // several thousand pings that never existed.
  last_ping_number_ = ping_number;
  recent_pings_.clear();
  remember(ping_number);
  ++stats_.pings_seen;
}

void PingParser::reset()
{
  buf_.clear();
  head_ = 0;
  pending_since_.reset();
  last_ping_number_.reset();
  recent_pings_.clear();
}

}  // namespace omniscan_bridge
