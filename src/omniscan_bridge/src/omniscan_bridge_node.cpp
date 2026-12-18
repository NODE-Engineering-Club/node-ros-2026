// ROS 2 node: Cerulean Omniscan 3D -> ROS 2.
//
// A thin adapter. Framing, resynchronisation, packet-loss accounting, the
// sensor-to-vessel conversion and the health maths all live in
// `omniscan_bridge/core` and are tested there without ROS, a socket or a sonar.
//
// It replaces `omniscan_bridge_node.py` under the same executable name, the
// same parameters, topics, services and diagnostic keys, so the launch files,
// gui_backend and the pre-flight check do not know the difference.
//
// Two things this node must never do:
//
// * **Block the executor on a socket read.** The transport runs its own reader
//   thread; this node drains a queue from a timer. If the sonar goes silent the
//   node keeps running and reports it, rather than freezing the process.
// * **Georeference.** Points are published in the vessel frame. Position and
//   heading are recorded alongside the raw stream by mission_recorder and
//   merged afterwards (brief, section 5). Fusing here would make the point
//   cloud depend on GNSS availability, so a fix dropout would corrupt the data
//   instead of merely annotating it.

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "asket_interfaces/msg/sonar_status.hpp"
#include "asket_interfaces/srv/set_ping_parameters.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "omniscan_bridge/core/geometry.hpp"
#include "omniscan_bridge/core/mounting.hpp"
#include "omniscan_bridge/core/parser.hpp"
#include "omniscan_bridge/core/ping_protocol.hpp"
#include "omniscan_bridge/core/status.hpp"
#include "omniscan_bridge/core/transport.hpp"

namespace omniscan_bridge
{

namespace
{

using asket_interfaces::msg::SonarStatus;
using asket_interfaces::srv::SetPingParameters;
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using diagnostic_msgs::msg::KeyValue;
using sensor_msgs::msg::Imu;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;
using std_msgs::msg::UInt8MultiArray;
using std_srvs::srv::Trigger;

constexpr double kPi = 3.14159265358979323846;

/// x, y, z as float32, then intensity: 16 bytes per point, little-endian.
constexpr std::uint32_t kPointStep = 16;

/// printf into a std::string. Every number in the diagnostics goes through
/// this, with the same format the Python used, because gui_backend and the
/// pre-flight parse these strings. The attribute makes the compiler check
/// each format against its arguments.
std::string format(const char * fmt, ...) __attribute__((format(printf, 1, 2)));
std::string format(const char * fmt, ...)
{
  char buf[512];
  va_list args;
  va_start(args, fmt);
  std::vsnprintf(buf, sizeof buf, fmt, args);
  va_end(args);
  return buf;
}

/// Python's `str(bool)`, which is what the readers compare against.
const char * py_bool(bool value) {return value ? "True" : "False";}

std::string join(const std::vector<std::string> & items, const char * sep)
{
  std::string out;
  for (const auto & item : items) {
    if (!out.empty()) {
      out += sep;
    }
    out += item;
  }
  return out;
}

KeyValue kv(const std::string & key, const std::string & value)
{
  KeyValue out;
  out.key = key;
  out.value = value;
  return out;
}

void put_f32_le(std::uint8_t * dst, float value)
{
  std::uint32_t bits = 0;
  std::memcpy(&bits, &value, sizeof bits);
  for (unsigned i = 0; i < 4; ++i) {
    dst[i] = static_cast<std::uint8_t>((bits >> (8U * i)) & 0xFFU);
  }
}

}  // namespace

class OmniscanBridge : public rclcpp::Node
{
public:
  OmniscanBridge()
  : rclcpp::Node("omniscan_bridge")
  {
    declare_parameter<std::string>("host", "192.168.2.92");
    declare_parameter<int>("port", pp::DEFAULT_PORT);
    declare_parameter<std::string>("transport", "udp");
    declare_parameter<std::string>("frame_id", "base_link");
    declare_parameter<double>("range_m", 30.0);
    // -1 is auto gain and is what Cerulean recommend; 0..10 is manual.
    declare_parameter<int>("gain_index", -1);
    declare_parameter<double>("ping_rate_hz", 5.0);
    declare_parameter<double>("speed_of_sound", 1500.0);
    declare_parameter<int>("n_range_steps", 400);
    declare_parameter<double>("max_publish_rate_hz", 20.0);
    declare_parameter<double>("drain_rate_hz", 100.0);
    // Mounting geometry lives in its own file rather than in parameters, so
    // that it carries its own provenance. PROVISIONAL until somebody measures
    // the vessel — open question Q2.
    declare_parameter<std::string>("mounting_path", "");
    // The setup page's per-vessel file, laid over `mounting_path` field by
    // field. Empty means the shared default location, which is what makes
    // "measure it on the page, press reload, the sonar moves" work without
    // anybody editing a launch file. A path for a test, or `none` to read the
    // package default alone.
    declare_parameter<std::string>("setup_path", "");
    declare_parameter<bool>("use_vessel_attitude", true);
    // Republish the unmodified stream for mission_recorder. This is what ends
    // up in sonar_raw.bin, and it must be the bytes as they arrived.
    declare_parameter<bool>("publish_raw", true);

    frame_id_ = get_parameter("frame_id").as_string();

    loaded_ = load_mounting(get_parameter("mounting_path").as_string(), overlay_mode(), overlay_path());
    // Said once, at startup, where it goes into the log next to the reason the
    // survey later looks displaced. The pre-flight check keeps saying it.
    const auto & prov = loaded_.provenance;
    if (!prov.error.empty()) {
      RCLCPP_ERROR(
        get_logger(), "mounting geometry: %s could not be used (%s) — falling back to defaults",
        prov.path.c_str(), prov.error.c_str());
    } else if (prov.provisional()) {
      RCLCPP_WARN(
        get_logger(),
        "mounting geometry is PROVISIONAL: nobody has measured the tilt or the lever arm. "
        "Every sounding carries the same unknown offset.");
    }

    params_ = pp::PingParameters::from_rate(get_parameter("ping_rate_hz").as_double());
    params_.end_m = static_cast<float>(get_parameter("range_m").as_double());
    params_.gain_index = static_cast<std::int16_t>(get_parameter("gain_index").as_int());
    params_.speed_of_sound = static_cast<float>(get_parameter("speed_of_sound").as_double());
    params_.n_range_steps = static_cast<std::uint16_t>(get_parameter("n_range_steps").as_int());
    // Without this the sonar produces no angle/time-of-flight points at all,
    // which is the entire output we consume.
    params_.enable_atof_data = true;
    health_.on_parameters_commanded(params_.end_m, params_.gain_index, params_.ping_rate_hz());

    transport_ = make_transport(
      get_parameter("transport").as_string(), get_parameter("host").as_string(),
      static_cast<std::uint16_t>(get_parameter("port").as_int()));

    const auto sensor_qos = rclcpp::QoS(2).best_effort();
    pub_points_ = create_publisher<PointCloud2>("/sonar/points", sensor_qos);
    pub_status_ = create_publisher<SonarStatus>("/sonar/status", 10);
    pub_attitude_ = create_publisher<Imu>("/sonar/attitude", sensor_qos);
    pub_diag_ = create_publisher<DiagnosticArray>("/diagnostics", 10);
    if (get_parameter("publish_raw").as_bool()) {
      pub_raw_ = create_publisher<UInt8MultiArray>("/sonar/raw", sensor_qos);
    }

    // Vessel attitude at the instant of the ping. Roll is what turns a flat
    // seabed into an apparent slope, so it is corrected here.
    if (get_parameter("use_vessel_attitude").as_bool()) {
      sub_imu_ = create_subscription<Imu>(
        "/mavros/imu/data", sensor_qos, [this](Imu::ConstSharedPtr msg) {on_imu(*msg);});
    }

    srv_params_ = create_service<SetPingParameters>(
      "~/set_ping_parameters",
      [this](
        const std::shared_ptr<SetPingParameters::Request> req,
        std::shared_ptr<SetPingParameters::Response> res) {on_set_parameters(*req, *res);});
    srv_start_ = create_service<Trigger>(
      "~/start_pinging",
      [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res) {
        on_start(*res);
      });
    srv_stop_ = create_service<Trigger>(
      "~/stop_pinging",
      [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res) {
        on_stop(*res);
      });
    // Re-read the mounting geometry without restarting the process, so the
    // setup page can make a measurement take effect rather than tell somebody
    // to open a terminal. A swap of one struct: no downtime, and it cannot
    // drop the sonar connection.
    srv_reload_ = create_service<Trigger>(
      "~/reload_mounting",
      [this](const std::shared_ptr<Trigger::Request>, std::shared_ptr<Trigger::Response> res) {
        on_reload_mounting(*res);
      });

    min_publish_interval_ns_ = static_cast<std::int64_t>(
      1e9 / std::max(0.1, get_parameter("max_publish_rate_hz").as_double()));

    transport_->start();
    const double drain_hz = std::max(0.1, get_parameter("drain_rate_hz").as_double());
    timers_.push_back(make_timer(1.0 / drain_hz, [this] {drain();}));
    timers_.push_back(make_timer(1.0, [this] {publish_status();}));
    // Configure the device once it answers, and again after any reconnect.
    timers_.push_back(make_timer(1.0, [this] {configure_if_needed();}));

    RCLCPP_INFO(
      get_logger(), "connecting to Omniscan 3D at %s:%u over %s",
      transport_->host().c_str(), static_cast<unsigned>(transport_->port()), transport_->kind());
  }

private:
  template<typename CallbackT>
  rclcpp::TimerBase::SharedPtr make_timer(double period_s, CallbackT && callback)
  {
    // On the node's clock, as rclpy's create_timer is, so the node behaves the
    // same under use_sim_time as the Python one did.
    return rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(period_s),
      std::forward<CallbackT>(callback));
  }

  // -- the setup overlay ---------------------------------------------------------

  // One place, used by both the startup load and the reload service. Two
  // copies would be a node that read the overlay at boot and not on reload, or
  // the reverse — and the setup page would then say a change took effect when
  // it did not.
  Overlay overlay_mode() const
  {
    std::string configured = get_parameter("setup_path").as_string();
    std::string lower = configured;
    std::transform(
      lower.begin(), lower.end(), lower.begin(),
      [](unsigned char c) {return static_cast<char>(std::tolower(c));});
    if (lower == "none") {
      return Overlay::None;
    }
    return configured.empty() ? Overlay::Default : Overlay::Path;
  }

  std::string overlay_path() const {return get_parameter("setup_path").as_string();}

  // -- device configuration ------------------------------------------------------

  /// Re-send the ping parameters on first contact and after a reconnect: a
  /// device that reboots mid-mission comes back with defaults.
  ///
  /// There is no NTP message. Cerulean removed SET_NTP_INFO; the NTP server is
  /// configured on the device and defaults to an internet host, and there is
  /// no internet in the field. The bridge cannot fix that — it measures the
  /// offset and shouts. See docs/SETUP.md.
  void configure_if_needed()
  {
    if (!transport_->connected()) {
      return;
    }
    const std::uint64_t reconnects = transport_->stats().reconnects;
    if (configured_for_reconnects_ && *configured_for_reconnects_ == reconnects) {
      return;
    }
    configured_for_reconnects_ = reconnects;
    send_ping_parameters(params_);
  }

  bool send_ping_parameters(const pp::PingParameters & params)
  {
    pp::Bytes frame;
    try {
      frame = pp::encode_set_ping_parameters(params);
    } catch (const pp::PingProtocolError & exc) {
      RCLCPP_ERROR(get_logger(), "refusing to send bad ping parameters: %s", exc.what());
      return false;
    }
    const bool ok = transport_->send(frame);
    if (ok) {
      params_ = params;
      health_.on_parameters_commanded(params.end_m, params.gain_index, params.ping_rate_hz());
    }
    return ok;
  }

  // -- inputs --------------------------------------------------------------------

  void on_imu(const Imu & msg)
  {
    const auto & q = msg.orientation;
    const double sinr = 2.0 * (q.w * q.x + q.y * q.z);
    const double cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
    roll_deg_ = std::atan2(sinr, cosr) * 180.0 / kPi;
    const double sinp = std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0);
    pitch_deg_ = std::asin(sinp) * 180.0 / kPi;
  }

  /// Move bytes from the reader thread into ROS. Never blocks.
  void drain()
  {
    for (auto & chunk : transport_->read()) {
      if (pub_raw_) {
        // Published BEFORE parsing, so a chunk the parser rejects still
        // reaches the recording. A frame we could not decode is exactly the
        // frame somebody will want to look at afterwards.
        UInt8MultiArray raw;
        raw.data = chunk;
        pub_raw_->publish(raw);
      }
      for (const auto & [frame, message] : parser_.feed_and_decode(chunk)) {
        (void)frame;
        if (const auto * ps = std::get_if<pp::PointSet>(&message)) {
          on_point_set(*ps);
        } else if (const auto * att = std::get_if<pp::AttitudeReport>(&message)) {
          on_attitude(*att);
        } else if (const auto * info = std::get_if<pp::EndPingInfo>(&message)) {
          on_end_ping(*info);
        }
      }
    }
  }

  void on_point_set(const pp::PointSet & ps)
  {
    health_.on_point_set(
      ps.utc_msec, static_cast<std::uint32_t>(ps.points.size()),
      static_cast<std::uint32_t>(ps.bottom_count()), ps.speed_of_sound);

    if (ps.length_mismatch) {
      // Throttled: if the layout assumption is wrong this fires every ping.
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 30000,
        "point set declared a different point count than it carried — verify the "
        "OS3D_POINT_SET layout against Cerulean sample data (docs/open_questions.md Q8)");
    }

    const std::int64_t now_ns = get_clock()->now().nanoseconds();
    if (now_ns - last_publish_ns_ < min_publish_interval_ns_) {
      return;  // rate limit: the health topic still sees every ping
    }
    last_publish_ns_ = now_ns;

    const auto points = point_set_to_vessel_frame(
      ps, loaded_.mounting, roll_deg_, pitch_deg_);
    pub_points_->publish(to_point_cloud(points, ps.utc_msec));
  }

  void on_attitude(const pp::AttitudeReport & att)
  {
    // The device reports an up vector, not angles; the conversion lives on
    // the struct so there is one definition of it.
    health_.on_attitude(att.pitch_deg(), att.roll_deg());

    Imu msg;
    msg.header.stamp = get_clock()->now();
    msg.header.frame_id = "sonar";
    const double half_pitch = att.pitch_deg() * kPi / 180.0 / 2.0;
    const double half_roll = att.roll_deg() * kPi / 180.0 / 2.0;
    const double cp = std::cos(half_pitch);
    const double sp = std::sin(half_pitch);
    const double cr = std::cos(half_roll);
    const double sr = std::sin(half_roll);
    msg.orientation.x = sr * cp;
    msg.orientation.y = cr * sp;
    msg.orientation.z = -sr * sp;
    msg.orientation.w = cr * cp;
    // Attitude but no rates or accelerations; -1 in the first covariance
    // element is the REP-145 way of saying "not provided".
    msg.angular_velocity_covariance[0] = -1.0;
    msg.linear_acceleration_covariance[0] = -1.0;
    pub_attitude_->publish(msg);
  }

  /// The device's own account of the ping it just finished. Its realized rate
  /// beats measuring arrival times here, because ours also measures the network.
  void on_end_ping(const pp::EndPingInfo & info)
  {
    health_.on_end_ping(info.ping_hz_realized, info.gain_index, info.range_end_m);
  }

  // -- outputs -------------------------------------------------------------------

  PointCloud2 to_point_cloud(const std::vector<VesselPoint> & points, std::uint64_t utc_msec) const
  {
    PointCloud2 msg;
    // Stamped with the SONAR's timestamp, not ours. It is the key everything
    // is paired on afterwards, and rewriting it here would throw away the only
    // evidence of a clock problem.
    msg.header.stamp.sec = static_cast<std::int32_t>(utc_msec / 1000U);
    msg.header.stamp.nanosec = static_cast<std::uint32_t>((utc_msec % 1000U) * 1000000U);
    msg.header.frame_id = frame_id_;
    msg.height = 1;
    msg.width = static_cast<std::uint32_t>(points.size());
    const char * names[] = {"x", "y", "z", "intensity"};
    for (std::uint32_t i = 0; i < 4; ++i) {
      PointField f;
      f.name = names[i];
      f.offset = i * 4;
      f.datatype = PointField::FLOAT32;
      f.count = 1;
      msg.fields.push_back(f);
    }
    msg.is_bigendian = false;
    msg.point_step = kPointStep;
    msg.row_step = kPointStep * msg.width;
    msg.is_dense = true;
    msg.data.resize(static_cast<std::size_t>(msg.row_step));
    for (std::size_t i = 0; i < points.size(); ++i) {
      std::uint8_t * p = msg.data.data() + i * kPointStep;
      put_f32_le(p, static_cast<float>(points[i].x));
      put_f32_le(p + 4, static_cast<float>(points[i].y));
      put_f32_le(p + 8, static_cast<float>(points[i].z));
      put_f32_le(p + 12, static_cast<float>(points[i].power));
    }
    return msg;
  }

  SonarHealth current_health()
  {
    const auto & stats = parser_.stats();
    return health_.health(
      transport_->connected(), stats.packet_loss_ratio(), stats.frames_parsed,
      stats.checksum_errors, stats.bytes_discarded, transport_->seconds_since_data());
  }

  void publish_status()
  {
    const SonarHealth h = current_health();

    SonarStatus msg;
    msg.header.stamp = get_clock()->now();
    msg.connected = h.connected;
    msg.actual_ping_rate_hz = static_cast<float>(h.actual_ping_rate_hz);
    msg.commanded_ping_rate_hz = static_cast<float>(h.commanded_ping_rate_hz);
    msg.points_per_ping = h.points_per_ping;
    msg.speed_of_sound = static_cast<float>(h.speed_of_sound);
    msg.range_setting_m = static_cast<float>(h.range_setting_m);
    // `gain_setting` is a uint8 and auto gain is -1, which it cannot carry.
    // Auto is sent as 255: no manual gain (0..10) is anywhere near it, so it
    // cannot be mistaken for one. The Python node assigned -1 here, which
    // rclpy's range check refuses — with the default auto gain its status
    // timer failed before the device had said otherwise.
    msg.gain_setting = static_cast<std::uint8_t>(h.gain_setting < 0 ? 255 : h.gain_setting);
    msg.packet_loss_ratio = static_cast<float>(h.packet_loss_ratio);
    msg.clock_offset_ms = h.clock_offset_ms;
    msg.pitch_deg = static_cast<float>(h.pitch_deg);
    msg.roll_deg = static_cast<float>(h.roll_deg);
    msg.packets_parsed = h.packets_parsed;
    msg.checksum_errors = h.checksum_errors;
    msg.bytes_discarded = h.bytes_discarded;
    pub_status_->publish(msg);

    pub_diag_->publish(diagnostics(h));
  }

  DiagnosticArray diagnostics(const SonarHealth & h)
  {
    DiagnosticArray arr;
    arr.header.stamp = get_clock()->now();

    DiagnosticStatus st;
    st.name = "omniscan_bridge: sonar";
    st.hardware_id = transport_->host() + ":" + std::to_string(transport_->port());

    // Plain language, and say what to DO about it. "sonar: ERROR" on a
    // Namibian beach costs an hour; "no packets for 12 s — check the Ethernet
    // cable" costs a minute.
    if (!h.connected) {
      st.level = DiagnosticStatus::ERROR;
      st.message = format(
        "no data for %.0f s — check the sonar's Ethernet cable and power",
        h.seconds_since_data);
    } else if (h.clock_compromised()) {
      st.level = DiagnosticStatus::ERROR;
      st.message = format(
        "sonar clock is %lld ms from the Jetson's — data recorded now cannot be "
        "georeferenced; check the NTP server",
        static_cast<long long>(h.clock_offset_ms));
    } else if (!h.clock_ok()) {
      st.level = DiagnosticStatus::WARN;
      st.message = format(
        "sonar clock drifting (%lld ms); warn at %lld ms, data unusable past %lld ms",
        static_cast<long long>(h.clock_offset_ms),
        static_cast<long long>(CLOCK_OFFSET_WARN_MS),
        static_cast<long long>(CLOCK_OFFSET_ALARM_MS));
    } else if (h.packet_loss_ratio > 0.05) {
      st.level = DiagnosticStatus::WARN;
      st.message = format(
        "losing %.0f%% of pings — check the network path between the sonar and the Jetson",
        h.packet_loss_ratio * 100.0);
    } else if (!h.ping_rate_ok()) {
      st.level = DiagnosticStatus::WARN;
      st.message = format(
        "pinging at %.1f Hz, commanded %.1f Hz — the range setting may be too long for "
        "this rate",
        h.actual_ping_rate_hz, h.commanded_ping_rate_hz);
    } else {
      st.level = DiagnosticStatus::OK;
      st.message = format(
        "%.1f Hz, %u of %u points returning", h.actual_ping_rate_hz,
        static_cast<unsigned>(h.valid_points_per_ping), static_cast<unsigned>(h.points_per_ping));
    }

    const TransportStats tstats = transport_->stats();
    st.values = {
      kv("connected", py_bool(h.connected)),
      kv("ping_rate_hz", format("%.2f", h.actual_ping_rate_hz)),
      kv("points_per_ping", std::to_string(h.points_per_ping)),
      kv("valid_points_per_ping", std::to_string(h.valid_points_per_ping)),
      kv("speed_of_sound_ms", format("%.1f", h.speed_of_sound)),
      kv("packet_loss_ratio", format("%.4f", h.packet_loss_ratio)),
      kv("clock_offset_ms", std::to_string(h.clock_offset_ms)),
      kv("checksum_errors", std::to_string(h.checksum_errors)),
      kv("bytes_discarded", std::to_string(h.bytes_discarded)),
      kv("realized_ping_rate_hz", format("%.2f", h.actual_ping_rate_hz)),
      kv("reconnects", std::to_string(tstats.reconnects)),
      kv("rx_chunks_dropped", std::to_string(tstats.chunks_dropped)),
    };

    // The mounting geometry actually in use, reported by the node that loaded
    // it. The pre-flight check and gui_backend read these through
    // `mounting_state_from_keyvalues` in mounting.py — every key and every
    // value format here is that function's input.
    const auto & prov = loaded_.provenance;
    std::vector<std::string> geometry;
    for (const auto & [key, value] : prov.geometry) {
      geometry.push_back(key + "=" + value);
    }
    const std::vector<KeyValue> mounting = {
      kv("mounting_path", prov.path),
      kv("mounting_found", py_bool(prov.found)),
      kv("mounting_missing", py_bool(prov.missing)),
      kv("mounting_measured", py_bool(prov.measured)),
      kv("mounting_measured_by", prov.measured_by),
      kv("mounting_measured_utc", prov.measured_utc),
      kv("mounting_error", prov.error),
      kv("mounting_unknown_fields", join(prov.unknown_fields, ",")),
      // The digest of the geometry in use, and the geometry itself. The setup
      // page predicts this digest from the numbers it sent and waits for this
      // exact one: the only thing that distinguishes "the file was written"
      // from "the sonar is placing soundings by it".
      kv("mounting_fingerprint", prov.fingerprint),
      kv("mounting_geometry", join(geometry, ",")),
      // The setup overlay's own account, kept apart from the base file's.
      kv("mounting_overlay_path", prov.overlay.path),
      kv("mounting_overlay_error", prov.overlay.error),
      kv("mounting_overlay_missing", py_bool(prov.overlay.missing)),
      kv("mounting_overlay_applied", join(prov.overlay.applied, ",")),
    };
    st.values.insert(st.values.end(), mounting.begin(), mounting.end());
    arr.status.push_back(st);
    return arr;
  }

  // -- services ------------------------------------------------------------------

  /// Runtime range, gain and rate, so they can be tuned on site.
  void on_set_parameters(
    const SetPingParameters::Request & req, SetPingParameters::Response & res)
  {
    if (!transport_->connected()) {
      res.success = false;
      res.message = "sonar not connected";
      return;
    }
    pp::PingParameters params = params_;
    params.end_m = req.range_m;
    params.gain_index = static_cast<std::int16_t>(req.gain);
    params.msec_per_ping = pp::PingParameters::from_rate(req.ping_rate_hz).msec_per_ping;
    params.ping_enable = pinging_;

    const bool ok = send_ping_parameters(params);
    res.success = ok;
    if (ok) {
      const std::string gain = params.gain_index < 0 ?
        std::string("auto") : std::to_string(params.gain_index);
      res.message = format(
        "requested %.1f m, gain %s, %.1f Hz", static_cast<double>(params.end_m), gain.c_str(),
        params.ping_rate_hz());
    } else {
      res.message = "failed to send to the sonar";
    }
  }

  void on_start(Trigger::Response & res)
  {
    pinging_ = true;
    pp::PingParameters params = params_;
    params.ping_enable = true;
    const bool ok = send_ping_parameters(params);
    res.success = ok;
    res.message = ok ? "pinging" : "failed to send to the sonar";
  }

  void on_stop(Trigger::Response & res)
  {
    pinging_ = false;
    // ping_enable is the documented way to stop. Sending a rate of zero would
    // be a different thing, and not a supported one.
    pp::PingParameters params = params_;
    params.ping_enable = false;
    const bool ok = send_ping_parameters(params);
    res.success = ok;
    res.message = ok ? "stopped" : "failed to send to the sonar";
  }

  /// Re-read the mounting file and report what is now in use — not merely
  /// that the file was read. Somebody pressing this wants to know whether the
  /// numbers they just measured are the numbers the sonar is placed by.
  void on_reload_mounting(Trigger::Response & res)
  {
    const std::string path = get_parameter("mounting_path").as_string();
    LoadedMounting fresh;
    try {
      fresh = load_mounting(path, overlay_mode(), overlay_path());
    } catch (const std::exception & exc) {
      // load_mounting does not throw; this is for whatever it was not written
      // to expect. A bad file must not kill the node.
      res.success = false;
      res.message = path + " could not be read (" + exc.what() +
        "). Still using the previous geometry — nothing has changed.";
      RCLCPP_ERROR(get_logger(), "mounting reload failed: %s", exc.what());
      return;
    }
    const auto & prov = fresh.provenance;

    if (!prov.error.empty()) {
      // Deliberately NOT applied. Falling back to defaults here would silently
      // discard a measurement somebody had just made.
      res.success = false;
      res.message = prov.path + " could not be used (" + prov.error +
        "). Still using the previous geometry.";
      RCLCPP_ERROR(get_logger(), "mounting reload rejected: %s", prov.error.c_str());
      return;
    }

    if (!prov.overlay.error.empty()) {
      // The file somebody just wrote from the setup page. A failure, not a
      // reload that quietly used the package default: the numbers they
      // measured are not the numbers in use.
      res.success = false;
      res.message = "The setup file " + prov.overlay.path + " could not be used (" +
        prov.overlay.error + "). Still using the previous geometry — what was set on the "
        "setup page has NOT been applied.";
      RCLCPP_ERROR(get_logger(), "setup overlay rejected: %s", prov.overlay.error.c_str());
      return;
    }

    loaded_ = std::move(fresh);
    const auto & now_in_use = loaded_.provenance;

    // The fingerprint goes back in the response as well as into the reported
    // provenance. The page compares it against what it wrote, and only then
    // says the change took effect. Displayed state is confirmed state.
    res.success = true;
    if (now_in_use.provisional()) {
      res.message = "Reloaded, and still PROVISIONAL: the file says nobody has measured the "
        "tilt or the lever arm. [" + now_in_use.fingerprint + "]";
      RCLCPP_WARN(get_logger(), "mounting reloaded, still PROVISIONAL");
    } else {
      const auto & applied = now_in_use.overlay.applied;
      const std::string source = applied.empty() ? "" :
        " " + std::to_string(applied.size()) + " value(s) from the setup page: " +
        join(applied, ", ") + ".";
      res.message = "Reloaded. Measured by " +
        (now_in_use.measured_by.empty() ? std::string("unrecorded") : now_in_use.measured_by) +
        ", " +
        (now_in_use.measured_utc.empty() ? std::string("date unrecorded") :
        now_in_use.measured_utc) +
        "." + source + " [" + now_in_use.fingerprint + "]";
      RCLCPP_INFO(get_logger(), "mounting reloaded from %s", now_in_use.path.c_str());
    }
  }

  std::string frame_id_;
  LoadedMounting loaded_;
  PingParser parser_;
  SonarHealthTracker health_;
  pp::PingParameters params_;
  std::unique_ptr<SonarTransport> transport_;

  rclcpp::Publisher<PointCloud2>::SharedPtr pub_points_;
  rclcpp::Publisher<SonarStatus>::SharedPtr pub_status_;
  rclcpp::Publisher<Imu>::SharedPtr pub_attitude_;
  rclcpp::Publisher<DiagnosticArray>::SharedPtr pub_diag_;
  rclcpp::Publisher<UInt8MultiArray>::SharedPtr pub_raw_;
  rclcpp::Subscription<Imu>::SharedPtr sub_imu_;
  rclcpp::Service<SetPingParameters>::SharedPtr srv_params_;
  rclcpp::Service<Trigger>::SharedPtr srv_start_;
  rclcpp::Service<Trigger>::SharedPtr srv_stop_;
  rclcpp::Service<Trigger>::SharedPtr srv_reload_;
  std::vector<rclcpp::TimerBase::SharedPtr> timers_;

  double roll_deg_ = 0.0;
  double pitch_deg_ = 0.0;
  bool pinging_ = true;
  std::int64_t min_publish_interval_ns_ = 0;
  std::int64_t last_publish_ns_ = 0;
  /// The reconnect count the parameters were last sent for; empty until the
  /// first contact.
  std::optional<std::uint64_t> configured_for_reconnects_;
};

}  // namespace omniscan_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<omniscan_bridge::OmniscanBridge>());
  rclcpp::shutdown();
  return 0;
}
