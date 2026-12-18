#include "omniscan_bridge/core/mounting.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <system_error>

namespace omniscan_bridge
{

const std::vector<std::string> GEOMETRY_FIELDS = {
  "tilt_deg", "yaw_deg", "pitch_deg", "lever_x_m", "lever_y_m", "lever_z_m",
};

const std::vector<std::pair<std::string, std::string>> SETUP_FIELD_FOR_GEOMETRY = {
  {"tilt_deg", "vessel.sonar.mounting.tilt_deg"},
  {"yaw_deg", "vessel.sonar.mounting.yaw_deg"},
  {"pitch_deg", "vessel.sonar.mounting.pitch_deg"},
  {"lever_x_m", "vessel.sonar.mounting.lever_x_m"},
  {"lever_y_m", "vessel.sonar.mounting.lever_y_m"},
  {"lever_z_m", "vessel.sonar.mounting.lever_z_m"},
};

const char * const SETUP_FIELD_FOR_SIDE = "vessel.sonar.side";

namespace
{

// -- SHA-256 -------------------------------------------------------------------
//
// Here rather than from OpenSSL: it is forty lines, it is only ever run on a
// few dozen bytes, and it keeps the core free of a crypto dependency for what
// is a change detector, not security.

class Sha256
{
public:
  static std::string hex(const std::string & message)
  {
    std::array<std::uint32_t, 8> h = {
      0x6a09e667U, 0xbb67ae85U, 0x3c6ef372U, 0xa54ff53aU,
      0x510e527fU, 0x9b05688cU, 0x1f83d9abU, 0x5be0cd19U,
    };
    std::vector<std::uint8_t> data(message.begin(), message.end());
    const std::uint64_t bit_len = static_cast<std::uint64_t>(data.size()) * 8U;
    data.push_back(0x80U);
    while (data.size() % 64U != 56U) {
      data.push_back(0x00U);
    }
    for (int shift = 56; shift >= 0; shift -= 8) {
      data.push_back(static_cast<std::uint8_t>((bit_len >> static_cast<unsigned>(shift)) & 0xFFU));
    }
    for (std::size_t chunk = 0; chunk < data.size(); chunk += 64U) {
      compress(h, &data[chunk]);
    }
    std::string out;
    char buf[9];
    for (const auto word : h) {
      std::snprintf(buf, sizeof buf, "%08x", word);
      out += buf;
    }
    return out;
  }

private:
  static std::uint32_t rotr(std::uint32_t x, unsigned n) {return (x >> n) | (x << (32U - n));}

  static void compress(std::array<std::uint32_t, 8> & h, const std::uint8_t * block)
  {
    static constexpr std::array<std::uint32_t, 64> k = {
      0x428a2f98U, 0x71374491U, 0xb5c0fbcfU, 0xe9b5dba5U, 0x3956c25bU, 0x59f111f1U,
      0x923f82a4U, 0xab1c5ed5U, 0xd807aa98U, 0x12835b01U, 0x243185beU, 0x550c7dc3U,
      0x72be5d74U, 0x80deb1feU, 0x9bdc06a7U, 0xc19bf174U, 0xe49b69c1U, 0xefbe4786U,
      0x0fc19dc6U, 0x240ca1ccU, 0x2de92c6fU, 0x4a7484aaU, 0x5cb0a9dcU, 0x76f988daU,
      0x983e5152U, 0xa831c66dU, 0xb00327c8U, 0xbf597fc7U, 0xc6e00bf3U, 0xd5a79147U,
      0x06ca6351U, 0x14292967U, 0x27b70a85U, 0x2e1b2138U, 0x4d2c6dfcU, 0x53380d13U,
      0x650a7354U, 0x766a0abbU, 0x81c2c92eU, 0x92722c85U, 0xa2bfe8a1U, 0xa81a664bU,
      0xc24b8b70U, 0xc76c51a3U, 0xd192e819U, 0xd6990624U, 0xf40e3585U, 0x106aa070U,
      0x19a4c116U, 0x1e376c08U, 0x2748774cU, 0x34b0bcb5U, 0x391c0cb3U, 0x4ed8aa4aU,
      0x5b9cca4fU, 0x682e6ff3U, 0x748f82eeU, 0x78a5636fU, 0x84c87814U, 0x8cc70208U,
      0x90befffaU, 0xa4506cebU, 0xbef9a3f7U, 0xc67178f2U,
    };
    std::array<std::uint32_t, 64> w{};
    for (std::size_t i = 0; i < 16; ++i) {
      w[i] = (static_cast<std::uint32_t>(block[i * 4]) << 24U) |
        (static_cast<std::uint32_t>(block[i * 4 + 1]) << 16U) |
        (static_cast<std::uint32_t>(block[i * 4 + 2]) << 8U) |
        static_cast<std::uint32_t>(block[i * 4 + 3]);
    }
    for (std::size_t i = 16; i < 64; ++i) {
      const std::uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3U);
      const std::uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10U);
      w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    auto [a, b, c, d, e, f, g, hh] = h;
    for (std::size_t i = 0; i < 64; ++i) {
      const std::uint32_t s1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
      const std::uint32_t ch = (e & f) ^ (~e & g);
      const std::uint32_t t1 = hh + s1 + ch + k[i] + w[i];
      const std::uint32_t s0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
      const std::uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
      const std::uint32_t t2 = s0 + maj;
      hh = g;
      g = f;
      f = e;
      e = d + t1;
      d = c;
      c = b;
      b = a;
      a = t1 + t2;
    }
    h[0] += a;
    h[1] += b;
    h[2] += c;
    h[3] += d;
    h[4] += e;
    h[5] += f;
    h[6] += g;
    h[7] += hh;
  }
};

// -- reading YAML the way the Python does ----------------------------------------
//
// Both copies read the same hand-edited files, and must agree on what they
// say. PyYAML follows YAML 1.1 and Python's own conversions, which yaml-cpp
// does not; these helpers bridge the difference for the handful of values
// read here. A quoted scalar is a string to PyYAML even when it looks like a
// number, and yaml-cpp marks those with the non-specific tag "!".

bool is_quoted(const YAML::Node & node) {return node.Tag() == "!";}

/// PyYAML's YAML 1.1 booleans, in exactly the spellings it accepts.
std::optional<bool> yaml11_bool(const std::string & s)
{
  static const std::set<std::string> truthy = {
    "yes", "Yes", "YES", "true", "True", "TRUE", "on", "On", "ON"};
  static const std::set<std::string> falsy = {
    "no", "No", "NO", "false", "False", "FALSE", "off", "Off", "OFF"};
  if (truthy.count(s) != 0) {
    return true;
  }
  if (falsy.count(s) != 0) {
    return false;
  }
  return std::nullopt;
}

/// Python's `float(text)`, plus YAML's spellings of infinity and NaN.
std::optional<double> parse_float_text(std::string text)
{
  // Python tolerates surrounding whitespace and digit-group underscores.
  const auto first = text.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return std::nullopt;
  }
  text = text.substr(first, text.find_last_not_of(" \t\r\n") - first + 1);
  text.erase(std::remove(text.begin(), text.end(), '_'), text.end());

  static const std::set<std::string> pos_inf = {".inf", ".Inf", ".INF", "+.inf", "+.Inf", "+.INF"};
  static const std::set<std::string> neg_inf = {"-.inf", "-.Inf", "-.INF"};
  static const std::set<std::string> nan = {".nan", ".NaN", ".NAN"};
  if (pos_inf.count(text) != 0) {
    return HUGE_VAL;
  }
  if (neg_inf.count(text) != 0) {
    return -HUGE_VAL;
  }
  if (nan.count(text) != 0) {
    return std::nan("");
  }

  const char * begin = text.c_str();
  char * end = nullptr;
  errno = 0;
  const double value = std::strtod(begin, &end);
  if (end == begin || *end != '\0') {
    return std::nullopt;
  }
  return value;
}

/// `float(value)` on what PyYAML would have loaded, or nothing where Python
/// would raise. A boolean is a number to Python; None is not.
std::optional<double> py_float(const YAML::Node & node)
{
  if (!node.IsDefined() || node.IsNull() || !node.IsScalar()) {
    return std::nullopt;
  }
  if (!is_quoted(node)) {
    if (const auto b = yaml11_bool(node.Scalar())) {
      return *b ? 1.0 : 0.0;
    }
  }
  return parse_float_text(node.Scalar());
}

/// Python's truthiness of what PyYAML would have loaded.
bool py_truthy(const YAML::Node & node)
{
  if (!node.IsDefined() || node.IsNull()) {
    return false;
  }
  if (!node.IsScalar()) {
    return node.size() > 0;
  }
  const std::string & s = node.Scalar();
  if (is_quoted(node)) {
    return !s.empty();
  }
  if (const auto b = yaml11_bool(s)) {
    return *b;
  }
  if (const auto f = parse_float_text(s)) {
    return *f != 0.0;
  }
  return !s.empty();
}

/// `str(value or "")`.
std::string py_str_or_empty(const YAML::Node & node)
{
  if (!py_truthy(node) || !node.IsScalar()) {
    return "";
  }
  return node.Scalar();
}

/// `repr(value)`, near enough for an error message a person reads.
std::string py_repr(const YAML::Node & node)
{
  if (!node.IsDefined() || node.IsNull()) {
    return "None";
  }
  if (node.IsSequence()) {
    return "[...]";
  }
  if (node.IsMap()) {
    return "{...}";
  }
  const std::string & s = node.Scalar();
  if (!is_quoted(node)) {
    if (const auto b = yaml11_bool(s)) {
      return *b ? "True" : "False";
    }
    if (parse_float_text(s)) {
      return s;
    }
  }
  return "'" + s + "'";
}

/// What Python's `type(raw).__name__` would say about a non-mapping document.
std::string py_type_name(const YAML::Node & node)
{
  if (node.IsSequence()) {
    return "list";
  }
  if (!node.IsScalar()) {
    return "object";
  }
  const std::string & s = node.Scalar();
  if (is_quoted(node)) {
    return "str";
  }
  if (yaml11_bool(s)) {
    return "bool";
  }
  if (const auto f = parse_float_text(s)) {
    return (s.find_first_of(".eEn") == std::string::npos) ? "int" : "float";
  }
  return "str";
}

std::string one_line(const std::string & text)
{
  std::istringstream in(text);
  std::string word;
  std::string out;
  while (in >> word) {
    if (!out.empty()) {
      out += ' ';
    }
    out += word;
  }
  return out;
}

/// The outcome of reading one YAML file.
struct YamlRead
{
  YAML::Node root;
  bool missing = false;
  std::string error;
};

/// Read and parse a file, sorting every failure into the three cases the
/// provenance distinguishes: no file, a file that cannot be used, and a file.
YamlRead read_yaml_mapping(const std::string & path)
{
  YamlRead result;
  std::error_code ec;
  const std::filesystem::path p(path);
  if (!std::filesystem::exists(p, ec)) {
    result.missing = true;
    return result;
  }
  if (std::filesystem::is_directory(p, ec)) {
    result.error = "cannot read: Is a directory";
    return result;
  }
  std::ifstream in(p, std::ios::binary);
  if (!in) {
    result.error = std::string("cannot read: ") + std::strerror(errno);
    return result;
  }
  std::stringstream text;
  text << in.rdbuf();

  try {
    result.root = YAML::Load(text.str());
  } catch (const YAML::Exception & exc) {
    result.error = "not valid YAML: " + one_line(exc.what());
    return result;
  }

  if (!result.root.IsDefined() || result.root.IsNull()) {
    result.error = "file is empty";
  } else if (!result.root.IsMap()) {
    result.error = "expected a mapping, found " + py_type_name(result.root);
  }
  return result;
}

bool valid_side(const YAML::Node & node)
{
  return node.IsDefined() && node.IsScalar() && !node.IsNull() &&
         (node.Scalar() == "port" || node.Scalar() == "starboard");
}

// -- the base file -------------------------------------------------------------

LoadedMounting load_base(const std::string & path)
{
  LoadedMounting out;
  auto & prov = out.provenance;
  if (path.empty()) {
    prov.missing = true;
    return out;
  }
  prov.path = path;

  const YamlRead read = read_yaml_mapping(path);
  if (read.missing) {
    // Not an error: there is nothing to ignore. The pre-flight reports it as
    // unmeasured geometry, which is what it is.
    prov.missing = true;
    return out;
  }
  if (!read.error.empty()) {
    prov.error = read.error;
    return out;
  }
  const YAML::Node & raw = read.root;

  SonarMounting m;
  double * targets[] = {
    &m.tilt_deg, &m.yaw_deg, &m.pitch_deg, &m.lever_x_m, &m.lever_y_m, &m.lever_z_m};
  for (std::size_t i = 0; i < GEOMETRY_FIELDS.size(); ++i) {
    const YAML::Node value = raw[GEOMETRY_FIELDS[i]];
    if (!value.IsDefined()) {
      continue;
    }
    const auto number = py_float(value);
    if (!number) {
      prov.error = GEOMETRY_FIELDS[i] + " is not a number: " + py_repr(value);
      return out;
    }
    *targets[i] = *number;
  }

  const YAML::Node side = raw["side"];
  if (side.IsDefined()) {
    if (!valid_side(side)) {
      prov.error = "side must be 'port' or 'starboard', found " + py_repr(side);
      return out;
    }
    m.side = side.Scalar();
  }

  std::set<std::string> known(GEOMETRY_FIELDS.begin(), GEOMETRY_FIELDS.end());
  known.insert({"side", "measured", "measured_by", "measured_utc", "notes"});
  std::set<std::string> unknown;  // sorted, as the Python reports them
  for (const auto & kv : raw) {
    const std::string key = kv.first.IsScalar() ? kv.first.Scalar() : "?";
    if (known.count(key) == 0) {
      unknown.insert(key);
    }
  }
  prov.unknown_fields.assign(unknown.begin(), unknown.end());

  prov.found = true;
  prov.measured = py_truthy(raw["measured"]);
  prov.measured_by = py_str_or_empty(raw["measured_by"]);
  prov.measured_utc = py_str_or_empty(raw["measured_utc"]);
  prov.notes = py_str_or_empty(raw["notes"]);
  out.mounting = m;
  return out;
}

// -- the setup overlay ---------------------------------------------------------

/// One answer from the setup file, as `FieldValue.from_dict` reads it.
struct SetupEntry
{
  YAML::Node value;
  std::string provenance = "default";
  std::int64_t set_utc_ms = 0;
  std::string set_by;
  std::string note;

  bool answered() const
  {
    return provenance == "entered" || provenance == "captured" || provenance == "measured";
  }
};

SetupEntry setup_entry(const YAML::Node & fields, const std::string & field_id)
{
  SetupEntry entry;
  if (!fields.IsMap()) {
    return entry;
  }
  const YAML::Node raw = fields[field_id];
  if (!raw.IsDefined() || !raw.IsMap()) {
    return entry;
  }
  entry.value = raw["value"];
  const YAML::Node prov = raw["provenance"];
  if (prov.IsDefined() && prov.IsScalar() && !prov.IsNull()) {
    const std::string & p = prov.Scalar();
    // An unrecognised provenance is no answer at all. Believing it would let
    // a typo promote a guess to a measurement.
    if (p == "default" || p == "entered" || p == "captured" || p == "measured") {
      entry.provenance = p;
    }
  }
  const YAML::Node set_utc = raw["set_utc_ms"];
  if (set_utc.IsDefined() && set_utc.IsScalar() && !is_quoted(set_utc)) {
    if (const auto f = py_float(set_utc)) {
      if (std::isfinite(*f)) {
        entry.set_utc_ms = static_cast<std::int64_t>(*f);
      }
    }
  }
  entry.set_by = py_str_or_empty(raw["set_by"]);
  entry.note = py_str_or_empty(raw["note"]);
  return entry;
}

/// Lay the setup page's answers over the package default, field by field.
/// Only answered fields, and all or nothing: one bad value applies none.
SonarMounting apply_overlay(
  const SonarMounting & mounting, MountingProvenance & provenance,
  const std::string & setup_path)
{
  auto & overlay = provenance.overlay;
  overlay.path = setup_path;

  const YamlRead read = read_yaml_mapping(setup_path);
  if (read.missing) {
    // The ordinary state on a vessel nobody has set up from the page.
    overlay.missing = true;
    return mounting;
  }
  if (!read.error.empty()) {
    overlay.error = read.error;
    return mounting;
  }
  overlay.found = true;
  const YAML::Node fields = read.root["fields"];

  SonarMounting result = mounting;
  double * targets[] = {
    &result.tilt_deg, &result.yaw_deg, &result.pitch_deg,
    &result.lever_x_m, &result.lever_y_m, &result.lever_z_m};
  std::vector<std::string> applied;
  std::vector<std::string> measured_fields;
  std::vector<SetupEntry> measured_entries;

  for (std::size_t i = 0; i < SETUP_FIELD_FOR_GEOMETRY.size(); ++i) {
    const auto & [name, field_id] = SETUP_FIELD_FOR_GEOMETRY[i];
    const SetupEntry entry = setup_entry(fields, field_id);
    if (!entry.answered()) {
      continue;
    }
    const auto number = py_float(entry.value);
    if (!number) {
      // Refused, not coerced. A lever arm that silently became 0.0 because
      // of a stray character would look like a successful reload. Nothing is
      // reported as applied, because nothing was.
      overlay.error = field_id + " is not a number: " + py_repr(entry.value);
      return mounting;
    }
    *targets[i] = *number;
    applied.push_back(name);
    if (entry.provenance == "measured") {
      measured_fields.push_back(name);
      measured_entries.push_back(entry);
    }
  }

  const SetupEntry side_entry = setup_entry(fields, SETUP_FIELD_FOR_SIDE);
  if (side_entry.answered()) {
    if (!valid_side(side_entry.value)) {
      overlay.error = std::string(SETUP_FIELD_FOR_SIDE) +
        " must be 'port' or 'starboard', found " + py_repr(side_entry.value);
      return mounting;
    }
    result.side = side_entry.value.Scalar();
    applied.push_back("side");
  }

  overlay.applied = applied;
  if (applied.empty()) {
    // A file that exists and answers none of the geometry: `found` with
    // nothing applied, which is different from there being no file.
    return mounting;
  }

  // `measured` has to be earned by all six. A tilt measured on the page with
  // the lever arm still on an unchecked default is not a measured geometry.
  const bool base_was_measured = provenance.measured;
  bool all_measured = true;
  for (const auto & [name, field_id] : SETUP_FIELD_FOR_GEOMETRY) {
    (void)field_id;
    const bool on_page = std::find(applied.begin(), applied.end(), name) != applied.end();
    const bool measured_on_page =
      std::find(measured_fields.begin(), measured_fields.end(), name) != measured_fields.end();
    if (!(measured_on_page || (!on_page && base_was_measured))) {
      all_measured = false;
    }
  }
  provenance.measured = all_measured;

  if (!measured_entries.empty()) {
    // The most recent measurement speaks for the set; the first wins a tie.
    const SetupEntry * newest = &measured_entries.front();
    for (const auto & entry : measured_entries) {
      if (entry.set_utc_ms > newest->set_utc_ms) {
        newest = &entry;
      }
    }
    if (!newest->set_by.empty()) {
      provenance.measured_by = newest->set_by;
    }
    if (!newest->note.empty()) {
      provenance.notes = newest->note;
    }
  }
  return result;
}

}  // namespace

// -- public ----------------------------------------------------------------------

std::string default_setup_path()
{
  if (const char * override_path = std::getenv("ASKET_SETUP_FILE")) {
    if (*override_path != '\0') {
      return override_path;
    }
  }
  const char * home = std::getenv("HOME");
  const std::filesystem::path base = home != nullptr ? home : "";
  return (base / ".ros" / "asket_setup.yaml").string();
}

std::string python_float_repr(double value)
{
  if (std::isnan(value)) {
    return "nan";
  }
  if (std::isinf(value)) {
    return value > 0 ? "inf" : "-inf";
  }
  // Shortest digits that round-trip, then laid out by Python's rules: fixed
  // notation for exponents -5 < e < 16, with ".0" on a whole number;
  // scientific outside that, with at least two exponent digits.
  char buf[64];
  const auto res = std::to_chars(buf, buf + sizeof buf, value, std::chars_format::scientific);
  const std::string sci(buf, res.ptr);
  const auto e_pos = sci.find('e');
  std::string mantissa = sci.substr(0, e_pos);
  const int exponent = std::stoi(sci.substr(e_pos + 1));

  std::string sign;
  if (!mantissa.empty() && mantissa[0] == '-') {
    sign = "-";
    mantissa.erase(0, 1);
  }
  std::string digits;
  for (const char c : mantissa) {
    if (c != '.') {
      digits += c;
    }
  }

  if (exponent < -4 || exponent >= 16) {
    std::string out = sign + digits.substr(0, 1);
    if (digits.size() > 1) {
      out += "." + digits.substr(1);
    }
    char exp_buf[16];
    std::snprintf(exp_buf, sizeof exp_buf, "e%c%02d", exponent < 0 ? '-' : '+', std::abs(exponent));
    return out + exp_buf;
  }

  const int decpt = exponent + 1;  // digits before the decimal point
  const int n = static_cast<int>(digits.size());
  if (decpt <= 0) {
    return sign + "0." + std::string(static_cast<std::size_t>(-decpt), '0') + digits;
  }
  if (decpt < n) {
    return sign + digits.substr(0, static_cast<std::size_t>(decpt)) + "." +
           digits.substr(static_cast<std::size_t>(decpt));
  }
  return sign + digits + std::string(static_cast<std::size_t>(decpt - n), '0') + ".0";
}

std::string geometry_fingerprint(const SonarMounting & mounting)
{
  const double values[] = {
    mounting.tilt_deg, mounting.yaw_deg, mounting.pitch_deg,
    mounting.lever_x_m, mounting.lever_y_m, mounting.lever_z_m};
  // `f"{round(v, 4):.4f}"`. printf's %.4f rounds the exact binary value half
  // to even, as Python's round() does, so the two produce the same text.
  std::string canonical;
  for (const double v : values) {
    if (!canonical.empty()) {
      canonical += ',';
    }
    if (std::isnan(v)) {
      canonical += "nan";
    } else if (std::isinf(v)) {
      canonical += v > 0 ? "inf" : "-inf";
    } else {
      char buf[64];
      std::snprintf(buf, sizeof buf, "%.4f", v);
      canonical += buf;
    }
  }
  return Sha256::hex(canonical).substr(0, 12);
}

LoadedMounting load_mounting(
  const std::string & path, Overlay overlay, const std::string & setup_path)
{
  // Three steps in one function because the fingerprint must be of what is
  // *actually in use*, after the overlay, whichever way the base file failed.
  LoadedMounting out = load_base(path);
  if (overlay != Overlay::None) {
    out.mounting = apply_overlay(
      out.mounting, out.provenance,
      overlay == Overlay::Path ? setup_path : default_setup_path());
  }
  const SonarMounting & m = out.mounting;
  out.provenance.fingerprint = geometry_fingerprint(m);
  // Sorted by name, as the Python's `sorted(geometry.items())`.
  out.provenance.geometry = {
    {"lever_x_m", python_float_repr(m.lever_x_m)},
    {"lever_y_m", python_float_repr(m.lever_y_m)},
    {"lever_z_m", python_float_repr(m.lever_z_m)},
    {"pitch_deg", python_float_repr(m.pitch_deg)},
    {"side", m.side},
    {"tilt_deg", python_float_repr(m.tilt_deg)},
    {"yaw_deg", python_float_repr(m.yaw_deg)},
  };
  return out;
}

}  // namespace omniscan_bridge
