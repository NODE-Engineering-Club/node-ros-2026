// Loading the mounting geometry, and knowing whether to trust it.
//
// The C++ twin of `omniscan_bridge/core/mounting.py`. The Python copy stays,
// because gui_backend and system_test import it, and the two must agree on one
// thing above all: the **geometry fingerprint**. The setup page predicts that
// digest in Python from the numbers it sent and waits for this node to report
// the same one — so a C++ digest that differed by one character would be a
// reload that never confirms. `test/cpp/test_mounting.cpp` pins it against
// values computed by the Python.
//
// Two things live here.
//
// **The numbers.** Tilt, yaw, pitch and the lever arm from the GNSS antenna to
// the transducer.
//
// **Whether anybody measured them.** A lever arm is a systematic offset: it
// does not average out, it does not look like noise, and the survey it
// displaces looks entirely plausible. So the file carries its own provenance —
// `measured`, by whom, when — and the pre-flight check returns WARN for as
// long as that flag is false (docs/open_questions.md Q2).
//
// **The setup overlay.** `mounting.yaml` is the package default. The setup
// page writes a per-vessel file instead, and it is applied *on top*, field by
// field. Only **answered** overlay fields take effect: a field nobody has set
// carries the shipped default in the profile, and letting that through would
// silently revert every measurement in `mounting.yaml` the moment anybody
// saved anything at all on the page.
//
// Nothing here throws. A typo in a config file must not take the sonar bridge
// down at sea: defaults are used, the reason is recorded, and the pre-flight
// is what makes the noise.

#pragma once

#include <string>
#include <utility>
#include <vector>

#include "omniscan_bridge/core/geometry.hpp"

namespace omniscan_bridge
{

/// The six numbers that place the transducer, in the order they are hashed.
extern const std::vector<std::string> GEOMETRY_FIELDS;

/// Setup field id for each geometry name. Written out, not derived from a
/// prefix, so a field renamed in asket_common fails a test instead of quietly
/// ceasing to apply. Must match `SETUP_FIELD_FOR_GEOMETRY` in mounting.py.
extern const std::vector<std::pair<std::string, std::string>> SETUP_FIELD_FOR_GEOMETRY;
extern const char * const SETUP_FIELD_FOR_SIDE;

/// What the setup file contributed, and what went wrong if anything. Kept apart
/// from the base file's provenance: "no overlay", "an overlay that will not
/// parse" and "mounting.yaml is malformed" send somebody to three places.
struct OverlayProvenance
{
  std::string path;
  /// There is a file and it was read.
  bool found = false;
  /// No file. The ordinary state on a vessel nobody has set up from the page.
  bool missing = false;
  /// The file exists and could not be used. Usually means somebody measured
  /// the vessel on the setup page and the numbers are being ignored.
  std::string error;
  /// Geometry names this overlay actually supplied, in the order applied.
  std::vector<std::string> applied;
};

/// Where the numbers came from, and how much they are worth.
struct MountingProvenance
{
  /// Somebody measured this vessel and said so. Until then: PROVISIONAL.
  bool measured = false;
  std::string measured_by;
  std::string measured_utc;
  std::string notes;

  std::string path;
  /// The file was found and parsed.
  bool found = false;
  /// No file at that path, or no path configured at all.
  bool missing = false;
  /// Non-empty when the file exists but could not be used — the most
  /// dangerous state: somebody *did* measure, and it is being ignored.
  std::string error;
  /// Fields present in the file but not recognised; almost always a typo.
  std::vector<std::string> unknown_fields;
  /// A short digest of the geometry actually in use. See geometry_fingerprint.
  std::string fingerprint;
  OverlayProvenance overlay;
  /// The numbers actually in use after the overlay, as `name=value` pairs
  /// sorted by name, `side` included — exactly what the diagnostics report.
  std::vector<std::pair<std::string, std::string>> geometry;

  bool provisional() const {return !measured;}
};

/// Where the setup page writes: $ASKET_SETUP_FILE, or ~/.ros/asket_setup.yaml.
/// Resolved on each call, as `asket_common.setup_profile.default_setup_path`.
std::string default_setup_path();

/// A short digest of the numbers that place the transducer: the first 12 hex
/// characters of SHA-256 over the six values, each rounded to 4 decimals.
/// Rounded because a float that differs in its sixteenth decimal place is the
/// same measurement and must not read as a different one.
std::string geometry_fingerprint(const SonarMounting & mounting);

/// A double as Python's `repr()` writes it: shortest round-trip digits, "35.0"
/// rather than "35". The diagnostics carry geometry this way, and gui_backend
/// parses it back with `float()` to predict the fingerprint.
std::string python_float_repr(double value);

struct LoadedMounting
{
  SonarMounting mounting;
  MountingProvenance provenance;
};

enum class Overlay
{
  /// Apply the setup page's file at `default_setup_path()`.
  Default,
  /// Apply the setup page's file at the given path.
  Path,
  /// Read `mounting.yaml` alone.
  None,
};

/// Read `mounting.yaml`, apply the setup overlay, and stamp the result with
/// the fingerprint of what is actually in use. Never throws.
LoadedMounting load_mounting(
  const std::string & path, Overlay overlay = Overlay::Default,
  const std::string & setup_path = "");

}  // namespace omniscan_bridge
