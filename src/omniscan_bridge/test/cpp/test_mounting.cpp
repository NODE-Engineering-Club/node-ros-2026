// Loading mounting.yaml and laying the setup page's file over it. Ported from
// test_mounting.py and test_mounting_overlay.py, plus the check that matters
// most for a second implementation: the fingerprint and the geometry text are
// byte-for-byte what the Python produces, because gui_backend predicts the
// digest in Python and waits for this node to report it.

#include <gtest/gtest.h>

#include <cstdlib>
#include <map>
#include <string>

#include "omniscan_bridge/core/mounting.hpp"
#include "test_util.hpp"

using omniscan_bridge::geometry_fingerprint;
using omniscan_bridge::load_mounting;
using omniscan_bridge::Overlay;
using omniscan_bridge::python_float_repr;
using omniscan_bridge::SonarMounting;
using omniscan_bridge::test::TempDir;

namespace
{

const char * const MEASURED_FILE = R"(
measured: true
measured_by: "A. Daillen"
measured_utc: "2026-03-02T09:15Z"
tilt_deg: 31.5
yaw_deg: 1.0
pitch_deg: -0.5
lever_x_m: -0.185
lever_y_m: -0.402
lever_z_m: -0.144
side: "starboard"
)";

/// A `mounting.yaml` as the package ships one: unmeasured defaults.
const char * const BASE_FILE = R"(
tilt_deg: 35.0
yaw_deg: 0.0
pitch_deg: 0.0
lever_x_m: -0.2
lever_y_m: -0.35
lever_z_m: -0.15
side: starboard
measured: false
)";

const std::string TILT = "vessel.sonar.mounting.tilt_deg";
constexpr long long NOW = 1789932000000LL;

/// One answered setup field, as `SetupProfile.to_dict()` writes it.
struct Answer
{
  Answer(
    std::string field_id_, std::string value_, std::string provenance_,
    long long set_utc_ms_ = NOW, std::string by_ = "", std::string note_ = "")
  : field_id(std::move(field_id_)), value(std::move(value_)),
    provenance(std::move(provenance_)), set_utc_ms(set_utc_ms_), by(std::move(by_)),
    note(std::move(note_)) {}

  std::string field_id;
  std::string value;  // YAML text
  std::string provenance;
  long long set_utc_ms;
  std::string by;
  std::string note;
};

std::string setup_file(const std::vector<Answer> & answers)
{
  std::string out = "fields:\n";
  if (answers.empty()) {
    out = "fields: {}\n";
  }
  for (const auto & a : answers) {
    out += "  " + a.field_id + ":\n";
    out += "    note: '" + a.note + "'\n";
    out += "    provenance: " + a.provenance + "\n";
    out += "    set_by: '" + a.by + "'\n";
    out += "    set_utc_ms: " + std::to_string(a.set_utc_ms) + "\n";
    out += "    value: " + a.value + "\n";
  }
  return out + "version: 1\nwritten_by: ''\nwritten_utc_ms: null\n";
}

std::vector<Answer> all_six(const std::string & value, const std::string & provenance)
{
  std::vector<Answer> out;
  for (const auto & [name, field_id] : omniscan_bridge::SETUP_FIELD_FOR_GEOMETRY) {
    (void)name;
    out.push_back({field_id, value, provenance, NOW, "Auxence", "tape"});
  }
  return out;
}

std::string geometry_value(
  const omniscan_bridge::MountingProvenance & prov, const std::string & key)
{
  for (const auto & [k, v] : prov.geometry) {
    if (k == key) {
      return v;
    }
  }
  return "<absent>";
}

void set_env(const char * name, const std::string & value)
{
#ifdef _WIN32
  _putenv_s(name, value.c_str());
#else
  setenv(name, value.c_str(), 1);
#endif
}

}  // namespace

// -- agreement with the Python ---------------------------------------------------

TEST(SameAsPython, Fingerprint)
{
  // Each digest computed by `omniscan_bridge.core.mounting.geometry_fingerprint`.
  EXPECT_EQ(geometry_fingerprint(SonarMounting{}), "b717959681b1");

  SonarMounting m;
  m.tilt_deg = 34.2;
  m.yaw_deg = 1.0;
  m.pitch_deg = -0.5;
  m.lever_x_m = -0.21;
  m.lever_y_m = -0.36;
  m.lever_z_m = -0.16;
  EXPECT_EQ(geometry_fingerprint(m), "9d5faff41758");

  // Values that sit on a rounding boundary or round to negative zero.
  SonarMounting edge;
  edge.tilt_deg = 0.00005;
  edge.yaw_deg = -0.00005;
  edge.pitch_deg = 1.00015;
  edge.lever_x_m = -0.00001;
  edge.lever_y_m = 2.5e-5;
  edge.lever_z_m = 123456.78905;
  EXPECT_EQ(geometry_fingerprint(edge), "6d2d6e696133");
}

TEST(SameAsPython, FloatRepr)
{
  // Each string is Python's repr() of the same double. gui_backend parses the
  // geometry back with float(); these keep the text identical as well.
  const std::map<double, std::string> cases = {
    {35.0, "35.0"}, {-0.2, "-0.2"}, {1e-05, "1e-05"}, {0.0001, "0.0001"},
    {1e16, "1e+16"}, {1e15, "1000000000000000.0"}, {0.1 + 0.2, "0.30000000000000004"},
    {123456789.123, "123456789.123"}, {5e-324, "5e-324"},
    {1.7976931348623157e308, "1.7976931348623157e+308"}, {1.25, "1.25"},
  };
  for (const auto & [value, expected] : cases) {
    EXPECT_EQ(python_float_repr(value), expected) << value;
  }
  EXPECT_EQ(python_float_repr(-0.0), "-0.0");
}

// -- the base file (test_mounting.py) --------------------------------------------

TEST(Mounting, AMeasuredFileLoadsItsNumbersAndItsProvenance)
{
  TempDir tmp;
  const auto r = load_mounting(tmp.write("mounting.yaml", MEASURED_FILE), Overlay::None);
  EXPECT_EQ(r.mounting.tilt_deg, 31.5);
  EXPECT_EQ(r.mounting.lever_y_m, -0.402);
  EXPECT_TRUE(r.provenance.found);
  EXPECT_TRUE(r.provenance.measured);
  EXPECT_FALSE(r.provenance.provisional());
  EXPECT_EQ(r.provenance.measured_by, "A. Daillen");
  EXPECT_EQ(r.provenance.measured_utc, "2026-03-02T09:15Z");
}

TEST(Mounting, TheFileThisRepositoryShipsIsMarkedUnmeasured)
{
  // If this ever fails, somebody has quietly promoted the brief's guesses to
  // the truth.
  const auto r = load_mounting(
    std::string(OMNISCAN_SOURCE_DIR) + "/config/mounting.yaml", Overlay::None);
  EXPECT_TRUE(r.provenance.found) << r.provenance.error;
  EXPECT_TRUE(r.provenance.provisional()) << "mounting.yaml claims to be measured — was it?";
  EXPECT_EQ(r.mounting.tilt_deg, 35.0);
  EXPECT_TRUE(r.provenance.unknown_fields.empty());
}

TEST(Mounting, AMissingFileFallsBackToDefaultsRatherThanTakingTheSonarDown)
{
  TempDir tmp;
  const auto r = load_mounting(tmp.path("nope.yaml"), Overlay::None);
  EXPECT_EQ(r.mounting, SonarMounting{});
  EXPECT_FALSE(r.provenance.found);
  EXPECT_TRUE(r.provenance.missing);
  EXPECT_TRUE(r.provenance.error.empty()) << "no file, so no measurement is being ignored";
}

TEST(Mounting, NoPathConfiguredIsReportedAsSuch)
{
  const auto r = load_mounting("", Overlay::None);
  EXPECT_FALSE(r.provenance.found);
  EXPECT_TRUE(r.provenance.missing);
}

TEST(Mounting, EveryWayTheFileCanBeWrongIsNamed)
{
  // The error string ends up in the pre-flight message, so it has to be
  // something a person on a beach can act on.
  const std::vector<std::pair<std::string, std::string>> cases = {
    {"tilt_deg: [1, 2\n", "not valid YAML"},
    {"", "file is empty"},
    {"- 35.0\n- 0.0\n", "expected a mapping, found list"},
    {"tilt_deg: 'about 35'\n", "tilt_deg is not a number: 'about 35'"},
    {"tilt_deg:\n", "tilt_deg is not a number: None"},
    {"side: 'left'\n", "side must be 'port' or 'starboard', found 'left'"},
  };
  for (const auto & [text, expected] : cases) {
    TempDir tmp;
    const auto r = load_mounting(tmp.write("mounting.yaml", text), Overlay::None);
    EXPECT_FALSE(r.provenance.found) << text;
    EXPECT_NE(r.provenance.error.find(expected), std::string::npos)
      << "for " << text << " got: " << r.provenance.error;
    EXPECT_EQ(r.mounting, SonarMounting{});
  }
}

TEST(Mounting, ABrokenFileNeverReportsItselfAsMeasured)
{
  TempDir tmp;
  const auto r = load_mounting(
    tmp.write("mounting.yaml", "measured: true\ntilt_deg: 'thirty'\n"), Overlay::None);
  EXPECT_FALSE(r.provenance.measured);
  EXPECT_TRUE(r.provenance.provisional());
}

TEST(Mounting, ATypoInAFieldNameIsSurfacedNotSwallowed)
{
  TempDir tmp;
  const auto r = load_mounting(
    tmp.write("mounting.yaml", std::string(MEASURED_FILE) + "lever_y: -0.9\nleaver_x_m: 0.1\n"),
    Overlay::None);
  EXPECT_EQ(r.provenance.unknown_fields, (std::vector<std::string>{"leaver_x_m", "lever_y"}));
  EXPECT_EQ(r.mounting.lever_y_m, -0.402);
}

TEST(Mounting, APartialFileKeepsDefaultsForWhatItDoesNotSay)
{
  TempDir tmp;
  const auto r = load_mounting(
    tmp.write("mounting.yaml", "measured: true\ntilt_deg: 20.0\n"), Overlay::None);
  EXPECT_EQ(r.mounting.tilt_deg, 20.0);
  EXPECT_EQ(r.mounting.lever_z_m, SonarMounting{}.lever_z_m);
}

TEST(Mounting, YamlValuesAreReadAsPyYamlReadsThem)
{
  // Both implementations read the same hand-edited file and must agree on it.
  TempDir tmp;
  const auto r = load_mounting(
    tmp.write("mounting.yaml", "measured: yes\ntilt_deg: 30\nyaw_deg: '2.5'\n"), Overlay::None);
  EXPECT_TRUE(r.provenance.found) << r.provenance.error;
  EXPECT_TRUE(r.provenance.measured) << "YAML 1.1 'yes' is true";
  EXPECT_EQ(r.mounting.tilt_deg, 30.0) << "an integer is a number";
  EXPECT_EQ(r.mounting.yaw_deg, 2.5) << "float('2.5') succeeds in Python";

  const auto quoted = load_mounting(
    tmp.write("quoted.yaml", "measured: 'false'\n"), Overlay::None);
  EXPECT_TRUE(quoted.provenance.measured)
    << "a quoted 'false' is a non-empty string, which Python's bool() calls true";
}

TEST(Mounting, TheGeometryIsReportedSortedAndInPythonsFormat)
{
  TempDir tmp;
  const auto r = load_mounting(tmp.write("mounting.yaml", BASE_FILE), Overlay::None);
  std::string joined;
  for (const auto & [k, v] : r.provenance.geometry) {
    joined += (joined.empty() ? "" : ",") + k + "=" + v;
  }
  EXPECT_EQ(
    joined,
    "lever_x_m=-0.2,lever_y_m=-0.35,lever_z_m=-0.15,pitch_deg=0.0,side=starboard,"
    "tilt_deg=35.0,yaw_deg=0.0");
  EXPECT_EQ(r.provenance.fingerprint, "b717959681b1");
}

// -- the overlay (test_mounting_overlay.py) ----------------------------------------

TEST(Overlay, NoSetupFileLeavesTheBaseConfigAlone)
{
  TempDir tmp;
  const auto r = load_mounting(
    tmp.write("mounting.yaml", BASE_FILE), Overlay::Path, tmp.path("nothing.yaml"));
  EXPECT_EQ(r.mounting.tilt_deg, 35.0);
  EXPECT_TRUE(r.provenance.overlay.missing);
  EXPECT_TRUE(r.provenance.overlay.error.empty());
  EXPECT_TRUE(r.provenance.overlay.applied.empty());
}

TEST(Overlay, AnAnsweredValueOverridesTheBaseFile)
{
  TempDir tmp;
  const auto r = load_mounting(
    tmp.write("mounting.yaml", BASE_FILE), Overlay::Path,
    tmp.write("setup.yaml", setup_file({{TILT, "34.2", "measured"}})));
  EXPECT_EQ(r.mounting.tilt_deg, 34.2);
  EXPECT_EQ(r.provenance.overlay.applied, (std::vector<std::string>{"tilt_deg"}));
  EXPECT_EQ(r.mounting.lever_x_m, -0.20) << "untouched fields still come from the base file";
}

TEST(Overlay, AnUnansweredFieldDoesNotOverrideAnything)
{
  // The failure that would matter most: saving anything on the page silently
  // reverting every measurement in mounting.yaml.
  TempDir tmp;
  const auto base = tmp.write(
    "mounting.yaml",
    "tilt_deg: 31.5\nlever_x_m: -0.42\nside: port\nmeasured: true\nmeasured_by: Auxence\n");
  const auto setup = tmp.write(
    "setup.yaml", setup_file({
      {"vessel.sonar.mounting.yaw_deg", "1.5", "measured"},
      {TILT, "35.0", "default"},
    }));
  const auto r = load_mounting(base, Overlay::Path, setup);
  EXPECT_EQ(r.mounting.tilt_deg, 31.5) << "the measured tilt was reverted to a default";
  EXPECT_EQ(r.mounting.lever_x_m, -0.42);
  EXPECT_EQ(r.mounting.side, "port");
  EXPECT_EQ(r.mounting.yaw_deg, 1.5);
  EXPECT_EQ(r.provenance.overlay.applied, (std::vector<std::string>{"yaw_deg"}));
}

TEST(Overlay, ASetupFileThatAnswersNothingChangesNothing)
{
  TempDir tmp;
  const auto r = load_mounting(
    tmp.write("mounting.yaml", BASE_FILE), Overlay::Path,
    tmp.write("setup.yaml", setup_file({})));
  EXPECT_EQ(r.mounting, SonarMounting{});
  EXPECT_TRUE(r.provenance.overlay.found);
  EXPECT_TRUE(r.provenance.overlay.applied.empty());
}

TEST(Overlay, TheSideCanBeSetFromThePage)
{
  TempDir tmp;
  const auto r = load_mounting(
    tmp.write("mounting.yaml", BASE_FILE), Overlay::Path,
    tmp.write("setup.yaml", setup_file({{"vessel.sonar.side", "port", "entered"}})));
  EXPECT_EQ(r.mounting.side, "port");
  EXPECT_EQ(r.provenance.overlay.applied, (std::vector<std::string>{"side"}));
}

TEST(Overlay, TheWholeGeometryCanComeFromThePage)
{
  TempDir tmp;
  const auto r = load_mounting(
    "", Overlay::Path, tmp.write("setup.yaml", setup_file(all_six("1.25", "measured"))));
  EXPECT_EQ(r.mounting.tilt_deg, 1.25);
  EXPECT_EQ(r.provenance.overlay.applied.size(), 6U);
  EXPECT_TRUE(r.provenance.measured);
}

TEST(Overlay, TheFingerprintIsTheOneThePageCanPredict)
{
  // Same numbers as test_the_fingerprint_is_the_one_the_page_can_predict, and
  // the digest the Python computes for them.
  TempDir tmp;
  const auto r = load_mounting(
    tmp.write("mounting.yaml", BASE_FILE), Overlay::Path,
    tmp.write(
      "setup.yaml", setup_file({
      {"vessel.sonar.mounting.tilt_deg", "34.2", "measured"},
      {"vessel.sonar.mounting.yaw_deg", "1.0", "measured"},
      {"vessel.sonar.mounting.pitch_deg", "-0.5", "measured"},
      {"vessel.sonar.mounting.lever_x_m", "-0.21", "measured"},
      {"vessel.sonar.mounting.lever_y_m", "-0.36", "measured"},
      {"vessel.sonar.mounting.lever_z_m", "-0.16", "measured"},
    })));
  EXPECT_EQ(r.provenance.fingerprint, "9d5faff41758");
}

TEST(Overlay, TheFingerprintMovesWhenTheOverlayChangesTheGeometry)
{
  TempDir tmp;
  const auto base = tmp.write("mounting.yaml", BASE_FILE);
  const auto before = load_mounting(base, Overlay::Path, tmp.path("nothing.yaml"));
  const auto after = load_mounting(
    base, Overlay::Path, tmp.write("setup.yaml", setup_file({{TILT, "34.2", "measured"}})));
  EXPECT_NE(after.provenance.fingerprint, before.provenance.fingerprint);
  EXPECT_EQ(after.provenance.fingerprint, geometry_fingerprint(after.mounting));
}

TEST(Overlay, ACosmeticEditDoesNotMoveTheFingerprint)
{
  TempDir tmp;
  const auto base = tmp.write("mounting.yaml", BASE_FILE);
  const auto a = load_mounting(
    base, Overlay::Path,
    tmp.write("a.yaml", setup_file({{TILT, "34.2", "measured", NOW, "A", "tape"}})));
  const auto b = load_mounting(
    base, Overlay::Path,
    tmp.write("b.yaml", setup_file({{TILT, "34.2", "measured", NOW + 9999, "B", "laser"}})));
  EXPECT_EQ(a.provenance.fingerprint, b.provenance.fingerprint);
}

TEST(Overlay, OneMeasuredFieldDoesNotMakeTheGeometryMeasured)
{
  TempDir tmp;
  const auto r = load_mounting(
    tmp.write("mounting.yaml", BASE_FILE), Overlay::Path,
    tmp.write("setup.yaml", setup_file({{TILT, "34.2", "measured"}})));
  EXPECT_FALSE(r.provenance.measured);
}

TEST(Overlay, AllSixMeasuredClearsTheProvisionalFlag)
{
  TempDir tmp;
  const auto r = load_mounting(
    tmp.write("mounting.yaml", BASE_FILE), Overlay::Path,
    tmp.write("setup.yaml", setup_file(all_six("1.0", "measured"))));
  EXPECT_TRUE(r.provenance.measured);
  EXPECT_FALSE(r.provenance.provisional());
  EXPECT_EQ(r.provenance.measured_by, "Auxence");
  EXPECT_EQ(r.provenance.notes, "tape");
}

TEST(Overlay, EnteredIsNotMeasured)
{
  TempDir tmp;
  const auto r = load_mounting(
    tmp.write("mounting.yaml", BASE_FILE), Overlay::Path,
    tmp.write("setup.yaml", setup_file(all_six("1.0", "entered"))));
  EXPECT_EQ(r.mounting.tilt_deg, 1.0) << "the value should still apply";
  EXPECT_FALSE(r.provenance.measured) << "but it must not count as measured";
}

TEST(Overlay, ACapturedValueIsNotAMeasurement)
{
  TempDir tmp;
  const auto r = load_mounting(
    tmp.write("mounting.yaml", BASE_FILE), Overlay::Path,
    tmp.write("setup.yaml", setup_file(all_six("1.0", "captured"))));
  EXPECT_FALSE(r.provenance.measured);
}

TEST(Overlay, AnUnknownProvenanceIsNoAnswerAtAll)
{
  // Believing it would let a typo promote a guess to a measurement.
  TempDir tmp;
  const auto r = load_mounting(
    tmp.write("mounting.yaml", BASE_FILE), Overlay::Path,
    tmp.write("setup.yaml", setup_file({{TILT, "20.0", "measurd"}})));
  EXPECT_EQ(r.mounting.tilt_deg, 35.0);
  EXPECT_TRUE(r.provenance.overlay.applied.empty());
}

TEST(Overlay, AMeasuredBaseFileSurvivesAnUnrelatedOverlay)
{
  TempDir tmp;
  const auto r = load_mounting(
    tmp.write("mounting.yaml", "tilt_deg: 31.5\nmeasured: true\nmeasured_by: Auxence\n"),
    Overlay::Path,
    tmp.write("setup.yaml", setup_file({{"vessel.sonar.side", "port", "entered"}})));
  EXPECT_TRUE(r.provenance.measured);
}

TEST(Overlay, TheNewestMeasurementSpeaksForTheSet)
{
  TempDir tmp;
  auto answers = all_six("1.0", "measured");
  answers[3].set_utc_ms = NOW + 5;
  answers[3].by = "Heleri";
  answers[3].note = "laser";
  const auto r = load_mounting(
    tmp.write("mounting.yaml", BASE_FILE), Overlay::Path,
    tmp.write("setup.yaml", setup_file(answers)));
  EXPECT_EQ(r.provenance.measured_by, "Heleri");
  EXPECT_EQ(r.provenance.notes, "laser");
}

TEST(Overlay, BrokenOverlaysAreReportedAndNotApplied)
{
  const std::vector<std::pair<std::string, std::string>> cases = {
    {"fields: [this is not a mapping\n", "not valid YAML"},
    {"- just\n- a list\n", "mapping"},
    {"", "file is empty"},
  };
  for (const auto & [text, expected] : cases) {
    TempDir tmp;
    const auto r = load_mounting(
      tmp.write("mounting.yaml", BASE_FILE), Overlay::Path, tmp.write("setup.yaml", text));
    EXPECT_NE(r.provenance.overlay.error.find(expected), std::string::npos)
      << "for " << text << " got: " << r.provenance.overlay.error;
    EXPECT_FALSE(r.provenance.overlay.missing);
    EXPECT_TRUE(r.provenance.overlay.applied.empty());
    EXPECT_EQ(r.mounting.tilt_deg, 35.0) << "the base config must still apply";
  }
}

TEST(Overlay, AValueThatIsNotANumberIsRefusedNotCoerced)
{
  TempDir tmp;
  const auto r = load_mounting(
    tmp.write("mounting.yaml", BASE_FILE), Overlay::Path,
    tmp.write("setup.yaml", setup_file({{TILT, "about 35", "measured"}})));
  EXPECT_NE(r.provenance.overlay.error.find("not a number"), std::string::npos);
  EXPECT_EQ(r.mounting.tilt_deg, 35.0);
}

TEST(Overlay, ABadSideIsRefused)
{
  TempDir tmp;
  const auto r = load_mounting(
    tmp.write("mounting.yaml", BASE_FILE), Overlay::Path,
    tmp.write("setup.yaml", setup_file({{"vessel.sonar.side", "upwards", "entered"}})));
  EXPECT_NE(r.provenance.overlay.error.find("port"), std::string::npos);
  EXPECT_EQ(r.mounting.side, "starboard");
}

TEST(Overlay, OneBadValueAppliesNoneOfThem)
{
  // All or nothing, as the save path is.
  TempDir tmp;
  const auto r = load_mounting(
    tmp.write("mounting.yaml", BASE_FILE), Overlay::Path,
    tmp.write(
      "setup.yaml", setup_file({
      {"vessel.sonar.mounting.yaw_deg", "1.5", "measured"},
      {TILT, "nonsense", "measured"},
    })));
  EXPECT_FALSE(r.provenance.overlay.error.empty());
  EXPECT_EQ(r.mounting.yaw_deg, 0.0) << "a good value was applied beside a bad one";
  EXPECT_TRUE(r.provenance.overlay.applied.empty()) << "nothing was applied, so none is reported";
}

TEST(Overlay, ABrokenOverlayNeverThrows)
{
  for (const char * content : {"", "- a\n- b\n", "{{{", "fields: 3\n", "fields:\n  x: 1\n"}) {
    TempDir tmp;
    const auto base = tmp.write("mounting.yaml", BASE_FILE);
    const auto setup = tmp.write("setup.yaml", content);
    EXPECT_NO_THROW(
    {
      const auto r = load_mounting(base, Overlay::Path, setup);
      EXPECT_FALSE(r.provenance.fingerprint.empty());
    }) << content;
  }
}

TEST(Overlay, TheOverlayCanBeReadOutOf)
{
  TempDir tmp;
  set_env("ASKET_SETUP_FILE", tmp.write("setup.yaml", setup_file({{TILT, "34.2", "measured"}})));
  const auto base = tmp.write("mounting.yaml", BASE_FILE);
  const auto with = load_mounting(base);
  const auto without = load_mounting(base, Overlay::None);
  set_env("ASKET_SETUP_FILE", "");

  EXPECT_EQ(with.mounting.tilt_deg, 34.2);
  EXPECT_EQ(without.mounting.tilt_deg, 35.0);
  EXPECT_EQ(without.provenance.overlay.path, "");
}

TEST(Overlay, TheDefaultLocationIsUsedWhenNoneIsGiven)
{
  TempDir tmp;
  const auto setup = tmp.write("setup.yaml", setup_file({{TILT, "33.3", "measured"}}));
  set_env("ASKET_SETUP_FILE", setup);
  const auto r = load_mounting(tmp.write("mounting.yaml", BASE_FILE));
  set_env("ASKET_SETUP_FILE", "");

  EXPECT_EQ(r.mounting.tilt_deg, 33.3);
  EXPECT_EQ(r.provenance.overlay.path, setup);
  EXPECT_EQ(geometry_value(r.provenance, "tilt_deg"), "33.3");
}
