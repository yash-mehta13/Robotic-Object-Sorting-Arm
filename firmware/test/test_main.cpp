// Host-side unit tests for the firmware core (no Arduino needed).
//   make -C firmware test
#include <cmath>
#include <cstdio>
#include <functional>

#include "fakes.h"

using namespace arm;

// ---- minimal test harness ----------------------------------------------------
static int gFailures = 0;
static int gChecks = 0;

#define CHECK(cond)                                                          \
  do {                                                                       \
    ++gChecks;                                                               \
    if (!(cond)) {                                                           \
      ++gFailures;                                                           \
      std::printf("    FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
    }                                                                        \
  } while (0)

#define CHECK_EQ_STR(a, b)                                                   \
  do {                                                                       \
    ++gChecks;                                                               \
    const std::string _a = (a), _b = (b);                                    \
    if (_a != _b) {                                                          \
      ++gFailures;                                                           \
      std::printf("    FAIL %s:%d: \"%s\" != \"%s\"\n", __FILE__, __LINE__,  \
                  _a.c_str(), _b.c_str());                                   \
    }                                                                        \
  } while (0)

#define CHECK_NEAR(a, b, tol) CHECK(std::fabs((a) - (b)) <= (tol))

struct TestCase {
  const char* name;
  std::function<void()> fn;
};
static std::vector<TestCase>& registry() {
  static std::vector<TestCase> r;
  return r;
}
struct Register {
  Register(const char* n, std::function<void()> f) { registry().push_back({n, f}); }
};
#define TEST(name)                               \
  static void name();                            \
  static Register reg_##name(#name, name);       \
  static void name()

static bool samePose(const Pose& a, const Pose& b, float tol = 0.51f) {
  for (uint8_t j = 0; j < kNumJoints; ++j)
    if (std::fabs(a.j[j] - b.j[j]) > tol) return false;
  return true;
}

// =============================================================================
//  SyncMove
// =============================================================================
TEST(ease_has_fixed_endpoints_and_is_monotonic) {
  CHECK(SyncMove::ease(0.0f) == 0.0f);
  CHECK(SyncMove::ease(1.0f) == 1.0f);
  CHECK(SyncMove::ease(-1.0f) == 0.0f);
  CHECK(SyncMove::ease(2.0f) == 1.0f);
  CHECK_NEAR(SyncMove::ease(0.5f), 0.5f, 1e-6);
  float prev = 0.0f;
  for (int i = 1; i <= 100; ++i) {
    const float s = SyncMove::ease(static_cast<float>(i) / 100.0f);
    CHECK(s >= prev);
    prev = s;
  }
}

TEST(plan_duration_respects_slowest_joint) {
  const Pose a = makePose(90, 90, 90, 40);
  CHECK(SyncMove::planDurationMs(a, a, 1.0f) == 0);
  // 1 degree on the base is tiny -> clamped to the minimum move time.
  CHECK(SyncMove::planDurationMs(a, makePose(91, 90, 90, 40), 1.0f) == config::kMinMoveMs);
  // 90 deg of base at 90 deg/s peak: 90 * 1.875 / 90 = 1.875 s.
  const uint32_t d = SyncMove::planDurationMs(a, makePose(180, 90, 90, 40), 1.0f);
  CHECK(d >= 1875 && d <= 1876);
  // Half speed -> twice as long.
  const uint32_t d2 = SyncMove::planDurationMs(a, makePose(180, 90, 90, 40), 0.5f);
  CHECK(d2 >= 3750 && d2 <= 3751);
  // Shoulder (60 deg/s) dominates a move where base and shoulder both move 60 deg.
  const uint32_t d3 = SyncMove::planDurationMs(a, makePose(150, 150, 90, 40), 1.0f);
  CHECK(d3 >= 1875 && d3 <= 1876);
}

TEST(all_joints_progress_in_lockstep) {
  const Pose from = makePose(30, 60, 120, 40);
  const Pose to = makePose(170, 100, 60, 85);
  SyncMove m;
  m.start(from, to, 5000, 2000);
  for (uint32_t t = 0; t <= 2000; t += 50) {
    const Pose p = m.sample(5000 + t);
    const float ref = (p.j[0] - from.j[0]) / (to.j[0] - from.j[0]);
    for (uint8_t j = 1; j < kNumJoints; ++j) {
      CHECK_NEAR((p.j[j] - from.j[j]) / (to.j[j] - from.j[j]), ref, 1e-4);
    }
  }
  CHECK(!m.finished(6999));
  CHECK(m.finished(7000));
  CHECK(samePose(m.sample(7000), to, 1e-4f));
}

TEST(sync_move_survives_millis_rollover) {
  const Pose from = makePose(0, 90, 90, 40);
  const Pose to = makePose(100, 90, 90, 40);
  SyncMove m;
  const uint32_t start = 0xFFFFFF00u;  // 256 ms before millis() wraps
  m.start(from, to, start, 1000);
  const Pose mid = m.sample(start + 500);  // wraps past zero
  CHECK_NEAR(mid.j[0], 50.0f, 1e-3);
  CHECK(!m.finished(start + 999));
  CHECK(m.finished(start + 1000));
}

// =============================================================================
//  Calibration
// =============================================================================
TEST(default_calibration_is_within_joint_limits) { CHECK(Calibration::defaults().valid()); }

TEST(waypoint_names_round_trip) {
  for (uint8_t w = 0; w < kNumWaypoints; ++w) {
    uint8_t back = 0xFF;
    CHECK(waypointFromName(waypointName(w), back));
    CHECK(back == w);
  }
  uint8_t dummy;
  CHECK(!waypointFromName("NOWHERE", dummy));
}

TEST(calibration_serialisation_round_trip) {
  Calibration c = Calibration::defaults();
  c.wp[kWpBinPlaceBlue] = makePose(175, 60, 120, 85);
  c.gripClosed = 90;
  uint8_t blob[kCalibBlobSize];
  serializeCalibration(c, blob);
  Calibration back = Calibration::defaults();
  CHECK(deserializeCalibration(blob, sizeof(blob), back));
  CHECK(samePose(back.wp[kWpBinPlaceBlue], c.wp[kWpBinPlaceBlue], 0.0f));
  CHECK(back.gripClosed == 90.0f);
}

TEST(corrupt_or_foreign_calibration_is_rejected) {
  uint8_t blob[kCalibBlobSize];
  serializeCalibration(Calibration::defaults(), blob);
  Calibration out;

  uint8_t bad[kCalibBlobSize];
  std::memcpy(bad, blob, sizeof(bad));
  bad[10] ^= 0x01;  // flip one bit
  CHECK(!deserializeCalibration(bad, sizeof(bad), out));

  std::memcpy(bad, blob, sizeof(bad));
  bad[2] = kCalibVersion + 1;  // different layout version
  bad[kCalibBlobSize - 1] = crc8(bad, kCalibBlobSize - 1);
  CHECK(!deserializeCalibration(bad, sizeof(bad), out));

  uint8_t blank[kCalibBlobSize];
  std::memset(blank, 0xFF, sizeof(blank));  // erased EEPROM
  CHECK(!deserializeCalibration(blank, sizeof(blank), out));

  std::memcpy(bad, blob, sizeof(bad));
  bad[3] = 250;  // HOME base angle beyond joint limit, with a valid CRC
  bad[kCalibBlobSize - 1] = crc8(bad, kCalibBlobSize - 1);
  CHECK(!deserializeCalibration(bad, sizeof(bad), out));

  CHECK(!deserializeCalibration(blob, kCalibBlobSize - 1, out));  // truncated
}

// =============================================================================
//  LineReader
// =============================================================================
static std::vector<std::string> feedAll(LineReader& r, const char* s, int* overflows = nullptr) {
  std::vector<std::string> lines;
  for (; *s; ++s) {
    const LineReader::Result res = r.feed(*s);
    if (res == LineReader::kLine) lines.push_back(r.line());
    if (res == LineReader::kOverflow && overflows) ++*overflows;
  }
  return lines;
}

TEST(line_reader_handles_lf_crlf_and_blank_lines) {
  LineReader r;
  const auto lines = feedAll(r, "PING\r\nSORT R\n\n\rHOME\r");
  CHECK(lines.size() == 3);
  CHECK_EQ_STR(lines[0], "PING");
  CHECK_EQ_STR(lines[1], "SORT R");
  CHECK_EQ_STR(lines[2], "HOME");
}

TEST(line_reader_discards_overlong_lines) {
  LineReader r;
  std::string longLine(200, 'X');
  longLine += "\nPING\n";
  int overflows = 0;
  const auto lines = feedAll(r, longLine.c_str(), &overflows);
  CHECK(overflows == 1);
  CHECK(lines.size() == 1);
  CHECK_EQ_STR(lines[0], "PING");
}

// =============================================================================
//  ArmController — basics
// =============================================================================
TEST(boot_parks_at_home_with_default_calibration) {
  Rig rig;
  CHECK_EQ_STR(rig.out.lines.at(0), "EVT READY SortingArm fw=1.0.0 cal=DEFAULT");
  CHECK(samePose(rig.ctl.pose(), Calibration::defaults().wp[kWpHome], 0.0f));
  CHECK(rig.servos.last[kBase] == Calibration::defaults().wp[kWpHome].j[kBase]);
  CHECK(!rig.ctl.calibrationFromStore());
}

TEST(simple_commands) {
  Rig rig;
  CHECK_EQ_STR(rig.send("PING"), "OK PONG");
  CHECK_EQ_STR(rig.send("  ping  "), "OK PONG");
  CHECK_EQ_STR(rig.send("FLY"), "ERR UNKNOWN_COMMAND");
  CHECK_EQ_STR(rig.send("POSE"), "OK POSE 90 100 90 40");
  CHECK_EQ_STR(rig.send("STATUS"),
               "OK STATUS mode=IDLE bin=- step=- speed=100 sorted=0,0,0 cal=DEFAULT");
  CHECK_EQ_STR(rig.send("A B C D E F G H"), "ERR BAD_ARGS");
  CHECK_EQ_STR(rig.send("SPEED 5"), "ERR OUT_OF_RANGE");
  CHECK_EQ_STR(rig.send("SPEED fast"), "ERR BAD_ARGS");
  CHECK_EQ_STR(rig.send("SPEED 50"), "OK SPEED 50");
  CHECK_EQ_STR(rig.send("VERBOSE on"), "OK VERBOSE ON");
}

TEST(move_validates_and_completes) {
  Rig rig;
  CHECK_EQ_STR(rig.send("MOVE 90 90 90"), "ERR BAD_ARGS");
  CHECK_EQ_STR(rig.send("MOVE 90 5 90 40"), "ERR OUT_OF_RANGE");   // shoulder < 15
  CHECK_EQ_STR(rig.send("MOVE 90 90 90 1x"), "ERR BAD_ARGS");
  CHECK_EQ_STR(rig.send("MOVE 150,120,60,60"), "OK MOVE");         // commas allowed
  CHECK(rig.ctl.mode() == ArmController::Mode::kMoving);
  CHECK_EQ_STR(rig.send("HOME"), "ERR BUSY");
  rig.runUntilIdle();
  CHECK(rig.out.contains("EVT DONE MOVE"));
  CHECK(samePose(rig.ctl.pose(), makePose(150, 120, 60, 60), 0.0f));
  CHECK(rig.servos.last[kElbow] == 60.0f);
}

TEST(jog_absolute_and_relative) {
  Rig rig;
  CHECK_EQ_STR(rig.send("JOG BASE 120"), "OK JOG BASE 120");
  rig.runUntilIdle();
  CHECK_EQ_STR(rig.send("JOG 0 -15"), "OK JOG BASE 105");
  rig.runUntilIdle();
  CHECK_EQ_STR(rig.send("JOG elbow +10"), "OK JOG ELBOW 100");
  rig.runUntilIdle();
  CHECK_EQ_STR(rig.send("POSE"), "OK POSE 105 100 100 40");
  CHECK_EQ_STR(rig.send("JOG SHOULDER 170"), "ERR OUT_OF_RANGE");
  CHECK_EQ_STR(rig.send("JOG WRIST 10"), "ERR BAD_ARGS");
}

TEST(grip_open_close_and_angle) {
  Rig rig;
  CHECK_EQ_STR(rig.send("GRIP CLOSE"), "OK GRIP 85");
  rig.runUntilIdle();
  CHECK(rig.ctl.pose().j[kGripper] == 85.0f);
  CHECK_EQ_STR(rig.send("GRIP 70"), "OK GRIP 70");
  rig.runUntilIdle();
  CHECK_EQ_STR(rig.send("GRIP 200"), "ERR OUT_OF_RANGE");
  CHECK_EQ_STR(rig.send("GRIP OPEN"), "OK GRIP 40");
}

// =============================================================================
//  ArmController — sorting cycle
// =============================================================================
TEST(sort_cycle_visits_calibrated_waypoints_in_order) {
  Rig rig;
  const Calibration& cal = rig.ctl.calibration();
  rig.send("VERBOSE ON");
  CHECK_EQ_STR(rig.send("SORT R"), "OK SORT R");
  CHECK(rig.ctl.mode() == ArmController::Mode::kSorting);
  rig.runUntilIdle();

  // Acknowledged, every step reported in order, then completion.
  const char* expected[] = {"OK SORT R",           "EVT STEP R APPROACH", "EVT STEP R DESCEND",
                            "EVT STEP R GRIP",     "EVT STEP R LIFT",     "EVT STEP R TRANSFER",
                            "EVT STEP R LOWER",    "EVT STEP R RELEASE",  "EVT STEP R RETRACT",
                            "EVT STEP R HOME",     "EVT DONE SORT R 1"};
  CHECK(rig.out.lines.size() == 11);
  for (size_t i = 0; i < 11 && i < rig.out.lines.size(); ++i)
    CHECK_EQ_STR(rig.out.lines[i], expected[i]);

  // The arm passed through the pick pose (open) and the red place pose (closed).
  Pose pick = cal.wp[kWpPick];
  pick.j[kGripper] = cal.gripOpen;
  Pose place = cal.binPlace(kBinRed);
  place.j[kGripper] = cal.gripClosed;
  bool sawPick = false, sawPlace = false;
  for (const auto& s : rig.trace) {
    sawPick |= samePose(s.second, pick);
    sawPlace |= samePose(s.second, place);
  }
  CHECK(sawPick);
  CHECK(sawPlace);

  // Ends parked at HOME with the gripper open.
  Pose home = cal.wp[kWpHome];
  home.j[kGripper] = cal.gripOpen;
  CHECK(samePose(rig.ctl.pose(), home, 0.0f));
  CHECK(rig.ctl.sortedCount(kBinRed) == 1);
}

TEST(sort_cycle_never_exceeds_joint_speed_limits) {
  Rig rig;
  rig.send("SORT B");
  rig.runUntilIdle();
  CHECK(rig.trace.size() > 50);
  float worstRatio = 0.0f;
  for (size_t i = 1; i < rig.trace.size(); ++i) {
    const float dt = static_cast<float>(rig.trace[i].first - rig.trace[i - 1].first) / 1000.0f;
    for (uint8_t j = 0; j < kNumJoints; ++j) {
      const float v = std::fabs(rig.trace[i].second.j[j] - rig.trace[i - 1].second.j[j]) / dt;
      const float ratio = v / config::kMaxSpeedDegPerS[j];
      if (ratio > worstRatio) worstRatio = ratio;
    }
  }
  CHECK(worstRatio <= 1.0f + 1e-3f);
  CHECK(worstRatio > 0.5f);  // and the limit is actually being used
}

TEST(repeated_cycles_are_identical) {
  Rig rig;
  rig.send("SORT G");
  rig.runUntilIdle();
  const std::vector<std::pair<uint32_t, Pose>> first = rig.trace;
  rig.trace.clear();
  rig.send("SORT G");
  rig.runUntilIdle();
  CHECK(rig.trace.size() == first.size());
  bool identical = rig.trace.size() == first.size();
  for (size_t i = 0; identical && i < first.size(); ++i)
    identical = samePose(rig.trace[i].second, first[i].second, 1e-4f);
  CHECK(identical);
  CHECK(rig.out.contains("EVT DONE SORT G 2"));
}

TEST(loaded_segments_are_slower) {
  // Lift (loaded) and descend (unloaded) cover the same joint distance,
  // so the lift must take 1 / kLoadedSpeedScale times longer.
  Rig rig;
  rig.send("VERBOSE ON");
  rig.send("SORT R");
  uint32_t tDescend = 0, tGrip = 0, tLift = 0, tTransfer = 0;
  size_t seen = 0;
  while (rig.ctl.mode() != ArmController::Mode::kIdle) {
    rig.advance(1);
    for (; seen < rig.out.lines.size(); ++seen) {
      const std::string& l = rig.out.lines[seen];
      if (l == "EVT STEP R DESCEND") tDescend = rig.now;
      if (l == "EVT STEP R GRIP") tGrip = rig.now;
      if (l == "EVT STEP R LIFT") tLift = rig.now;
      if (l == "EVT STEP R TRANSFER") tTransfer = rig.now;
    }
  }
  // Each window contains the move plus a kSettleDwellMs pause (±1 tick).
  const float descend = static_cast<float>(tGrip - tDescend - config::kSettleDwellMs);
  const float lift = static_cast<float>(tTransfer - tLift - config::kSettleDwellMs);
  CHECK_NEAR(lift / descend, 1.0f / config::kLoadedSpeedScale, 0.06f);
}

TEST(legacy_single_letter_commands_sort) {
  Rig rig;
  CHECK_EQ_STR(rig.send("g"), "OK SORT G");
  rig.runUntilIdle();
  CHECK(rig.out.contains("EVT DONE SORT G 1"));
  CHECK_EQ_STR(rig.send("B"), "OK SORT B");
  rig.runUntilIdle();
  CHECK_EQ_STR(rig.send("SORT X"), "ERR BAD_ARGS");
  CHECK_EQ_STR(rig.send("SORT"), "ERR BAD_ARGS");
  CHECK_EQ_STR(rig.send("STATUS"),
               "OK STATUS mode=IDLE bin=- step=- speed=100 sorted=0,1,1 cal=DEFAULT");
}

TEST(busy_while_sorting_but_status_still_answers) {
  Rig rig;
  rig.send("SORT R");
  rig.advance(3000);
  CHECK_EQ_STR(rig.send("SORT G"), "ERR BUSY");
  CHECK_EQ_STR(rig.send("CAL RESET"), "ERR BUSY");
  CHECK(rig.send("STATUS").find("OK STATUS mode=SORTING bin=R step=") == 0);
  CHECK_EQ_STR(rig.send("PING"), "OK PONG");
}

TEST(stop_freezes_the_arm_mid_cycle) {
  Rig rig;
  rig.send("VERBOSE ON");
  rig.send("SORT R");
  // Run until the arm is carrying the object.
  while (!rig.out.contains("EVT STEP R TRANSFER")) rig.advance(1);
  rig.advance(300);
  CHECK_EQ_STR(rig.send("STOP"), "OK STOP HOLDING");
  CHECK(rig.ctl.mode() == ArmController::Mode::kIdle);
  const Pose frozen = rig.ctl.pose();
  rig.advance(2000);
  CHECK(samePose(rig.ctl.pose(), frozen, 0.0f));
  CHECK(rig.ctl.sortedCount(kBinRed) == 0);
  CHECK_EQ_STR(rig.send("STOP"), "OK STOP");
}

// =============================================================================
//  ArmController — calibration by hand
// =============================================================================
TEST(teach_save_and_reload_a_waypoint) {
  Rig rig;
  rig.send("MOVE 175 60 120 85");
  rig.runUntilIdle();
  CHECK_EQ_STR(rig.send("CAL HERE B_PLACE"), "OK CAL HERE B_PLACE 175 60 120 85");
  CHECK_EQ_STR(rig.send("CAL GRIP 35 90"), "OK CAL GRIP 35 90");
  CHECK_EQ_STR(rig.send("CAL SAVE"), "OK CAL SAVE");

  // "Power-cycle": a fresh controller sharing the same EEPROM contents.
  Rig rebooted(false);
  rebooted.store.bytes = rig.store.bytes;
  rebooted.ctl.begin(rebooted.now);
  CHECK_EQ_STR(rebooted.out.lines.at(0), "EVT READY SortingArm fw=1.0.0 cal=EEPROM");
  const Calibration& cal = rebooted.ctl.calibration();
  CHECK(samePose(cal.wp[kWpBinPlaceBlue], makePose(175, 60, 120, 85), 0.0f));
  CHECK(cal.gripOpen == 35.0f && cal.gripClosed == 90.0f);

  // And the next blue cycle goes exactly there, gripper closed.
  rebooted.send("SORT B");
  rebooted.runUntilIdle();
  bool visited = false;
  for (const auto& s : rebooted.trace) visited |= samePose(s.second, makePose(175, 60, 120, 90));
  CHECK(visited);
}

TEST(cal_commands_validate_input) {
  Rig rig;
  CHECK_EQ_STR(rig.send("CAL"), "ERR BAD_ARGS");
  CHECK_EQ_STR(rig.send("CAL SET MOON 1 2 3 4"), "ERR BAD_ARGS");
  CHECK_EQ_STR(rig.send("CAL SET R_PLACE 90 90 90"), "ERR BAD_ARGS");
  CHECK_EQ_STR(rig.send("CAL SET R_PLACE 90 0 90 40"), "ERR OUT_OF_RANGE");
  CHECK_EQ_STR(rig.send("CAL SET R_PLACE 95 70 110 85"), "OK CAL SET R_PLACE");
  CHECK_EQ_STR(rig.send("CAL GRIP 0 90"), "ERR OUT_OF_RANGE");
  CHECK_EQ_STR(rig.send("CAL LOAD"), "ERR NO_CALIBRATION");  // blank EEPROM
  rig.store.failSave = true;
  CHECK_EQ_STR(rig.send("CAL SAVE"), "ERR STORE");
  CHECK_EQ_STR(rig.send("CAL RESET"), "OK CAL RESET");
  CHECK(samePose(rig.ctl.calibration().wp[kWpBinPlaceRed],
                 Calibration::defaults().wp[kWpBinPlaceRed], 0.0f));
}

TEST(cal_grip_captures_current_gripper_angle) {
  Rig rig;
  rig.send("GRIP 95");
  rig.runUntilIdle();
  CHECK_EQ_STR(rig.send("CAL GRIP CLOSED"), "OK CAL GRIP 40 95");
  rig.send("GRIP 30");
  rig.runUntilIdle();
  CHECK_EQ_STR(rig.send("CAL GRIP OPEN"), "OK CAL GRIP 30 95");
}

TEST(cal_dump_lists_every_waypoint) {
  Rig rig;
  rig.send("CAL DUMP");
  CHECK(rig.out.lines.size() == kNumWaypoints + 2);
  CHECK_EQ_STR(rig.out.lines.front(), "CAL HOME 90 100 90 40");
  CHECK_EQ_STR(rig.out.lines[kNumWaypoints], "CAL GRIP 40 85");
  CHECK_EQ_STR(rig.out.lines.back(), "OK CAL DUMP");
}

TEST(goto_waypoint) {
  Rig rig;
  CHECK_EQ_STR(rig.send("GOTO G_APPROACH"), "OK GOTO G_APPROACH");
  rig.runUntilIdle();
  CHECK(samePose(rig.ctl.pose(), rig.ctl.calibration().wp[kWpBinApproachGreen], 0.0f));
  CHECK_EQ_STR(rig.send("GOTO"), "ERR BAD_ARGS");
}

// =============================================================================
int main() {
  for (const auto& t : registry()) {
    const int before = gFailures;
    t.fn();
    std::printf("%s %s\n", gFailures == before ? "[ OK ]" : "[FAIL]", t.name);
  }
  std::printf("\n%zu tests, %d checks, %d failures\n", registry().size(), gChecks, gFailures);
  return gFailures == 0 ? 0 : 1;
}
