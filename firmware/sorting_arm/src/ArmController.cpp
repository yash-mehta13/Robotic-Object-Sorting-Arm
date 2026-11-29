#include "ArmController.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pgm.h"

// Literals go to flash on AVR (see pgm.h).
#define IS(str, lit) (::arm::pgm::strcmpP((str), ARM_PSTR(lit)) == 0)
#define REPLY(lit) replyP(ARM_PSTR(lit))
#define REPLYF(lit, ...) replyfP(ARM_PSTR(lit), __VA_ARGS__)

namespace arm {

constexpr uint8_t ArmController::kMaxTokens;

namespace {

const char kBinLetters[kNumBins] = {'R', 'G', 'B'};
const char* const kJointNames[kNumJoints] = {"BASE", "SHOULDER", "ELBOW", "GRIPPER"};

bool isSeparator(char c) { return c == ' ' || c == '\t' || c == ','; }

// Upper-cases `line` and splits it in place. Returns the number of tokens
// found, which may be `maxTokens + 1` to signal "too many".
uint8_t tokenize(char* line, char** tokens, uint8_t maxTokens) {
  uint8_t n = 0;
  char* p = line;
  while (*p) {
    while (*p && isSeparator(*p)) *p++ = '\0';
    if (!*p) break;
    if (n == maxTokens) return maxTokens + 1;
    tokens[n++] = p;
    while (*p && !isSeparator(*p)) {
      if (*p >= 'a' && *p <= 'z') *p = static_cast<char>(*p - 'a' + 'A');
      ++p;
    }
  }
  return n;
}

// Strict integer parse: optional sign followed by 1..4 digits, nothing else.
bool parseInt(const char* s, int& value, bool* hadSign = nullptr) {
  const bool sign = (*s == '+' || *s == '-');
  const bool negative = (*s == '-');
  if (sign) ++s;
  if (!*s) return false;
  int v = 0;
  uint8_t digits = 0;
  for (; *s; ++s) {
    if (*s < '0' || *s > '9' || ++digits > 4) return false;
    v = v * 10 + (*s - '0');
  }
  value = negative ? -v : v;
  if (hadSign) *hadSign = sign;
  return true;
}

bool parseBin(const char* s, Bin& bin) {
  if (s[0] == '\0' || s[1] != '\0') return false;
  for (uint8_t b = 0; b < kNumBins; ++b) {
    if (s[0] == kBinLetters[b]) {
      bin = static_cast<Bin>(b);
      return true;
    }
  }
  return false;
}

bool parseJoint(const char* s, uint8_t& joint) {
  int idx;
  if (parseInt(s, idx) && idx >= 0 && idx < kNumJoints) {
    joint = static_cast<uint8_t>(idx);
    return true;
  }
  for (uint8_t j = 0; j < kNumJoints; ++j) {
    if (strcmp(s, kJointNames[j]) == 0) {
      joint = j;
      return true;
    }
  }
  return false;
}

// Parses four joint angles starting at tok[0].
bool parsePose(char** tok, Pose& p) {
  for (uint8_t j = 0; j < kNumJoints; ++j) {
    int v;
    if (!parseInt(tok[j], v)) return false;
    p.j[j] = static_cast<float>(v);
  }
  return true;
}

const char* modeName(ArmController::Mode m) {
  switch (m) {
    case ArmController::Mode::kMoving: return "MOVING";
    case ArmController::Mode::kSorting: return "SORTING";
    default: return "IDLE";
  }
}

}  // namespace

// ---------------------------------------------------------------------------
void ArmController::replyP(const char* flashLine) {
  char buf[64];
  pgm::strcpyP(buf, flashLine, sizeof(buf));
  out_.writeLine(buf);
}

void ArmController::replyfP(const char* flashFmt, ...) {
  char buf[80];
  va_list args;
  va_start(args, flashFmt);
  pgm::vsnprintfP(buf, sizeof(buf), flashFmt, args);
  va_end(args);
  out_.writeLine(buf);
}

void ArmController::writeServos() {
  for (uint8_t j = 0; j < kNumJoints; ++j) servos_.write(j, pose_.j[j]);
}

void ArmController::begin(uint32_t nowMs) {
  uint8_t blob[kCalibBlobSize];
  calFromStore_ = store_.load(blob, sizeof(blob)) &&
                  deserializeCalibration(blob, sizeof(blob), cal_);
  if (!calFromStore_) cal_ = Calibration::defaults();

  pose_ = clampPose(cal_.wp[kWpHome]);
  mode_ = Mode::kIdle;
  lastTickMs_ = nowMs;
  writeServos();
  REPLYF("EVT READY SortingArm fw=%s cal=%s", config::kFirmwareVersion,
         calFromStore_ ? "EEPROM" : "DEFAULT");
}

void ArmController::startMove(const Pose& target, uint32_t nowMs) {
  move_.start(pose_, target, nowMs, SyncMove::planDurationMs(pose_, target, speedScale()));
  mode_ = Mode::kMoving;
}

void ArmController::startSort(Bin bin, uint32_t nowMs) {
  seq_.begin(cal_, bin, pose_, speedScale(), nowMs);
  mode_ = Mode::kSorting;
  lastReportedStep_ = 0xFF;
  REPLYF("OK SORT %c", kBinLetters[bin]);
}

// ---------------------------------------------------------------------------
void ArmController::update(uint32_t nowMs) {
  if (nowMs - lastTickMs_ < config::kControlPeriodMs) return;
  lastTickMs_ = nowMs;

  switch (mode_) {
    case Mode::kMoving:
      pose_ = move_.sample(nowMs);
      if (move_.finished(nowMs)) {
        mode_ = Mode::kIdle;
        writeServos();
        REPLY("EVT DONE MOVE");
        return;
      }
      break;

    case Mode::kSorting: {
      const bool done = seq_.update(nowMs, pose_);
      if (verbose_ && !done && seq_.step() != lastReportedStep_) {
        lastReportedStep_ = seq_.step();
        REPLYF("EVT STEP %c %s", kBinLetters[seq_.bin()],
               SortSequencer::stepName(seq_.step()));
      }
      if (done) {
        const Bin b = seq_.bin();
        ++sorted_[b];
        mode_ = Mode::kIdle;
        writeServos();
        REPLYF("EVT DONE SORT %c %u", kBinLetters[b], static_cast<unsigned>(sorted_[b]));
        return;
      }
      break;
    }

    case Mode::kIdle:
      break;
  }
  writeServos();
}

// ---------------------------------------------------------------------------
void ArmController::handleLine(char* line, uint32_t nowMs) {
  char* tok[kMaxTokens];
  const uint8_t n = tokenize(line, tok, kMaxTokens);
  if (n == 0) return;
  if (n > kMaxTokens) {
    REPLY("ERR BAD_ARGS");
    return;
  }
  const char* cmd = tok[0];

  // ---- commands accepted at any time --------------------------------------
  if (IS(cmd, "PING")) { REPLY("OK PONG"); return; }
  if (IS(cmd, "STATUS")) { cmdStatus(); return; }
  if (IS(cmd, "POSE")) { cmdPose(); return; }
  if (IS(cmd, "STOP")) { cmdStop(); return; }
  if (IS(cmd, "SPEED")) { cmdSpeed(tok, n); return; }
  if (IS(cmd, "VERBOSE")) { cmdVerbose(tok, n); return; }
  if (IS(cmd, "HELP")) {
    REPLY("OK CMDS PING STATUS POSE STOP SPEED VERBOSE HOME GOTO MOVE JOG GRIP SORT CAL HELP");
    return;
  }

  // ---- commands that start motion or change calibration: must be idle ------
  const bool known = IS(cmd, "HOME") || IS(cmd, "GOTO") || IS(cmd, "MOVE") ||
                     IS(cmd, "JOG") || IS(cmd, "GRIP") || IS(cmd, "SORT") ||
                     IS(cmd, "CAL") || IS(cmd, "R") || IS(cmd, "G") || IS(cmd, "B");
  if (!known) {
    REPLY("ERR UNKNOWN_COMMAND");
    return;
  }
  if (mode_ != Mode::kIdle) {
    REPLY("ERR BUSY");
    return;
  }

  if (IS(cmd, "HOME")) {
    startMove(cal_.wp[kWpHome], nowMs);
    REPLY("OK HOME");
  } else if (IS(cmd, "GOTO")) {
    cmdGoto(tok, n, nowMs);
  } else if (IS(cmd, "MOVE")) {
    cmdMove(tok, n, nowMs);
  } else if (IS(cmd, "JOG")) {
    cmdJog(tok, n, nowMs);
  } else if (IS(cmd, "GRIP")) {
    cmdGrip(tok, n, nowMs);
  } else if (IS(cmd, "CAL")) {
    cmdCal(tok, n);
  } else {
    cmdSort(tok, n, nowMs);  // "SORT <R|G|B>" or the bare 'R' / 'G' / 'B'
  }
}

// ---------------------------------------------------------------------------
void ArmController::cmdStatus() {
  const bool sorting = mode_ == Mode::kSorting;
  char bin[2] = {sorting ? kBinLetters[seq_.bin()] : '-', '\0'};
  REPLYF("OK STATUS mode=%s bin=%s step=%s speed=%u sorted=%u,%u,%u cal=%s",
         modeName(mode_), bin, sorting ? SortSequencer::stepName(seq_.step()) : "-",
         static_cast<unsigned>(speedPercent_), static_cast<unsigned>(sorted_[0]),
         static_cast<unsigned>(sorted_[1]), static_cast<unsigned>(sorted_[2]),
         calFromStore_ ? "EEPROM" : "DEFAULT");
}

void ArmController::cmdPose() {
  REPLYF("OK POSE %d %d %d %d", roundDeg(pose_.j[0]), roundDeg(pose_.j[1]),
         roundDeg(pose_.j[2]), roundDeg(pose_.j[3]));
}

void ArmController::cmdStop() {
  const bool holding = seq_.holdingObject();
  seq_.abort();
  mode_ = Mode::kIdle;  // pose_ already holds the last commanded position
  writeServos();
  if (holding) {
    REPLY("OK STOP HOLDING");
  } else {
    REPLY("OK STOP");
  }
}

void ArmController::cmdSpeed(char** tok, uint8_t n) {
  int pct;
  if (n != 2 || !parseInt(tok[1], pct)) {
    REPLY("ERR BAD_ARGS");
    return;
  }
  if (pct < config::kMinSpeedPercent || pct > config::kMaxSpeedPercent) {
    REPLY("ERR OUT_OF_RANGE");
    return;
  }
  speedPercent_ = static_cast<uint8_t>(pct);
  REPLYF("OK SPEED %d", pct);
}

void ArmController::cmdVerbose(char** tok, uint8_t n) {
  if (n == 2 && (IS(tok[1], "ON") || IS(tok[1], "1"))) {
    verbose_ = true;
  } else if (n == 2 && (IS(tok[1], "OFF") || IS(tok[1], "0"))) {
    verbose_ = false;
  } else {
    REPLY("ERR BAD_ARGS");
    return;
  }
  if (verbose_) {
    REPLY("OK VERBOSE ON");
  } else {
    REPLY("OK VERBOSE OFF");
  }
}

void ArmController::cmdGoto(char** tok, uint8_t n, uint32_t nowMs) {
  uint8_t wp;
  if (n != 2 || !waypointFromName(tok[1], wp)) {
    REPLY("ERR BAD_ARGS");
    return;
  }
  startMove(cal_.wp[wp], nowMs);
  REPLYF("OK GOTO %s", waypointName(wp));
}

void ArmController::cmdMove(char** tok, uint8_t n, uint32_t nowMs) {
  Pose target;
  if (n != 1 + kNumJoints || !parsePose(tok + 1, target)) {
    REPLY("ERR BAD_ARGS");
    return;
  }
  if (!poseInRange(target)) {
    REPLY("ERR OUT_OF_RANGE");
    return;
  }
  startMove(target, nowMs);
  REPLY("OK MOVE");
}

void ArmController::cmdJog(char** tok, uint8_t n, uint32_t nowMs) {
  uint8_t joint;
  int value;
  bool relative = false;
  if (n != 3 || !parseJoint(tok[1], joint) || !parseInt(tok[2], value, &relative)) {
    REPLY("ERR BAD_ARGS");
    return;
  }
  Pose target = pose_;
  target.j[joint] = relative ? static_cast<float>(roundDeg(pose_.j[joint]) + value)
                             : static_cast<float>(value);
  if (!jointInRange(joint, target.j[joint])) {
    REPLY("ERR OUT_OF_RANGE");
    return;
  }
  startMove(target, nowMs);
  REPLYF("OK JOG %s %d", kJointNames[joint], roundDeg(target.j[joint]));
}

void ArmController::cmdGrip(char** tok, uint8_t n, uint32_t nowMs) {
  if (n != 2) {
    REPLY("ERR BAD_ARGS");
    return;
  }
  Pose target = pose_;
  int deg;
  if (IS(tok[1], "OPEN")) {
    target.j[kGripper] = cal_.gripOpen;
  } else if (IS(tok[1], "CLOSE")) {
    target.j[kGripper] = cal_.gripClosed;
  } else if (parseInt(tok[1], deg)) {
    if (!jointInRange(kGripper, static_cast<float>(deg))) {
      REPLY("ERR OUT_OF_RANGE");
      return;
    }
    target.j[kGripper] = static_cast<float>(deg);
  } else {
    REPLY("ERR BAD_ARGS");
    return;
  }
  startMove(target, nowMs);
  REPLYF("OK GRIP %d", roundDeg(target.j[kGripper]));
}

void ArmController::cmdSort(char** tok, uint8_t n, uint32_t nowMs) {
  Bin bin;
  const bool bare = !IS(tok[0], "SORT");  // legacy single-letter form
  const bool ok = bare ? (n == 1 && parseBin(tok[0], bin))
                       : (n == 2 && parseBin(tok[1], bin));
  if (!ok) {
    REPLY("ERR BAD_ARGS");
    return;
  }
  startSort(bin, nowMs);
}

void ArmController::cmdCal(char** tok, uint8_t n) {
  if (n < 2) {
    REPLY("ERR BAD_ARGS");
    return;
  }
  const char* sub = tok[1];
  uint8_t wp;

  if (IS(sub, "SET")) {  // CAL SET <waypoint> <base> <shoulder> <elbow> <gripper>
    Pose p;
    if (n != 3 + kNumJoints || !waypointFromName(tok[2], wp) || !parsePose(tok + 3, p)) {
      REPLY("ERR BAD_ARGS");
      return;
    }
    if (!poseInRange(p)) {
      REPLY("ERR OUT_OF_RANGE");
      return;
    }
    cal_.wp[wp] = p;
    REPLYF("OK CAL SET %s", waypointName(wp));
  } else if (IS(sub, "HERE")) {  // CAL HERE <waypoint>: store the current pose
    if (n != 3 || !waypointFromName(tok[2], wp)) {
      REPLY("ERR BAD_ARGS");
      return;
    }
    for (uint8_t j = 0; j < kNumJoints; ++j) {
      cal_.wp[wp].j[j] = static_cast<float>(roundDeg(pose_.j[j]));
    }
    const Pose& p = cal_.wp[wp];
    REPLYF("OK CAL HERE %s %d %d %d %d", waypointName(wp), roundDeg(p.j[0]),
           roundDeg(p.j[1]), roundDeg(p.j[2]), roundDeg(p.j[3]));
  } else if (IS(sub, "GRIP")) {  // CAL GRIP <open> <closed> | OPEN | CLOSED
    if (n == 3 && IS(tok[2], "OPEN")) {
      cal_.gripOpen = static_cast<float>(roundDeg(pose_.j[kGripper]));
    } else if (n == 3 && IS(tok[2], "CLOSED")) {
      cal_.gripClosed = static_cast<float>(roundDeg(pose_.j[kGripper]));
    } else if (n == 4) {
      int o, c;
      if (!parseInt(tok[2], o) || !parseInt(tok[3], c)) {
        REPLY("ERR BAD_ARGS");
        return;
      }
      if (!jointInRange(kGripper, static_cast<float>(o)) ||
          !jointInRange(kGripper, static_cast<float>(c))) {
        REPLY("ERR OUT_OF_RANGE");
        return;
      }
      cal_.gripOpen = static_cast<float>(o);
      cal_.gripClosed = static_cast<float>(c);
    } else {
      REPLY("ERR BAD_ARGS");
      return;
    }
    REPLYF("OK CAL GRIP %d %d", roundDeg(cal_.gripOpen), roundDeg(cal_.gripClosed));
  } else if (IS(sub, "SAVE")) {
    uint8_t blob[kCalibBlobSize];
    serializeCalibration(cal_, blob);
    if (!store_.save(blob, sizeof(blob))) {
      REPLY("ERR STORE");
      return;
    }
    calFromStore_ = true;
    REPLY("OK CAL SAVE");
  } else if (IS(sub, "LOAD")) {
    uint8_t blob[kCalibBlobSize];
    if (!store_.load(blob, sizeof(blob)) ||
        !deserializeCalibration(blob, sizeof(blob), cal_)) {
      REPLY("ERR NO_CALIBRATION");
      return;
    }
    calFromStore_ = true;
    REPLY("OK CAL LOAD");
  } else if (IS(sub, "RESET")) {
    cal_ = Calibration::defaults();
    calFromStore_ = false;
    REPLY("OK CAL RESET");
  } else if (IS(sub, "DUMP")) {
    for (uint8_t w = 0; w < kNumWaypoints; ++w) {
      const Pose& p = cal_.wp[w];
      REPLYF("CAL %s %d %d %d %d", waypointName(w), roundDeg(p.j[0]), roundDeg(p.j[1]),
             roundDeg(p.j[2]), roundDeg(p.j[3]));
    }
    REPLYF("CAL GRIP %d %d", roundDeg(cal_.gripOpen), roundDeg(cal_.gripClosed));
    REPLY("OK CAL DUMP");
  } else {
    REPLY("ERR BAD_ARGS");
  }
}

}  // namespace arm
