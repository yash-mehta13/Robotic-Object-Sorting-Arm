// Test doubles for the three hardware interfaces of ArmController, plus a
// small rig that drives the controller with a virtual millisecond clock.
#pragma once

#include <cstring>
#include <string>
#include <vector>

#include "../sorting_arm/src/ArmController.h"
#include "../sorting_arm/src/LineReader.h"

struct FakeServos : arm::ServoDriver {
  float last[arm::kNumJoints] = {0, 0, 0, 0};
  long writes = 0;
  void write(uint8_t joint, float deg) override {
    last[joint] = deg;
    ++writes;
  }
};

// Behaves like a blank (all 0xFF) EEPROM until something is saved.
struct FakeStore : arm::CalibrationStore {
  std::vector<uint8_t> bytes = std::vector<uint8_t>(64, 0xFF);
  bool failSave = false;
  bool load(uint8_t* buf, size_t len) override {
    if (bytes.size() < len) return false;
    std::memcpy(buf, bytes.data(), len);
    return true;
  }
  bool save(const uint8_t* buf, size_t len) override {
    if (failSave) return false;
    bytes.assign(buf, buf + len);
    return true;
  }
};

struct CaptureOutput : arm::Output {
  std::vector<std::string> lines;
  void writeLine(const char* line) override { lines.push_back(line); }
  bool contains(const std::string& s) const {
    for (const auto& l : lines)
      if (l == s) return true;
    return false;
  }
  std::string last() const { return lines.empty() ? "" : lines.back(); }
};

struct Rig {
  FakeServos servos;
  FakeStore store;
  CaptureOutput out;
  arm::ArmController ctl{servos, store, out};
  uint32_t now = 1000;
  // Every control tick's pose, recorded by run().
  std::vector<std::pair<uint32_t, arm::Pose>> trace;

  explicit Rig(bool begin = true) {
    if (begin) ctl.begin(now);
  }

  std::string send(const char* cmd) {
    char buf[arm::config::kLineBufferSize];
    std::strncpy(buf, cmd, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';
    out.lines.clear();
    ctl.handleLine(buf, now);
    return out.last();
  }

  void advance(uint32_t ms) {
    for (uint32_t i = 0; i < ms; ++i) {
      ++now;
      ctl.update(now);
      if (now % arm::config::kControlPeriodMs == 0) trace.emplace_back(now, ctl.pose());
    }
  }

  // Runs until the controller is idle again. Returns elapsed ms.
  uint32_t runUntilIdle(uint32_t limitMs = 120000) {
    const uint32_t start = now;
    while (ctl.mode() != arm::ArmController::Mode::kIdle && now - start < limitMs) advance(1);
    return now - start;
  }
};
