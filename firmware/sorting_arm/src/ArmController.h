// =============================================================================
//  ArmController.h — UART command interpreter + motion supervisor.
// -----------------------------------------------------------------------------
//  Hardware is reached only through the three small interfaces below, so the
//  exact same controller runs on the Arduino (sorting_arm.ino) and on a PC in
//  the unit tests and the simulator (firmware/test, firmware/sim).
//
//  The protocol is documented in docs/protocol.md.
// =============================================================================
#pragma once

#include "Calibration.h"
#include "SortSequencer.h"
#include "SyncMove.h"

namespace arm {

class ServoDriver {
 public:
  virtual void write(uint8_t joint, float angleDeg) = 0;

 protected:
  ~ServoDriver() {}
};

class CalibrationStore {
 public:
  virtual bool load(uint8_t* buf, size_t len) = 0;
  virtual bool save(const uint8_t* buf, size_t len) = 0;

 protected:
  ~CalibrationStore() {}
};

class Output {
 public:
  virtual void writeLine(const char* line) = 0;

 protected:
  ~Output() {}
};

class ArmController {
 public:
  enum class Mode : uint8_t { kIdle, kMoving, kSorting };

  ArmController(ServoDriver& servos, CalibrationStore& store, Output& out)
      : servos_(servos), store_(store), out_(out) {}

  // Loads calibration (EEPROM, else defaults), parks at HOME and pushes the
  // pose to the servo driver. Call once from setup().
  void begin(uint32_t nowMs);

  // Executes one command line. The buffer is modified (tokenised in place).
  void handleLine(char* line, uint32_t nowMs);

  // Call from loop() as often as possible; runs the 50 Hz control tick.
  void update(uint32_t nowMs);

  // ---- introspection (used by tests and the simulator) ---------------------
  Mode mode() const { return mode_; }
  const Pose& pose() const { return pose_; }
  const Calibration& calibration() const { return cal_; }
  uint16_t sortedCount(Bin b) const { return sorted_[b]; }
  uint8_t speedPercent() const { return speedPercent_; }
  bool calibrationFromStore() const { return calFromStore_; }

 private:
  static constexpr uint8_t kMaxTokens = 7;

  // Both take strings stored in flash on AVR (ARM_PSTR, see pgm.h).
  void replyP(const char* flashLine);
  void replyfP(const char* flashFmt, ...);
  void writeServos();
  void startMove(const Pose& target, uint32_t nowMs);
  void startSort(Bin bin, uint32_t nowMs);
  float speedScale() const { return speedPercent_ / 100.0f; }

  void cmdStatus();
  void cmdPose();
  void cmdMove(char** tok, uint8_t n, uint32_t nowMs);
  void cmdJog(char** tok, uint8_t n, uint32_t nowMs);
  void cmdGrip(char** tok, uint8_t n, uint32_t nowMs);
  void cmdGoto(char** tok, uint8_t n, uint32_t nowMs);
  void cmdSort(char** tok, uint8_t n, uint32_t nowMs);
  void cmdSpeed(char** tok, uint8_t n);
  void cmdVerbose(char** tok, uint8_t n);
  void cmdCal(char** tok, uint8_t n);
  void cmdStop();

  ServoDriver& servos_;
  CalibrationStore& store_;
  Output& out_;

  Calibration cal_ = Calibration::defaults();
  bool calFromStore_ = false;
  Pose pose_{};
  Mode mode_ = Mode::kIdle;
  SyncMove move_;
  SortSequencer seq_;
  uint8_t lastReportedStep_ = 0xFF;
  uint32_t lastTickMs_ = 0;
  uint8_t speedPercent_ = config::kDefaultSpeedPercent;
  bool verbose_ = false;
  uint16_t sorted_[kNumBins] = {0, 0, 0};
};

}  // namespace arm
