// =============================================================================
//  Robotic Object Sorting Arm — Arduino UNO firmware
// -----------------------------------------------------------------------------
//  4-DOF servo arm (base, shoulder, elbow, gripper) that picks an object from a
//  fixed pick station and drops it into one of three hand-calibrated bins.
//
//    PC / vision host ──UART 115200 8N1──▶ ArduinoUNO ──50 Hz PWM──▶ 4 servos
//
//  This file only adapts the hardware-independent core in src/ to the board:
//    * Serial  -> LineReader -> ArmController::handleLine()
//    * ArmController -> ServoDriver -> Servo::writeMicroseconds()
//    * Calibration   -> CalibrationStore -> EEPROM
//
//  Protocol reference: docs/protocol.md
//  Calibration guide : docs/calibration.md
// =============================================================================
#include <EEPROM.h>
#include <Servo.h>

#include "src/ArmController.h"
#include "src/LineReader.h"

using namespace arm;

// ---- Servo output -----------------------------------------------------------
class HardwareServos : public ServoDriver {
 public:
  void write(uint8_t joint, float angleDeg) override {
    servos_[joint].writeMicroseconds(toMicroseconds(joint, angleDeg));
  }

  // Attach one servo at a time. The pulse width was already set by
  // ArmController::begin() (Servo accepts writes before attach()), so each
  // servo powers up straight into the HOME pose instead of jumping to 90°.
  // Staggering the attaches spreads the start-up current of the four servos.
  void attachAll() {
    for (uint8_t j = 0; j < kNumJoints; ++j) {
      servos_[j].attach(config::kServoPins[j], config::kPulseMinUs[j], config::kPulseMaxUs[j]);
      delay(config::kAttachStaggerMs);
    }
  }

 private:
  static uint16_t toMicroseconds(uint8_t joint, float deg) {
    const float span = config::kPulseMaxUs[joint] - config::kPulseMinUs[joint];
    return static_cast<uint16_t>(config::kPulseMinUs[joint] + span * deg / 180.0f + 0.5f);
  }

  Servo servos_[kNumJoints];
};

// ---- Calibration persistence -----------------------------------------------
class EepromStore : public CalibrationStore {
 public:
  bool load(uint8_t* buf, size_t len) override {
    for (size_t i = 0; i < len; ++i) buf[i] = EEPROM.read(config::kEepromAddress + i);
    return true;  // validity (magic, version, CRC) is checked by the caller
  }
  bool save(const uint8_t* buf, size_t len) override {
    for (size_t i = 0; i < len; ++i) EEPROM.update(config::kEepromAddress + i, buf[i]);
    return true;
  }
};

// ---- Serial replies -----------------------------------------------------------
class SerialOutput : public Output {
 public:
  void writeLine(const char* line) override { Serial.println(line); }
};

// Globals live in static storage (zero-initialised before the constructors
// run), which the Servo "write before attach" trick above relies on.
HardwareServos gServos;
EepromStore gStore;
SerialOutput gOutput;
ArmController gArm(gServos, gStore, gOutput);
LineReader gReader;

void setup() {
  Serial.begin(config::kBaudRate);
  gArm.begin(millis());  // load calibration, set HOME pulse widths, print READY
  gServos.attachAll();
}

void loop() {
  while (Serial.available() > 0) {
    switch (gReader.feed(static_cast<char>(Serial.read()))) {
      case LineReader::kLine:
        gArm.handleLine(gReader.line(), millis());
        break;
      case LineReader::kOverflow:
        gOutput.writeLine("ERR LINE_TOO_LONG");
        break;
      case LineReader::kNone:
        break;
    }
  }
  gArm.update(millis());
}
