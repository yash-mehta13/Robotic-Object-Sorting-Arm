// =============================================================================
//  config.h — compile-time configuration for the Robotic Object Sorting Arm
// -----------------------------------------------------------------------------
//  Everything that depends on the physical build (pins, servo pulse ranges,
//  mechanical joint limits, speed limits) lives here. Waypoints (where the arm
//  picks and where each bin is) are NOT here: they are calibrated by hand at
//  run time and stored in EEPROM — see Calibration.h and docs/calibration.md.
//
//  This header is deliberately free of <Arduino.h> so the motion core can be
//  compiled and unit-tested on a desktop machine.
// =============================================================================
#pragma once

#include <stdint.h>

namespace arm {

// ----------------------------------------------------------------------------
//  Kinematic layout: 4 servo joints (base, shoulder, elbow, gripper).
// ----------------------------------------------------------------------------
constexpr uint8_t kNumJoints = 4;

enum Joint : uint8_t {
  kBase = 0,      // MG995 — rotation about the vertical axis
  kShoulder = 1,  // MG995 — lift / lower
  kElbow = 2,     // SG90  — reach / extension
  kGripper = 3,   // SG90  — open / close
};

// Sorting targets. The vision host classifies objects as red/green/blue and
// sends 'R', 'G' or 'B'; each maps to one hand-calibrated bin.
constexpr uint8_t kNumBins = 3;

enum Bin : uint8_t {
  kBinRed = 0,
  kBinGreen = 1,
  kBinBlue = 2,
};

namespace config {

constexpr const char* kFirmwareVersion = "1.0.0";

// ---- UART -------------------------------------------------------------------
constexpr uint32_t kBaudRate = 115200;  // 8N1, newline-terminated ASCII
constexpr uint8_t kLineBufferSize = 64; // longest accepted command line

// ---- Servo wiring (Arduino UNO) --------------------------------------------
// Any digital pin works with the Servo library. Note that on the UNO the
// Servo library takes over Timer1, which disables analogWrite() on D9/D10.
constexpr uint8_t kServoPins[kNumJoints] = {3, 5, 6, 9};

// Pulse width (µs) that corresponds to 0° and 180° for each servo.
// 544/2400 are the Arduino Servo library defaults; trim per servo if needed.
constexpr uint16_t kPulseMinUs[kNumJoints] = {544, 544, 544, 544};
constexpr uint16_t kPulseMaxUs[kNumJoints] = {2400, 2400, 2400, 2400};

// ---- Mechanical safety limits (degrees) ------------------------------------
// Commands outside these ranges are rejected. Set them so that the linkage
// can never hit its own frame or the table.
constexpr uint8_t kJointMinDeg[kNumJoints] = {0, 15, 15, 10};
constexpr uint8_t kJointMaxDeg[kNumJoints] = {180, 165, 165, 110};

// ---- Motion limits ----------------------------------------------------------
// Peak joint speed in °/s at SPEED 100. These are well below the servos'
// no-load ratings (MG995 ≈ 300°/s, SG90 ≈ 600°/s) so that a 400 g payload is
// accelerated gently and the servos never saturate mid-move.
constexpr float kMaxSpeedDegPerS[kNumJoints] = {90.0f, 60.0f, 90.0f, 150.0f};

// Extra slow-down applied to every segment where the gripper holds an object.
constexpr float kLoadedSpeedScale = 0.6f;

constexpr uint8_t kDefaultSpeedPercent = 100;
constexpr uint8_t kMinSpeedPercent = 10;
constexpr uint8_t kMaxSpeedPercent = 100;

// ---- Timing -----------------------------------------------------------------
constexpr uint16_t kControlPeriodMs = 20;  // 50 Hz, one update per servo frame
constexpr uint16_t kMinMoveMs = 200;       // shortest non-zero move
constexpr uint16_t kGripDwellMs = 350;     // let the jaws settle on the object
constexpr uint16_t kReleaseDwellMs = 300;  // let the object drop clear
constexpr uint16_t kSettleDwellMs = 80;    // short pause between segments
constexpr uint16_t kAttachStaggerMs = 150; // spread servo inrush at power-up

// ---- Calibration storage ------------------------------------------------------
constexpr uint16_t kEepromAddress = 0;

}  // namespace config
}  // namespace arm
