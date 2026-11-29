// =============================================================================
//  Calibration.h — hand-taught waypoints for the pick-and-place cycle.
// -----------------------------------------------------------------------------
//  The arm is taught by jogging it to each position and storing the joint
//  angles ("CAL HERE <name>", see docs/calibration.md). A sort cycle only ever
//  moves between these stored poses, which is why every cycle for a given bin
//  repeats at the same positions.
//
//  The defaults below are placeholders for a MeArm-style layout. They are
//  meant to get you started — re-teach them on your own build.
// =============================================================================
#pragma once

#include <stddef.h>

#include "Pose.h"

namespace arm {

enum Waypoint : uint8_t {
  kWpHome = 0,         // parked, out of the camera's view
  kWpPickApproach,     // hovering above the pick spot
  kWpPick,             // jaws around the object
  kWpBinApproachRed,   // hovering above each bin ...
  kWpBinApproachGreen,
  kWpBinApproachBlue,
  kWpBinPlaceRed,      // ... and lowered into it
  kWpBinPlaceGreen,
  kWpBinPlaceBlue,
  kNumWaypoints,
};

struct Calibration {
  Pose wp[kNumWaypoints];
  float gripOpen;    // gripper angle with the jaws open
  float gripClosed;  // gripper angle that holds an object firmly

  static Calibration defaults();

  const Pose& binApproach(Bin b) const { return wp[kWpBinApproachRed + b]; }
  const Pose& binPlace(Bin b) const { return wp[kWpBinPlaceRed + b]; }

  // True when every stored angle is inside the configured joint limits.
  bool valid() const;
};

// "HOME", "PICK_APPROACH", "R_PLACE", ... (as used by the CAL commands).
const char* waypointName(uint8_t wp);
bool waypointFromName(const char* name, uint8_t& wpOut);

// ---- EEPROM image ---------------------------------------------------------
// Layout: 'S' 'A' <version> <36 joint angles, 1 byte each> <grip open>
//         <grip closed> <CRC-8 of all previous bytes>
constexpr uint8_t kCalibVersion = 1;
constexpr size_t kCalibBlobSize = 3 + kNumWaypoints * kNumJoints + 2 + 1;

uint8_t crc8(const uint8_t* data, size_t len);
void serializeCalibration(const Calibration& cal, uint8_t* out /* kCalibBlobSize */);
// Returns false (and leaves `out` untouched) if the image is missing, from
// another firmware version, corrupted, or contains out-of-range angles.
bool deserializeCalibration(const uint8_t* in, size_t len, Calibration& out);

}  // namespace arm
