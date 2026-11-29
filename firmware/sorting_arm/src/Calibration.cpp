#include "Calibration.h"

#include <string.h>

namespace arm {

namespace {

const char* const kWaypointNames[kNumWaypoints] = {
    "HOME",      "PICK_APPROACH", "PICK",    "R_APPROACH", "G_APPROACH",
    "B_APPROACH", "R_PLACE",      "G_PLACE", "B_PLACE",
};

constexpr uint8_t kMagic0 = 'S';
constexpr uint8_t kMagic1 = 'A';

uint8_t toByte(float deg) {
  const int d = roundDeg(deg);
  if (d < 0) return 0;
  if (d > 255) return 255;
  return static_cast<uint8_t>(d);
}

}  // namespace

Calibration Calibration::defaults() {
  // Placeholder layout (top view, base angle):
  //   pick station at 30°, red bin at 90°, green at 130°, blue at 170°.
  // See docs/assets/workspace-layout.svg.
  Calibration c;
  c.gripOpen = 40.0f;
  c.gripClosed = 85.0f;
  //                            base shoulder elbow gripper
  c.wp[kWpHome]             = makePose(90, 100, 90, c.gripOpen);
  c.wp[kWpPickApproach]     = makePose(30, 80, 100, c.gripOpen);
  c.wp[kWpPick]             = makePose(30, 55, 125, c.gripOpen);
  c.wp[kWpBinApproachRed]   = makePose(90, 85, 95, c.gripClosed);
  c.wp[kWpBinApproachGreen] = makePose(130, 85, 95, c.gripClosed);
  c.wp[kWpBinApproachBlue]  = makePose(170, 85, 95, c.gripClosed);
  c.wp[kWpBinPlaceRed]      = makePose(90, 65, 115, c.gripClosed);
  c.wp[kWpBinPlaceGreen]    = makePose(130, 65, 115, c.gripClosed);
  c.wp[kWpBinPlaceBlue]     = makePose(170, 65, 115, c.gripClosed);
  return c;
}

bool Calibration::valid() const {
  for (uint8_t w = 0; w < kNumWaypoints; ++w) {
    if (!poseInRange(wp[w])) return false;
  }
  return jointInRange(kGripper, gripOpen) && jointInRange(kGripper, gripClosed);
}

const char* waypointName(uint8_t wp) {
  return wp < kNumWaypoints ? kWaypointNames[wp] : "?";
}

bool waypointFromName(const char* name, uint8_t& wpOut) {
  for (uint8_t w = 0; w < kNumWaypoints; ++w) {
    if (strcmp(name, kWaypointNames[w]) == 0) {
      wpOut = w;
      return true;
    }
  }
  return false;
}

// CRC-8, polynomial 0x07 (ATM HEC), init 0x00.
uint8_t crc8(const uint8_t* data, size_t len) {
  uint8_t crc = 0;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; ++b) {
      crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07)
                         : static_cast<uint8_t>(crc << 1);
    }
  }
  return crc;
}

void serializeCalibration(const Calibration& cal, uint8_t* out) {
  size_t n = 0;
  out[n++] = kMagic0;
  out[n++] = kMagic1;
  out[n++] = kCalibVersion;
  for (uint8_t w = 0; w < kNumWaypoints; ++w) {
    for (uint8_t j = 0; j < kNumJoints; ++j) out[n++] = toByte(cal.wp[w].j[j]);
  }
  out[n++] = toByte(cal.gripOpen);
  out[n++] = toByte(cal.gripClosed);
  out[n] = crc8(out, n);
}

bool deserializeCalibration(const uint8_t* in, size_t len, Calibration& out) {
  if (len < kCalibBlobSize) return false;
  if (in[0] != kMagic0 || in[1] != kMagic1 || in[2] != kCalibVersion) return false;
  if (crc8(in, kCalibBlobSize - 1) != in[kCalibBlobSize - 1]) return false;

  Calibration c;
  size_t n = 3;
  for (uint8_t w = 0; w < kNumWaypoints; ++w) {
    for (uint8_t j = 0; j < kNumJoints; ++j) c.wp[w].j[j] = in[n++];
  }
  c.gripOpen = in[n++];
  c.gripClosed = in[n++];
  if (!c.valid()) return false;
  out = c;
  return true;
}

}  // namespace arm
