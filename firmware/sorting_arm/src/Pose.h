// =============================================================================
//  Pose.h — a joint-space configuration of the arm (one angle per servo).
// =============================================================================
#pragma once

#include "config.h"

namespace arm {

struct Pose {
  float j[kNumJoints];  // degrees, indexed by arm::Joint
};

inline Pose makePose(float base, float shoulder, float elbow, float gripper) {
  Pose p;
  p.j[kBase] = base;
  p.j[kShoulder] = shoulder;
  p.j[kElbow] = elbow;
  p.j[kGripper] = gripper;
  return p;
}

// True if `deg` is inside the configured mechanical range of `joint`.
inline bool jointInRange(uint8_t joint, float deg) {
  return deg >= config::kJointMinDeg[joint] && deg <= config::kJointMaxDeg[joint];
}

inline bool poseInRange(const Pose& p) {
  for (uint8_t i = 0; i < kNumJoints; ++i) {
    if (!jointInRange(i, p.j[i])) return false;
  }
  return true;
}

inline float clampJoint(uint8_t joint, float deg) {
  if (deg < config::kJointMinDeg[joint]) return config::kJointMinDeg[joint];
  if (deg > config::kJointMaxDeg[joint]) return config::kJointMaxDeg[joint];
  return deg;
}

inline Pose clampPose(const Pose& p) {
  Pose out;
  for (uint8_t i = 0; i < kNumJoints; ++i) out.j[i] = clampJoint(i, p.j[i]);
  return out;
}

// Round to the nearest whole degree (used for reporting and EEPROM storage).
inline int roundDeg(float deg) {
  return deg >= 0.0f ? static_cast<int>(deg + 0.5f) : -static_cast<int>(-deg + 0.5f);
}

}  // namespace arm
