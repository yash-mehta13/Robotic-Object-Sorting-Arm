// =============================================================================
//  SyncMove.h — synchronised multi-joint move between two poses.
// -----------------------------------------------------------------------------
//  Every joint is driven by the same normalised time-scaling s(t), so all four
//  servos start together, finish together and the arm follows a straight line
//  in joint space. s(t) is the quintic "smootherstep"
//
//        s(t) = 10 t^3 - 15 t^4 + 6 t^5,      t = elapsed / duration ∈ [0, 1]
//
//  which has zero velocity AND zero acceleration at both ends. That is what
//  keeps a 400 g payload from being jerked at the start or end of a segment.
//  The peak of ds/dt is 1.875, so the duration is chosen such that the joint
//  with the largest (distance / speed-limit) ratio just reaches its limit.
// =============================================================================
#pragma once

#include "Pose.h"

namespace arm {

class SyncMove {
 public:
  // Peak value of ds/dt for the smootherstep profile.
  static constexpr float kPeakVelocityFactor = 1.875f;

  // Normalised time-scaling, clamped to [0, 1].
  static float ease(float t);

  // Shortest duration (ms) that keeps every joint at or below
  // kMaxSpeedDegPerS * speedScale. Returns 0 when the poses are identical.
  static uint32_t planDurationMs(const Pose& from, const Pose& to, float speedScale);

  void start(const Pose& from, const Pose& to, uint32_t nowMs, uint32_t durationMs);

  // Commanded pose at `nowMs`. Safe across millis() roll-over.
  Pose sample(uint32_t nowMs) const;

  bool finished(uint32_t nowMs) const;

  const Pose& target() const { return to_; }
  uint32_t durationMs() const { return durationMs_; }

 private:
  Pose from_{};
  Pose to_{};
  uint32_t startMs_ = 0;
  uint32_t durationMs_ = 0;
};

}  // namespace arm
