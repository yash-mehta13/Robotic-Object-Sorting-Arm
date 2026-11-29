#include "SyncMove.h"

namespace arm {

constexpr float SyncMove::kPeakVelocityFactor;

float SyncMove::ease(float t) {
  if (t <= 0.0f) return 0.0f;
  if (t >= 1.0f) return 1.0f;
  return t * t * t * (t * (t * 6.0f - 15.0f) + 10.0f);
}

uint32_t SyncMove::planDurationMs(const Pose& from, const Pose& to, float speedScale) {
  if (speedScale <= 0.0f) speedScale = 0.01f;
  float longestS = 0.0f;
  float largestDelta = 0.0f;
  for (uint8_t i = 0; i < kNumJoints; ++i) {
    float delta = to.j[i] - from.j[i];
    if (delta < 0.0f) delta = -delta;
    if (delta > largestDelta) largestDelta = delta;
    const float seconds =
        delta * kPeakVelocityFactor / (config::kMaxSpeedDegPerS[i] * speedScale);
    if (seconds > longestS) longestS = seconds;
  }
  if (largestDelta < 0.05f) return 0;  // nothing to do
  uint32_t ms = static_cast<uint32_t>(longestS * 1000.0f + 0.999f);
  if (ms < config::kMinMoveMs) ms = config::kMinMoveMs;
  return ms;
}

void SyncMove::start(const Pose& from, const Pose& to, uint32_t nowMs, uint32_t durationMs) {
  from_ = from;
  to_ = to;
  startMs_ = nowMs;
  durationMs_ = durationMs;
}

Pose SyncMove::sample(uint32_t nowMs) const {
  const uint32_t elapsed = nowMs - startMs_;  // unsigned maths survives roll-over
  if (durationMs_ == 0 || elapsed >= durationMs_) return to_;
  const float s = ease(static_cast<float>(elapsed) / static_cast<float>(durationMs_));
  Pose p;
  for (uint8_t i = 0; i < kNumJoints; ++i) {
    p.j[i] = from_.j[i] + (to_.j[i] - from_.j[i]) * s;
  }
  return p;
}

bool SyncMove::finished(uint32_t nowMs) const {
  return durationMs_ == 0 || (nowMs - startMs_) >= durationMs_;
}

}  // namespace arm
