#include "SortSequencer.h"

namespace arm {

constexpr uint8_t SortSequencer::kNumSteps;
constexpr uint8_t SortSequencer::kHold;

namespace {
const char* const kStepNames[SortSequencer::kNumSteps] = {
    "APPROACH", "DESCEND", "GRIP", "LIFT", "TRANSFER",
    "LOWER",    "RELEASE", "RETRACT", "HOME",
};
}  // namespace

const char* SortSequencer::stepName(uint8_t step) {
  return step < kNumSteps ? kStepNames[step] : "-";
}

SortSequencer::Step SortSequencer::stepAt(uint8_t index) const {
  const uint8_t binApproach = static_cast<uint8_t>(kWpBinApproachRed + bin_);
  const uint8_t binPlace = static_cast<uint8_t>(kWpBinPlaceRed + bin_);
  using namespace config;
  switch (index) {
    //                 waypoint         closed loaded dwell
    case 0: return Step{kWpPickApproach, false, false, kSettleDwellMs};
    case 1: return Step{kWpPick,         false, false, kSettleDwellMs};
    case 2: return Step{kHold,           true,  false, kGripDwellMs};
    case 3: return Step{kWpPickApproach, true,  true,  kSettleDwellMs};
    case 4: return Step{binApproach,     true,  true,  kSettleDwellMs};
    case 5: return Step{binPlace,        true,  true,  kSettleDwellMs};
    case 6: return Step{kHold,           false, false, kReleaseDwellMs};
    case 7: return Step{binApproach,     false, false, kSettleDwellMs};
    default: return Step{kWpHome,        false, false, 0};
  }
}

bool SortSequencer::holdingObject() const {
  return active_ && step_ >= 2 && step_ <= 5;
}

void SortSequencer::begin(const Calibration& cal, Bin bin, const Pose& current,
                          float speedScale, uint32_t nowMs) {
  cal_ = &cal;
  bin_ = bin;
  speedScale_ = speedScale;
  step_ = 0;
  dwelling_ = false;
  active_ = true;
  startStep(current, nowMs);
}

void SortSequencer::startStep(const Pose& from, uint32_t nowMs) {
  const Step s = stepAt(step_);
  Pose target = (s.waypoint == kHold) ? from : cal_->wp[s.waypoint];
  target.j[kGripper] = s.gripClosed ? cal_->gripClosed : cal_->gripOpen;
  target = clampPose(target);

  const float scale = speedScale_ * (s.loaded ? config::kLoadedSpeedScale : 1.0f);
  move_.start(from, target, nowMs, SyncMove::planDurationMs(from, target, scale));
}

bool SortSequencer::update(uint32_t nowMs, Pose& out) {
  if (!active_) return false;

  out = move_.sample(nowMs);
  if (!move_.finished(nowMs)) return false;

  // Segment reached its target: hold there for the step's dwell time.
  if (!dwelling_) {
    dwelling_ = true;
    dwellStartMs_ = nowMs;
  }
  if (nowMs - dwellStartMs_ < stepAt(step_).dwellMs) return false;

  dwelling_ = false;
  ++step_;
  if (step_ >= kNumSteps) {
    active_ = false;
    return true;
  }
  startStep(out, nowMs);
  return false;
}

}  // namespace arm
