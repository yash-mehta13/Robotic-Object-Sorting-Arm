// =============================================================================
//  SortSequencer.h — the pick-and-place cycle as a non-blocking state machine.
// -----------------------------------------------------------------------------
//  One sort cycle for bin b is a fixed list of segments between calibrated
//  waypoints (see docs/assets/pick-place-cycle.svg):
//
//     #  segment    target                gripper  carrying load?
//     0  APPROACH   PICK_APPROACH         open     no
//     1  DESCEND    PICK                  open     no
//     2  GRIP       (stay)                closed   no
//     3  LIFT       PICK_APPROACH         closed   yes
//     4  TRANSFER   <b>_APPROACH          closed   yes
//     5  LOWER      <b>_PLACE             closed   yes
//     6  RELEASE    (stay)                open     no
//     7  RETRACT    <b>_APPROACH          open     no
//     8  HOME       HOME                  open     no
//
//  Each segment is a SyncMove; the sequencer never blocks, so the UART stays
//  responsive (STOP works mid-cycle).
// =============================================================================
#pragma once

#include "Calibration.h"
#include "SyncMove.h"

namespace arm {

class SortSequencer {
 public:
  static constexpr uint8_t kNumSteps = 9;

  static const char* stepName(uint8_t step);

  void begin(const Calibration& cal, Bin bin, const Pose& current, float speedScale,
             uint32_t nowMs);

  // Writes the commanded pose for `nowMs` into `out`.
  // Returns true exactly once: on the call where the cycle completes.
  bool update(uint32_t nowMs, Pose& out);

  void abort() { active_ = false; }

  bool active() const { return active_; }
  Bin bin() const { return bin_; }
  uint8_t step() const { return step_; }
  // True while the gripper is closed on an object.
  bool holdingObject() const;

 private:
  struct Step {
    uint8_t waypoint;  // kHold = keep the arm where it is, only move the gripper
    bool gripClosed;
    bool loaded;       // carrying the payload -> slower
    uint16_t dwellMs;  // pause after the segment completes
  };
  static constexpr uint8_t kHold = 0xFF;

  Step stepAt(uint8_t index) const;
  void startStep(const Pose& from, uint32_t nowMs);

  const Calibration* cal_ = nullptr;
  Bin bin_ = kBinRed;
  float speedScale_ = 1.0f;
  uint8_t step_ = 0;
  bool active_ = false;
  bool dwelling_ = false;
  uint32_t dwellStartMs_ = 0;
  SyncMove move_;
};

}  // namespace arm
