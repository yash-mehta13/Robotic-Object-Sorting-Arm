# Motion control

The firmware turns a command such as `SORT R` into coordinated servo motion. Three ideas make that motion smooth and repeatable.

## 1. Every joint follows one shared time-scaling

A move from pose **q₀** to pose **q₁** (four joint angles each) is

```
q(t) = q₀ + (q₁ − q₀) · s(τ),     τ = t / T ∈ [0, 1]
```

and **all four joints use the same s(τ)**. Two things follow from that:

- the joints start together and arrive together (synchronised multi-axis motion)
- the arm follows a straight line in joint space, so the same two waypoints always produce the same path

## 2. The profile is jerk-limited

s(τ) is the quintic "smootherstep":

```
s(τ) = 10τ³ − 15τ⁴ + 6τ⁵
```

| | at τ = 0 | at τ = 1 | peak |
|---|---|---|---|
| position s | 0 | 1 | – |
| velocity ds/dτ | 0 | 0 | 1.875 at τ = ½ |
| acceleration d²s/dτ² | 0 | 0 | ±5.77 |

Velocity and acceleration are both zero at each end of every segment, so the payload is never jerked when a move starts or stops. A linear ramp would hit the servo with an instantaneous change in velocity instead.

## 3. The duration is set by the slowest joint

For each joint *i* with travel Δᵢ and speed limit vᵢ (°/s, from `config.h`), the peak speed of the profile is 1.875·Δᵢ/T. So the shortest duration that respects every limit is

```
T = max_i ( 1.875 · |Δᵢ| / (vᵢ · speed%) )        (and at least 200 ms)
```

The joint that needs the most time sets the pace. Every other joint gets slowed down to match it, which keeps all of them synchronised.

When the gripper is holding the object (lift, transfer, lower), speed% is multiplied by `kLoadedSpeedScale` = 0.6. That is the only payload-specific rule, and it's enough to keep a 400 g load from swinging.

## Result

The joint angles for one red cycle, recorded from the real firmware core by the simulator (`tools/plot_trajectory.py`):

![Sort cycle trajectory](assets/sort-cycle-trajectory.png)

Each segment is a smooth S-curve, every joint changes direction at the same instant, and the shaded segments with the object in the gripper are visibly slower. The unit tests check these properties automatically:

| Test | Checks |
|---|---|
| `all_joints_progress_in_lockstep` | every joint has the same fractional progress at all times |
| `sort_cycle_never_exceeds_joint_speed_limits` | the sampled velocity never exceeds vᵢ for any joint |
| `loaded_segments_are_slower` | lift takes 1 / 0.6 × as long as the equal-distance descend |
| `repeated_cycles_are_identical` | two cycles to the same bin produce identical trajectories |
| `sync_move_survives_millis_rollover` | correct after `millis()` wraps at about 49.7 days |

## Implementation notes

- `SyncMove` stores only the start pose, the end pose, the start time and the duration. It computes the pose from the elapsed time each tick, so errors never accumulate across ticks.
- Elapsed time is computed as `uint32_t(now − start)`, which stays correct when `millis()` wraps around.
- Updates run at 50 Hz, one per servo PWM frame. Updating faster wouldn't help because a hobby servo reads only one pulse every 20 ms.
- Floating point is fine on the ATmega328P at this rate: four joints × one polynomial per tick is a few hundred microseconds out of a 20 ms budget.
