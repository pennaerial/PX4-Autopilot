# Low-altitude settling with fixed RTK

An eligible tailsitter can briefly stop descending so PX4 has more time
to correct its position. **Place the VTOL Land waypoint at the surveyed
DLZ center.** The position controller keeps aiming at that waypoint.
This feature supplies no heading or yaw-rate command. Normal yaw control
and weathervaning follow the existing flight settings.

The feature ships disabled. It requires both a fresh fixed RTK solution
and recent GNSS position fusion by the active estimator. If either is
missing, the original landing sequence applies. Losing either condition
ends the pause on the next check for the rest of that descent.
PX4 still handles pilot intervention, emergency braking and failsafes.

## Setup

Use automatic tailsitter VTOL Land option 2 or 3. Set the
[mission parameters](../src/modules/navigator/module.yaml) before the mission.
Keep `EKF2_LOG_VERBOSE=1` (the default on this branch) for the GNSS
aid report. Missing reports prevent the pause. The enable switch and
six tuning values replace the earlier dock heading settings.

| Parameter | Default | Range | What it controls |
|---|---:|---:|---|
| `MIS_LSET_EN` | 0 | 0 or 1 | Set to 1 to allow a single settling pause. |
| `MIS_LSET_ALT` | 1.17 m | 0.8–5 m | Height at which to decide whether to brake. |
| `MIS_LSET_RAD` | 0.25 m | 0–1.2192 m | Maximum horizontal distance from the landing waypoint. |
| `MIS_LSET_VEL` | 0.12 m/s | 0.01–2 m/s | Maximum horizontal speed, combining north and east. |
| `MIS_LSET_TILT` | 25° | 0–45° | Maximum tilt from upright for accumulating stable time. |
| `MIS_LSET_T` | 0.7 s | 0–10 s | Continuous time within all three limits. Zero accepts the first stable sample. |
| `MIS_LSET_TOUT` | 6 s | 0–30 s | Maximum pause request. Zero prevents a pause. |

The tilt threshold only decides when the aircraft counts as settled.
**25° is an experimental setting.** It does not limit attitude or establish
how much tilt the landing gear can tolerate. A tilted aircraft can still
touch down after timeout. Set the thresholds using measured support and
attitude data before considering flight use.

## What happens on approach

1. [Navigator](../src/modules/navigator/mission_base.cpp) grants permission
   for the matching LAND setpoint after the existing upper settling step
   completes successfully. A timeout in that earlier step, precision
   landing, active ROI, pending resume alignment or RTL excludes this pause.
   The upper settling logic is unchanged.
2. On entering LAND and throughout the approach,
   [FlightTaskAuto](../src/modules/flight_mode_manager/tasks/Auto/FlightTaskAuto.cpp)
   checks eligibility, the estimator and RTK. No late entry if LAND
   starts at or below the brake height. Below 0.60 m it releases the
   pause. Height is relative to the landing waypoint with a smaller
   valid ground distance taking precedence. A wrong waypoint altitude
   or range can change when braking starts.
3. At the first downward crossing of the brake height, skip the pause if
   already within the position, horizontal speed and tilt limits for
   the required time. Otherwise request zero vertical velocity through
   PX4's normal smoothing. Actual height depends on braking distance.
   The aircraft does not climb back to a fixed altitude.
4. During the pause, leaving any limit restarts the stability timer.
   The separate timeout starts once and never restarts. Meeting the dwell
   requirement or reaching the deadline releases the pause. Even if the
   waypoint is unreachable, the assist requests no retry, climb, mission
   change or go-around. Smoothing can delay the physical response.
5. A pilot landing nudge, invalid navigation data, control gap, estimator
   reset, lost permission, RTK loss or failsafe cancels assistance for
   the rest of that descent. If initialization fails on entry to LAND
   or during descent, the Auto task discards the stable time immediately.
   [FlightModeManager](../src/modules/flight_mode_manager/FlightModeManager.cpp)
   skips the task update on that cycle. Valid samples returning on the
   same LAND cannot restart settling. A subsequent landing after a valid
   non-landing task update can use the feature again.

## What counts as RTK

The [gate](../src/modules/flight_mode_manager/tasks/Auto/LowAltitudeSettling.hpp)
checks the [GPS output](../src/modules/sensors/vehicle_gps_position/VehicleGPSPosition.cpp)
that feeds [EKF2](../src/modules/ekf2/EKF2.cpp). A connected RTK-capable
receiver alone cannot enable a pause.

- Require a recent `vehicle_gps_position` with
  [RTK Fixed](../msg/SensorGps.msg) (type 6), valid NED velocity and
  a nonzero device ID. Reject a missing message, ordinary 3D, float,
  extrapolated, blended or unidentified output, receiver system errors
  and detected jamming or spoofing. Allow up to 500 ms for the report
  and its sample timestamp when supplied.
- Require [estimator flags](../msg/EstimatorStatusFlags.msg) no older
  than 2 s indicating GNSS position aiding with no GNSS fault, dead
  reckoning or fake/constant position. In multi-EKF mode use the healthy
  primary from the [selector](../msg/EstimatorSelectorStatus.msg) with
  the same age limit. Read both flags and the GNSS aid report from this
  instance. The report's embedded estimator ID must match.
- Require both a fresh [GNSS position aid report](../msg/EstimatorAidSource2d.msg)
  and a nonzero `time_last_fuse` no older than 750 ms. A single rejected
  measurement can pass this check while the last good update is recent.
  Continued rejection, missing reports or a stalled fusion timestamp
  cannot sustain a pause. Receiver or estimator faults still cancel
  immediately.
- Require valid global references, local position, velocity and attitude,
  with local and attitude samples no older than 250 ms. The receiver's
  fix type and estimator flags cannot establish survey accuracy or
  prove that every individual observation was fused.

### Why use the last fusion time

On this branch `cs_gnss_pos` indicates intended aiding.
[GNSS position control](../src/modules/ekf2/EKF/aid_sources/gnss/gps_control.cpp)
uses [horizontal position fusion](../src/modules/ekf2/EKF/position_fusion.cpp).
A rejected innovation leaves the previous fusion time unchanged, even
when new reports arrive. This path does not set the generic
`reject_hor_pos` flag. A reset to GNSS can also refresh the timestamp,
so local estimator reset counters independently cancel settling.

The 750 ms cutoff is an engineering choice. In 18 earlier local SITL
logs from `2026-12-30-dock-landing`, the GNSS aid reports during LAND
arrived every 100 ms. The maximum age at the following report was
262.5 ms, measured as the next report timestamp minus the preceding
`time_last_fuse`. The extra time accommodates estimator delay and
isolated misses. These traces used ordinary 3D GPS and had no rejected
position innovations. Check this timing on the intended RTK receiver
before flight.

See the [behavior map](aircraft-behavior-map.md#low-altitude-rtk-settling)
for ULog signals. Recheck the actual pose after touchdown. A centered
waypoint cannot guarantee the dock faces a particular direction or
that either rover can drive.

## Verification

[Unit tests](../src/modules/flight_mode_manager/tasks/Auto/LowAltitudeSettlingTest.cpp)
cover the fix types, stale data, estimator selection and faults, timing
boundaries, changing thresholds, interruption, timeout and late entry.
[Functional tests](../src/modules/flight_mode_manager/tasks/Auto/LandingRecenterTest.cpp)
publish synthetic uORB inputs to the actual Auto flight task. They check
that ordinary GPS matches the disabled descent and yaw, missing Navigator
permission prevents the pause, and fixed RTK permits a pause with a
horizontal correction and a nonzero weathervane rate. Dropping to float
restores descent even if fixed RTK then returns. Additional cases
exercise a primary estimator switch, loss of fusion while the receiver
still reports fixed RTK, and invalid position or velocity during LAND.
The tests deliberately omit `update()` when initialization fails.

Run in a configured PX4 test tree.

```sh
cmake --build build/px4_sitl_test --target unit-LowAltitudeSettling functional-LandingRecenter unit-PositionSmoothing unit-VtolLandSettling unit-TransitionHeadingSettling unit-BackTransitionPitchTrim
ctest --test-dir build/px4_sitl_test --output-on-failure -R '^(functional-LandingRecenter|unit-(LowAltitudeSettling|VtolLandSettling|TransitionHeadingSettling|PositionSmoothing|BackTransitionPitchTrim))$'
```

All 62 tests passed across the six targets. The functional suite also
passed 100 consecutive runs. The SITL, `ark_fpv_vtol` and
`px4_fmu-v6c_pennair_advanced` builds generated all seven defaults above.
The ARM builds used 96.60% and 97.09% flash respectively. Both linkers
warned of a load segment with read, write and execute permissions.

The tests exercise control logic and setpoints. No closed-loop RTK
flight, hardware timing, wind envelope, physical touchdown or payload
clearance has been validated for this revision. Earlier dock-turn
simulation results used a different controller and do not apply.
