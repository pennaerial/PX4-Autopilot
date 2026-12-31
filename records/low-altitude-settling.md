# Low-altitude settling with fixed RTK

An eligible tailsitter can briefly stop descending so PX4 has more time
to correct its position. **Place the VTOL Land waypoint at the surveyed
DLZ center.** The position controller keeps aiming at that waypoint.
This feature supplies no heading or yaw-rate command. Normal yaw control
and weathervaning follow the existing flight settings.

The feature ships disabled. Without a fresh fixed RTK solution the
aircraft follows the original landing sequence. If RTK drops out during
a pause, the pause ends on the next check and cannot restart on that
descent. PX4 still handles pilot intervention, emergency braking and
failsafes.

## Setup

Use automatic tailsitter VTOL Land option 2 or 3. Set the
[mission parameters](../src/modules/navigator/module.yaml) before the mission.
The enable switch and six tuning values replace the earlier dock heading
settings. Existing dock settings have no effect.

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
   the rest of that descent. Recovery of the fix does not rearm it.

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
  than 2 s indicating GNSS position aiding with no GNSS fault, horizontal
  position rejection, dead reckoning or fake/constant position. In
  multi-EKF mode use the healthy primary from the
  [selector](../msg/EstimatorSelectorStatus.msg) with the same age limit.
- Require valid global references, local position, velocity and attitude,
  with local and attitude samples no older than 250 ms. The receiver's
  fix type and estimator flags cannot establish survey accuracy or
  prove that every individual observation was fused.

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
restores descent even if fixed RTK then returns.

Run in a configured PX4 test tree.

```sh
cmake --build build/px4_sitl_test --target unit-LowAltitudeSettling functional-LandingRecenter unit-PositionSmoothing unit-VtolLandSettling unit-TransitionHeadingSettling unit-BackTransitionPitchTrim
ctest --test-dir build/px4_sitl_test --output-on-failure -R '^(functional-LandingRecenter|unit-(LowAltitudeSettling|VtolLandSettling|TransitionHeadingSettling|PositionSmoothing|BackTransitionPitchTrim))$'
```

All 51 tests passed across the six targets. The functional suite also
passed 100 consecutive runs. The SITL, `ark_fpv_vtol` and
`px4_fmu-v6c_pennair_advanced` builds generated all seven defaults above.
The ARM builds used 96.58% and 97.07% flash respectively. Both linkers
warned of a load segment with read, write and execute permissions.

The tests exercise control logic and setpoints. No closed-loop RTK
flight, hardware timing, wind envelope, physical touchdown or payload
clearance has been validated for this revision. Earlier dock-turn
simulation results used a different controller and do not apply.
