# Aircraft behavior map

Use this page to trace an observed behavior to code and decide what evidence would resolve
a question. Baseline tailsitter paths refer to `advanced/flight` at `6d104acb12`.
The settled VTOL Land section covers the approach added by PR #9.
See the [modification inventory](px4-modifications.md) for branch comparisons and rationale.
**Open checks are proposed experiments.** No entry here establishes flight readiness.

## Choose the landing path first

Look at the uploaded mission item, actual vehicle mode and effective `NAV_FORCE_VT`.
[Navigator](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/navigator/mission_base.cpp#L512-L522) can rewrite a Land item
to VTOL Land when the vehicle is in fixed-wing mode or transitioning to it.
[The force setting](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/navigator/navigator_params.c#L176)
defaults to enabled. The mission plan alone cannot identify which controller ran.

| Observed path | Follow in order | What to verify |
|---|---|---|
| Horizontal landing | Land retained in fixed-wing mode → [fixed-wing mode selection](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_mode_manager/FixedWingModeManager.cpp#L428-L448) → approach → flare → wheel steering → rollout | A valid previous setpoint selects straight-in guidance. Otherwise the approach is circular. Compare runway elevation and takeoff elevation during [flare](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_mode_manager/FixedWingModeManager.cpp#L1475-L1518). `FW_LND_TD_TIME` drives a timed constraint when enabled. It cannot confirm contact. |
| VTOL Land from forward flight | [Move to landing point](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/navigator/mission_base.cpp#L619-L704) → [back-transition trigger](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/navigator/mission_block.cpp#L319-L336) → hover → reposition → descent | With positive speed and deceleration, the trigger radius uses horizontal speed squared divided by twice `VT_B_DEC_MSS`. Compare trigger distance, handoff speed, horizontal error at descent start, hover duration and touchdown error. The trigger alone cannot establish a settled hover. |
| Land already in hover | [Auto task](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/flight_mode_manager/tasks/Auto/FlightTaskAuto.cpp) → [trajectory smoother](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/lib/motion_planning/PositionSmoothing.cpp) → [multicopter land detector](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/land_detector/MulticopterLandDetector.cpp) | Compare commanded and measured vertical motion as XY lag grows. Check altitude lag separately. The [descent test](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/lib/motion_planning/PositionSmoothingTest.cpp#L111-L137) exercises the reference generator only. |
| Abort or go-around | [Abort status](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_mode_manager/FixedWingModeManager.cpp#L293-L315) → [Navigator handling](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/navigator/mission_base.cpp#L868-L910) | In simulation, compare automatic and operator requests before and during flare. During flare, the status gate still accepts operator aborts and inhibits automatic ones. Record the resulting mode, climb and loiter target. |

### Home updates during back transition

When `home_position.update_count` advances, [Navigator](../src/modules/navigator/mission_base.cpp)
checks [whether the active item has a position](../src/modules/navigator/mission_block.cpp).
During `DO_VTOL_TRANSITION`, compare `position_setpoint_triplet.current.alt` in meters
above mean sea level before and after the update. It should retain the approach target.
An ordinary relative waypoint should still follow a new home altitude.

The [host test](../src/modules/navigator/MissionHomeAltitudeTest.cpp) changes home from
36.53 m to 35.20 m above mean sea level. On [the original firmware](https://github.com/pennaerial/PX4-Autopilot/commit/acc7d96a58826f32ebf39dfde5c5426b88e4f821)
the transition target fell from 66.53 m to 35.20 m. With the [backport](https://github.com/pennaerial/PX4-Autopilot/commit/e1a4d40cd2692704a021bef23c126474d94f9e4c)
it stayed at 66.53 m. The separate 30 m relative waypoint case produced 65.20 m on
both versions. Run `make tests TESTFILTER=MissionHomeAltitude` to repeat these checks.
The test injects the home update directly. Sensor-driven SITL and flight verification remain open.

### Settled VTOL Land approaches (Param1 2 or 3)

For a simple `MAV_CMD_NAV_VTOL_LAND` item (85), inspect Param1 in the uploaded mission.
[Mission transfer](../src/modules/mavlink/mavlink_mission.cpp) preserves options 2 and 3
on readback. Options 0 and 1 follow the legacy path and option 1 reads back as 0.

For options 2 and 3, trace [Navigator](../src/modules/navigator/mission_base.cpp) from
multicopter entry to the correction waypoint and then to the original LAND item. Option 2
holds entry altitude. Option 3 can descend toward a floor referenced to the planned
touchdown altitude. The [settling gate](../src/modules/navigator/VtolLandSettling.hpp)
requires overlapping position and velocity evidence during normal approach. At timeout,
Navigator holds the aircraft's current altitude while it continues toward the pad. It
starts LAND only with a fresh position inside the landing radius, skipping the speed
and dwell requirements. [Multicopter landing control](../src/modules/flight_mode_manager/tasks/Auto/FlightTaskAuto.cpp)
continues to correct drift toward the original pad coordinates during descent.

Measure both multicopter-entry-to-LAND and entry-to-touchdown. Record horizontal error
and speed at handoff, whether the settling gate or the position-only fallback completed, and touchdown error.
For a timeout outside the radius, check the commanded altitude from timeout to handoff
and verify LAND keeps the pad coordinates. Check that Hold/resume starts a fresh dwell.
The [landing validation record](vtol-land-updated.md) distinguishes the current fallback
from the earlier timeout tests. The [recorded Flight 198 route](vtol-land-updated.md#tailsitter)
triggered a simulated geofence before the correction phase. The synthetic comparison route
exercises the correction under different conditions.

### Inward dock alignment

The [setup and evidence](inward-dock.md) cover the pad survey, body axes,
wind limits and timing. To diagnose an unexpected touchdown heading, check
these signals in order.

1. In [Mission](../src/modules/navigator/mission.cpp), inspect the VTOL Land
   item and [eligibility](../src/modules/navigator/mission_base.cpp). On LAND,
   compare `navigator_mission_item.dock_yaw_setpoint_timestamp` with
   `position_setpoint_triplet.current.timestamp`. Matching nonzero values
   permit an attempt during descent. Check the individual setpoint timestamp,
   since the triplet has a separate publication time. Navigator leaves
   the mission yaw free.
2. [FlightTaskAuto](../src/modules/flight_mode_manager/tasks/Auto/FlightTaskAuto.cpp)
   runs the [weathervane](../src/lib/weather_vane/WeatherVane.cpp) first.
   Confirm `WV_EN`, Auto Mission, armed multicopter tailsitter, no transition
   or failsafe, no ROI and no pilot landing adjustment. A finite mission yaw
   or inactive weathervane prevents assistance.
3. Subtract the landing waypoint and the signed center offsets from
   `vehicle_local_position.x/y` in the same local NED frame. Compare the
   horizontal distance with `MIS_DOCK_RAD`. Check velocity, height, tilt
   and estimator reset counters in the [assist](../src/modules/flight_mode_manager/tasks/Auto/InwardDockYaw.hpp).
   The [footprint check](../src/modules/flight_mode_manager/tasks/Auto/DockClearance.hpp)
   uses the latest offset and surveyed pad axes.
4. Check the first downward crossing of 1.17 m above the waypoint or the
   smaller valid range. Review the preceding second of horizontal speed,
   current tilt and pad offset. During the optional pause,
   `trajectory_setpoint.velocity[2]` approaches zero in NED while XY still
   targets the landing waypoint. A zero command does not imply zero
   measured motion. Compare `vehicle_local_position.vz` and `vx/vy`.
   Commands are smoothed, so the logged flat interval can be shorter than
   the 6 s limit or the 11 s total limit after a turn starts.
5. During an eligible free-yaw LAND, a finite `trajectory_setpoint.yaw`
   with zero yaw rate shows the moving dock reference. A weathervane turn
   has free yaw and passes through the ordinary `trajectory_setpoint.yawspeed`.
   Inspect actual heading and `vehicle_angular_velocity.xyz[2]` separately.
   Add 180° to upright body heading and wrap to get the dock bearing.
   On completion or timeout, look for resumed descent on the same LAND
   item. An active quiet turn can retain only the measured heading.
   With wind demand, yaw is free.
   A gust, reset, manual nudge or return inside the radius can release yaw.
   Verify rover clearance again at rest.

[Unit tests](../src/modules/flight_mode_manager/tasks/Auto/InwardDockYawTest.cpp)
exercise drift, wind priority, one-shot timeout, estimator faults and the final heading. The [landing tests](../src/modules/navigator/VtolLandSettlingTest.cpp)
cover the preceding settle phase. Both [board builds and local simulations](inward-dock.md#verification)
are separate from hardware validation.

### Open check for horizontal touchdown

The [VTOL detector](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/land_detector/VtolLandDetector.cpp#L55-L72) returns
`!_armed` for landed in fixed-wing mode. [Mission completion](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/navigator/mission_block.cpp#L103-L106)
waits for `landed`. [Commander](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/commander/Commander.cpp#L2281-L2306)
also gates normal landing disarm on mission state, previous takeoff, landing detection and
the configured delay. The [runway start exception](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/records/vtol-runway-takeoff.md)
only changes takeoff entry. **An armed tailsitter remaining in fixed-wing mode cannot
complete the normal Land sequence through this detector.**

A regression scenario should capture physical contact in the simulator, wheel rollout,
`vehicle_land_detected.landed`, `mission_result.finished`, arming state and disarm reason
on one timeline. Record a manual disarm, kill, mode change or end of simulation separately.
Stopping at contact leaves the rest of the sequence untested.

## Trace the rest of the flight

The last column gives the next observable check. Test results are listed separately below.

| Behavior | Code path and dependency | Check |
|---|---|---|
| Horizontal takeoff | [Stationary start](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_mode_manager/runway_takeoff/VtolRunwayStart.hpp) → [runway state machine](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_mode_manager/runway_takeoff/RunwayTakeoff.cpp) → [rotation](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_mode_manager/runway_takeoff/RunwayTakeoffRotation.hpp) | Verify one-use qualification across arming. Compare forward and cross-runway motion, stale GPS and ramp timing. Confirm pitch demand and climbout separately. |
| Steering and differential thrust | [Runway signal](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/msg/FixedWingRunwayControl.msg) → [takeoff heading demand](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_att_control/FixedwingAttitudeControl.cpp#L270-L309) → [tailsitter torque routing](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/vtol_att_control/tailsitter.cpp#L455-L500) → [allocation](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/control_allocator/ControlAllocator.cpp) | Trace yaw error to torque and left/right motor output. Check the takeoff contribution clears at climbout. Confirm wheel direction independently during landing. |
| Wheel feedback and frame conversion | [Wheel control](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_att_control/FixedwingAttitudeControl.cpp#L385-L432) reads body Z. [Fixed-wing rates](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_rate_control/FixedwingRateControl.cpp#L361-L370) map body rates to `(-Z, Y, X)` on a tailsitter. | [Host diagnostic](#tailsitter-frame-checks) found a wheel feedback axis mismatch. Review before changing gains. |
| Vertical takeoff and pitch-over | [VTOL takeoff](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/navigator/vtol_takeoff.cpp) or [mission](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/navigator/mission.cpp) → [heading gate](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/navigator/TransitionHeadingSettling.hpp) → [tailsitter](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/vtol_att_control/tailsitter.cpp) | Compare rapid heading crossings, sustained alignment and estimator resets. Record `MIS_YAW_TMT` behavior and actual transition start. Exercise a direct pilot request separately. |
| Hover stabilization | [Attitude](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/mc_att_control/mc_att_control_main.cpp) → [motor gains](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/lib/rate_control/HoverRollGains.hpp) and [surface gains](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_rate_control/FixedwingRateControl.cpp) → allocation | Compare `hover_motor_gains`, `hover_surface_gains`, rate error, trim and saturation at hover entry and exit. Test inherited and explicit gains, integral reset and locked elevons. |
| Cruise and pitch control | [Lateral and longitudinal controller](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_lateral_longitudinal_control/FwLateralLongitudinalControl.cpp) → attitude and rate control | Check track versus airplane yaw in crosswind. Compare TECS and direct pitch commands with a nonzero offset. Confirm the offset is applied once. |
| Back-transition | [Tailsitter](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/vtol_att_control/tailsitter.cpp) → [transition task](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/flight_mode_manager/tasks/Transition/FlightTaskTransition.cpp) and [pitch control](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_rate_control/FixedwingRateControl.cpp) | Measure pitch lead, altitude change, cross-track drift and handoff speed. Distinguish pitch plus speed, elapsed vertical wait and total timeout. An invalid XY velocity flag skips the speed test. Compare path correction on and off and interrupt position control. |
| Quadchute | [Frame-aware attitude limits](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/vtol_att_control/tailsitter.cpp) → [VTOL checks](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/vtol_att_control/vtol_type.cpp) | In simulation, cross `VT_FW_QC_P` and `VT_FW_QC_R` separately in both directions. Verify trigger reason and resulting mode in forward flight and through transitions. |
| Repeat takeoff | [Feasibility checker](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/navigator/MissionFeasibility/FeasibilityChecker.cpp#L314-L360) → mission progression | Compare a second takeoff after a valid landing against a second takeoff without one. Check mission acceptance separately from actual landing completion. |
| Hover collection | [Generator](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/mc_autotune_attitude_control/mc_autotune_attitude_control.cpp) → [applied reference](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/msg/HoverExcitation.msg) → [ULog topics](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/logger/logged_topics.cpp) | Join by run ID and sequence. Compare requested, limited and total rate setpoints, clipping, gaps and stop reason. A request acknowledgement alone cannot establish that excitation was applied. |

### Additive back-transition pitch trim

The [timed pitch ramp and lateral correction](../src/modules/vtol_att_control/tailsitter.cpp) still set the attitude target. The [rate controller](../src/modules/fw_rate_control/FixedwingRateControl.cpp) adds a positive pitch command after airspeed scaling and before checking remaining integral margin. Neither [trim eligibility](../src/modules/fw_rate_control/BackTransitionPitchTrim.hpp) nor the fade reads `VT_B_PATH_EN`. The [older research implementation](https://github.com/pennaerial/PX4-Autopilot/blob/c7ad7da2e0/src/modules/vtol_att_control/tailsitter.cpp#L389) skips its own trim controller when path steering is enabled.

For a valid hover-frame quaternion, clamp the normalized body X projection onto local down to [0, 1] before taking the inverse sine. Divide the angle by `VT_B_ADD_FADE`, clamp to [0, 1] and apply smoothstep to scale `VT_B_ADD_TRIM`. A residual can remain at the normal handoff near −15°. The controller drops the addition when it observes exit, failure, reset or lost eligibility. It cannot retract an already published sample.

The [rate controller](../src/modules/fw_rate_control/FixedwingRateControl.cpp) reads attitude once per tailsitter rate cycle. The fixed-wing trim fade and additive pitch offset share that sample. A new attitude arriving between calculations stays pending for the next cycle. Without a new sample, the ordinary fade holds its scale and the offset still checks the original sample time.

The rate controller requires attitude and rate control, matching back-transition states, measured attitude and rate target ages of at most 100 ms, and direct VTOL status at most 1.5 s old. Both `vehicle_status` and `vehicle_control_mode` must report armed. Each must have a nonzero timestamp no later than now and at most 1 s old, allowing two nominal [Commander publication intervals](../src/modules/commander/Commander.cpp#L1931-L1945). Losing either check suppresses the offset alone. It can return immediately when all checks pass.

With the Commander checks and shared attitude sample applied to `c08512a7e3`, the Advanced FMU-v6c and default SITL builds passed. All ten [trim unit tests](../src/modules/fw_rate_control/BackTransitionPitchTrimTest.cpp) passed, including independent timestamp loss and recovery, the 1 s boundary and conflicting arming states. Both Commander tests failed on the unmodified helper.

All seven [tailsitter functional tests](../src/modules/fw_att_control/TailsitterFrameTest.cpp) passed. The new test publishes a second attitude after the ordinary fade updates. Previously the pitch offset changed from +0.20 to +0.10 immediately and the ordinary fade missed the update. Now both change on the next rate cycle. The test passed in 20 separate processes. In-process repetition fails during suite setup because the PX4 work queue is already running. The simulation runs below predate both changes. Timing under load and the response to message loss in flight remain unverified.

The configurable trim ceiling is now +0.80 with a zero default. The [range tests](../src/modules/fw_rate_control/BackTransitionPitchTrimTest.cpp) cover +0.30, +0.50, +0.80 and rejection above the ceiling. The ceiling bounds a normalized pitch command. It does not establish usable actuator margin or a flight-tested setting. The four runs below predate the increase from +0.30 and used at most +0.20.

Both Advanced FMU-v6c and default SITL built locally on `acc7d96a58` with this patch. Seven focused [host tests](../src/modules/fw_rate_control/BackTransitionPitchTrimTest.cpp) passed, including rounded horizontal attitude, bank and heading, fade bounds, stale inputs and abort before Commander updates. Parameter metadata checks on both targets confirmed a zero default and separate keys from research.

[Long-approach SITL logs](https://drive.google.com/drive/folders/14bsiSZr4JOWYSaPjLeZ-JsbUDmw2nwob) use mission 2755479958, landing Param1 3, 45° fade, P 0.05, I 0.10, D 0, stall scaling off and 5 ms delay. Wind blows west at 6.7056 m/s. The wind cases use a 30 s mission heading timeout override above the published 20 s limit. Back-transition timeout stays at 25 s.

| Run | Air | Path | Trim | Peak pitch rate in first 0.5 s [deg/s] | Handoff [s] | Exit groundspeed [m/s] | Contact miss [m] | Result |
|---|---|---|---|---|---|---|---|---|
| 01 | Still | Off | +0.20 | 275 | 10.87 | 4.91 | 0.10 | Finished and landed |
| 02 | Wind | Off | +0.20 | 216 | 12.92 | 8.21 | 18.19 | Early or hard contact |
| 03 | Wind | On | 0 | 37 | 12.43 | 2.87 | 0.23 | Early or hard contact |
| 04 | Wind | On | +0.20 | 218 | 11.89 | 3.10 | 2.40 | Early or hard contact |

The prior local trim implementation on the same base, mission, wind and physics completed a path-off landing 19.88 m from target after a 12.92 s handoff. Run 02 reproduced the handoff time but ended at 44.48° contact tilt versus 13.16° previously. The cause of the changed landing outcome remains unresolved.

Run 02 used the two-second wait after reaching pitch. The others met both pitch and speed gates. At 0.22–0.90 s in runs 03 and 04 the peak commanded body Y tilt from horizontal was 7.93° in both. Subtracting the pitch P and feedforward terms from virtual fixed-wing pitch torque gave median residuals near 0 and +0.20 respectively, before the delayed integral could engage. This estimate uses interpolated log samples. The two commands coexist, but actuator authority is shared. Run 04 reached a normalized servo limit and showed some unallocated torque. One trial per case leaves repeatability open. Repeat the comparison at a second entry speed and inspect saturation and contact tilt before flight consideration. No hardware or flight validation.

### Tailsitter frame checks

In forward flight, airplane roll is **−body Z**, pitch is **+body Y**, and yaw is **+body X**.
The [controller tests](../src/modules/fw_att_control/TailsitterFrameTest.cpp) exercise
the attitude and rate controllers through uORB messages. They check hover, a 45° transition,
level flight north and east, a right bank, command signs, gyro feedback, torque and the
conventional fixed-wing case. These checks run after a status update.

Separate host diagnostics with the flight controller sources at `6d104acb12` flagged two cases.

- **Wheel feedback.** With steering enabled, zero heading error, unit groundspeed scaling,
  proportional gain 0.5 and integral and feedforward gains zero, isolated ±0.4 rad/s
  inputs on body X or Y gave zero normalized wheel command. Body Z gave ∓0.20.
  The wheel rate loop therefore responds to airplane roll in this test. Verify whether
  this loop was active in the validated takeoff using the as-flown settings and logs.
  Ground-roll heading hold is a separate path.
- **First controller cycle.** With fixed-wing tailsitter status and level north attitude
  published together to a new controller, the first forward vector was down in NED,
  then north on the next sample. The [attitude controller](../src/modules/fw_att_control/FixedwingAttitudeControl.cpp)
  reads the cached tailsitter flag before refreshing vehicle status. Check startup ordering
  before attributing any flight effect to this observation.

The separate diagnostics used GoogleTest 1.14 and cached SITL support libraries.
The frame tests invoke controller cycles directly and cancel delayed callbacks.
The test target alone uses `-fno-access-control` to inspect internal attitude and step
controllers. The observations cover software signals only. Physical mounting, control
surface direction and flight behavior require independent verification.

### Back-transition turning

[TURN settings and mode selection](px4-modifications.md#optional-back-transition-turning)
apply only during the tailsitter transition from fixed wing to multicopter.
[Tailsitter](../src/modules/vtol_att_control/tailsitter.cpp) captures the current
position or land target once on entry to back transition in Auto Mission with
position control. It requires a valid previous point, a leg of at least 1 m and
a global reference. PATH has priority. Disabling the selected mode cancels the
correction for this transition. Changing modes cannot start steering halfway through.

The [TURN controller](../src/modules/vtol_att_control/BackTransitionTurn.hpp)
requires at least 15 m to target, 6 m/s horizontal groundspeed and a horizontal
nose projection of at least 0.5. Both heading and ground track must be within 60°
of the target bearing. An invalid rate or failed entry check leaves the nominal
attitude in place. Loss of mission or position control, invalid horizontal data,
position samples older than 250 ms, local reference changes or position, velocity
or heading resets cancel TURN and return directly to the nominal setpoint.

TURN adds a heading offset about local NED down, limited to ±35° from entry at up
to 5°/s. Half the ground-track error to the target sets the requested bank about
airplane forward (tailsitter −body Z), capped at ±6° before fading. The smaller
of two linear weights scales bank demand and heading slew. Groundspeed fades from
10 to 6 m/s and the nominal horizontal nose projection fades from 0.70 to 0.35.
There is no switch at 45° measured pitch. Below either lower threshold, inside
15 m or once the aircraft stops closing, TURN holds the heading offset and slews
bank toward zero without restarting. A slow bank rate can leave residual bank at
handoff. Cancellation and exit bypass the slew limit.

**Trim interaction.** The rotations preserve the commanded thrust tilt and leave
the nominal pitch ramp untouched. [Additive trim in PR #14](https://github.com/pennaerial/PX4-Autopilot/pull/14)
acts later on pitch torque. Its fade reads measured body X projected onto local
down. With perfect tracking of a wings-level pitch ramp, added bank multiplies
that projection by the cosine of bank. Heading alone leaves it unchanged.

**Verification.** The Advanced FMU-v6C and default SITL builds passed locally.
The [TURN unit tests](../src/modules/vtol_att_control/BackTransitionTurnTest.cpp)
cover selection, entry rejection, left and right limits, bank slew, release,
reset, heading wrap, thrust tilt and the trim projection. The existing
[frame](#tailsitter-frame-checks) and [heading](../src/modules/navigator/TransitionHeadingSettlingTest.cpp)
checks passed. To repeat the focused tests after configuring `px4_sitl_test`, run

```sh
ninja -C build/px4_sitl_test unit-BackTransitionTurn functional-TailsitterFrame unit-TransitionHeadingSettling
ctest --test-dir build/px4_sitl_test -R 'BackTransitionTurn|TailsitterFrame|TransitionHeadingSettling' --output-on-failure
```

A separate build combined TURN with [trim at c08512a7e3](https://github.com/pennaerial/PX4-Autopilot/blob/c08512a7e3154998c6d799b81e854934b5bdd2f0/src/modules/fw_rate_control/BackTransitionPitchTrim.hpp).
Both targets built, both features defaulted off and the same suites plus the
[trim tests](https://github.com/pennaerial/PX4-Autopilot/blob/c08512a7e3154998c6d799b81e854934b5bdd2f0/src/modules/fw_rate_control/BackTransitionPitchTrimTest.cpp) passed.
A host check of the combined functions
used 1,001 samples over a linear 10 s pitch-up from level to vertical, fixed
20 m/s north velocity, a target 100 m north and 100 m east or west, and rates
of 1, 5, 10 and 20°/s. Feeding commanded attitudes as measurements changed
the +0.20 trim output by at most 0.000615 versus nominal at 45° fade.
Disabled trim and failsafe returned zero. This synthetic check assumes perfect
tracking. Closed-loop performance and actuator margin remain open. Compare
pitch tracking, servo saturation, unallocated torque, cross-track error and
contact tilt with and without TURN in still air and crosswind before drawing
flight conclusions. No hardware or flight validation.

## Run the existing checks

The [Penn AiR checks workflow](../.github/workflows/pennair-checks.yml) runs the full `make tests` suite
once per PR update. It checks formatting on changed files so existing formatting issues
elsewhere do not fail the PR. Newline checks, module validation and ShellCheck run
separately. The workflow does not generate or upload coverage.

The [regression summary](../Tools/ci/check_pennair_tests.py) reads GoogleTest XML from
`build/px4_sitl_test/pennair-results/`. Every target branch requires PositionSmoothing.
PRs into `advanced/flight` require all five suites below and the case
`PositionSmoothingTest.landDescentProgressesWhileHorizontalReferenceIsFrozen`.
Other targets require the additional suites when their test sources are present.
Missing, unreadable or empty reports and failed or skipped cases fail the job.
Run `python3 Tools/ci/test_pennair_tests.py` to test the checker separately.

From the PX4 root on the reviewed flight source, use [PX4 unit test filtering](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/docs/en/test_and_ci/unit_tests.md#L165-L172).
Run one command per affected component. Check that the named suite actually ran.

| Command | Scope | Local host evidence |
|---|---|---|
| `make tests TESTFILTER=TailsitterFrame` | [Controller frame checks](#tailsitter-frame-checks) | 6 passed |
| `make tests TESTFILTER=RunwayTakeoffRotation` | [Velocity projection and confirmation](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_mode_manager/runway_takeoff/RunwayTakeoffRotationTest.cpp) | 17 passed |
| `make tests TESTFILTER=VtolRunwayStart` | [Pre-arm qualification and resets](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_mode_manager/runway_takeoff/VtolRunwayStartTest.cpp) | 18 passed |
| `make tests TESTFILTER=TransitionHeadingSettling` | [Dwell, wrap and invalid samples](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/navigator/TransitionHeadingSettlingTest.cpp) | 3 passed |
| `make tests TESTFILTER=PositionSmoothing` | [Trajectory progression](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/lib/motion_planning/PositionSmoothingTest.cpp) | 5 passed |

In WSL, `make -j11 tests` passed all 151 CTest entries on
[`advanced/flight` at `b8ee76a516`](https://github.com/pennaerial/PX4-Autopilot/commit/b8ee76a516b9324da5386feb2be91c90a851ea9c)
with the local frame test and its CMake registration. The table reports the individual
GoogleTest cases from that run. The checker also rejected a copy of the results missing
the frame report. GitHub-hosted execution remains unverified.

### Simulation and field evidence

With the [MAVSDK dependencies and simulator](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/docs/en/test_and_ci/integration_testing_mavsdk.md)
ready, an existing smoke test is available from the PX4 root.

```sh
test/mavsdk_tests/mavsdk_test_runner.py test/mavsdk_tests/configs/sitl.json --speed-factor 10 --model tailsitter --case 'Fly VTOL mission'
```

The [test](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/test/mavsdk_tests/test_vtol_mission.cpp) loads a [generic VTOL mission](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/test/mavsdk_tests/vtol_mission.plan)
and waits for disarm. A Penn AiR runway scenario still needs a suitable model, route,
ground-contact behavior and explicit checks for the touchdown sequence above.
The host suite includes SITL component checks. The MAVSDK flight mission and a physical flight remain unverified.

- **Local compilation.** Pixhawk Advanced and ARK VTOL packages passed size, board and
  revision checks at `00eef4271e`. [PR #10](https://github.com/pennaerial/PX4-Autopilot/pull/10) adds only instructions and CI to that
  flight tree. Both default profiles passed locally at `8736b29f4d`. These results cover
  packaging only.
- **Historical evidence.** The [December record](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/records/2026-12-05-firmware.md) identifies
  Flight 199 at `20193b0bfa` and distinguishes subsequent pitch-controller changes.
  Treat that observation as evidence for that revision only.
- **When recording a result**, link the exact revision, board, parameter snapshot,
  mission and ULog or test output. Include the relevant signal, measured result, acceptance
  criterion and any interruption. Mark missing evidence explicitly.
