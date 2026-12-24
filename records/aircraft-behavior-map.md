# Aircraft behavior map

Use this page to trace an observed behavior to code and decide what evidence would resolve
a question. The tailsitter paths below refer to `advanced/flight` at `6d104acb12`.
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
| Wheel feedback and frame conversion | [Wheel control](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_att_control/FixedwingAttitudeControl.cpp#L385-L432) reads body Z. [Fixed-wing rates](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_rate_control/FixedwingRateControl.cpp#L361-L370) map body rates to `(-Z, Y, X)` on a tailsitter. | Open check with `FW_W_EN` active. Apply isolated body X and Z rates in a test and compare wheel damping against airplane yaw. Check signs before attributing poor tracking to gains. |
| Vertical takeoff and pitch-over | [VTOL takeoff](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/navigator/vtol_takeoff.cpp) or [mission](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/navigator/mission.cpp) → [heading gate](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/navigator/TransitionHeadingSettling.hpp) → [tailsitter](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/vtol_att_control/tailsitter.cpp) | Compare rapid heading crossings, sustained alignment and estimator resets. Record `MIS_YAW_TMT` behavior and actual transition start. Exercise a direct pilot request separately. |
| Hover stabilization | [Attitude](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/mc_att_control/mc_att_control_main.cpp) → [motor gains](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/lib/rate_control/HoverRollGains.hpp) and [surface gains](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_rate_control/FixedwingRateControl.cpp) → allocation | Compare `hover_motor_gains`, `hover_surface_gains`, rate error, trim and saturation at hover entry and exit. Test inherited and explicit gains, integral reset and locked elevons. |
| Cruise and pitch control | [Lateral and longitudinal controller](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_lateral_longitudinal_control/FwLateralLongitudinalControl.cpp) → attitude and rate control | Check track versus airplane yaw in crosswind. Compare TECS and direct pitch commands with a nonzero offset. Confirm the offset is applied once. |
| Back-transition | [Tailsitter](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/vtol_att_control/tailsitter.cpp) → [transition task](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/flight_mode_manager/tasks/Transition/FlightTaskTransition.cpp) and [pitch control](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_rate_control/FixedwingRateControl.cpp) | Measure pitch lead, altitude change, cross-track drift and handoff speed. Distinguish pitch plus speed, elapsed vertical wait and total timeout. An invalid XY velocity flag skips the speed test. Compare path correction on and off and interrupt position control. |
| Quadchute | [Frame-aware attitude limits](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/vtol_att_control/tailsitter.cpp) → [VTOL checks](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/vtol_att_control/vtol_type.cpp) | In simulation, cross `VT_FW_QC_P` and `VT_FW_QC_R` separately in both directions. Verify trigger reason and resulting mode in forward flight and through transitions. |
| Repeat takeoff | [Feasibility checker](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/navigator/MissionFeasibility/FeasibilityChecker.cpp#L314-L360) → mission progression | Compare a second takeoff after a valid landing against a second takeoff without one. Check mission acceptance separately from actual landing completion. |
| Hover collection | [Generator](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/mc_autotune_attitude_control/mc_autotune_attitude_control.cpp) → [applied reference](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/msg/HoverExcitation.msg) → [ULog topics](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/logger/logged_topics.cpp) | Join by run ID and sequence. Compare requested, limited and total rate setpoints, clipping, gaps and stop reason. A request acknowledgement alone cannot establish that excitation was applied. |

## Run the existing checks

From the PX4 root on the reviewed flight source, use [PX4 unit test filtering](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/docs/en/test_and_ci/unit_tests.md#L165-L172).
Run one command per affected component. Check that the named suite actually ran.

| Command | Scope | Local host evidence |
|---|---|---|
| `make tests TESTFILTER=RunwayTakeoffRotation` | [Velocity projection and confirmation](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_mode_manager/runway_takeoff/RunwayTakeoffRotationTest.cpp) | 17 passed |
| `make tests TESTFILTER=VtolRunwayStart` | [Pre-arm qualification and resets](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_mode_manager/runway_takeoff/VtolRunwayStartTest.cpp) | 18 passed |
| `make tests TESTFILTER=TransitionHeadingSettling` | [Dwell, wrap and invalid samples](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/navigator/TransitionHeadingSettlingTest.cpp) | 3 passed |
| `make tests TESTFILTER=PositionSmoothing` | [Trajectory progression](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/lib/motion_planning/PositionSmoothingTest.cpp) | 5 passed |

The local results came from directly compiling these C++ sources with GoogleTest 1.14
in WSL using an existing SITL board header. The source files matched `6d104acb12`.
The table lists PX4's normal test entry points. The full PX4 test runner was not executed.

### Simulation and field evidence

With the [MAVSDK dependencies and simulator](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/docs/en/test_and_ci/integration_testing_mavsdk.md)
ready, an existing smoke test is available from the PX4 root.

```sh
test/mavsdk_tests/mavsdk_test_runner.py test/mavsdk_tests/configs/sitl.json --speed-factor 10 --model tailsitter --case 'Fly VTOL mission'
```

The [test](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/test/mavsdk_tests/test_vtol_mission.cpp) loads a [generic VTOL mission](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/test/mavsdk_tests/vtol_mission.plan)
and waits for disarm. A Penn AiR runway scenario still needs a suitable model, route,
ground-contact behavior and explicit checks for the touchdown sequence above.
This review did not run SITL or a physical flight.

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
