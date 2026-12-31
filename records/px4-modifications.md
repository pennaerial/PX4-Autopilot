# Penn AiR changes to upstream PX4

Start here to find **what changed and why**. Use the [aircraft behavior map](aircraft-behavior-map.md)
to trace a command to its outputs and choose a check. A feature on one branch may be absent
from the aircraft. Match the firmware hash in the ULog to the source before using this inventory.

## Which code is on which branch?

The comparison starts at [PX4 release/1.17 commit 6737fe1c37](https://github.com/PX4/PX4-Autopilot/commit/6737fe1c3754a81a983b8f5aea6797b7d1669be6),
the parent of the first Penn AiR change. Using the earlier `v1.17.0` tag would include
upstream fixes. Both branches share the changes through [e2f87fcf9c](https://github.com/pennaerial/PX4-Autopilot/compare/6737fe1c3754a81a983b8f5aea6797b7d1669be6...e2f87fcf9cc03d518387d2f23a6360165c256e9d), then diverge.

| Reviewed ref | What to use it for |
|---|---|
| [`pennair-main` · b2af04da36](https://github.com/pennaerial/PX4-Autopilot/compare/6737fe1c3754a81a983b8f5aea6797b7d1669be6...b2af04da365253f4c625142fb4c7f2224171d563) | Default branch. General hardware, GPS, parameter snapshots and the shared tooling below. |
| [`advanced/flight` · 6d104acb12](https://github.com/pennaerial/PX4-Autopilot/compare/6737fe1c3754a81a983b8f5aea6797b7d1669be6...6d104acb1278585e4e16b917087d8148c8b1aa63) | Advanced Class flight source. Includes the runway, transition and hover changes below. The branch name alone says nothing about what flew. |
| [Flight-only commits](https://github.com/pennaerial/PX4-Autopilot/compare/e2f87fcf9cc03d518387d2f23a6360165c256e9d...6d104acb1278585e4e16b917087d8148c8b1aa63) · [default-only commits](https://github.com/pennaerial/PX4-Autopilot/compare/e2f87fcf9cc03d518387d2f23a6360165c256e9d...b2af04da365253f4c625142fb4c7f2224171d563) | Compare each tip to the shared ancestor. The two branches added the same CI and instruction files independently. |

## Common changes

| Area | Difference from upstream and reason | Check or limitation |
|---|---|---|
| Simulation | [Standard VTOL](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/ROMFS/px4fmu_common/init.d-posix/airframes/4004_gz_standard_vtol) sets `VT_ARSP_TRANS` to 7 m/s for simulated transition. [Airframe 4023](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/ROMFS/px4fmu_common/init.d-posix/airframes/4023_gz_pennair_quad_5in) adds the Penn AiR five-inch quad with its rotor layout and motor limits. | The quad needs its matching external Gazebo model. Neither configuration establishes tailsitter flight behavior. |
| Toolchain | [Python requirements](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/Tools/setup/requirements.txt) pin NumPy to 1.26.4 in place of an open lower bound to match the project setup. | Check dependency resolution in the build environment. |
| Builds and agent instructions | [Firmware workflow](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/.github/workflows/pennair-firmware.yml) builds Pixhawk FMUv6C and ARK FPV independently on branch pushes and PRs. [Agent instructions](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/CLAUDE.md) scope coding rules to this fork. | Each job selects the custom profile if present, otherwise the board default. Verify the selected target, revision and checksum. [Hosted runs](https://github.com/pennaerial/PX4-Autopilot/actions/workflows/pennair-firmware.yml) are separate from local builds. |

See the [lint audit](px4-lint-audit.md) for compiler coverage and a focused check for
ignored parameter reads. The [PR documentation check](../.github/PULL_REQUEST_TEMPLATE.md#penn-air-documentation)
explains when to update these records.

## Default branch additions

| Area | What changed and why | Evidence to check |
|---|---|---|
| Kakute H7 Mini | [Board initialization](https://github.com/pennaerial/PX4-Autopilot/blob/b2af04da365253f4c625142fb4c7f2224171d563/boards/holybro/kakuteh7mini/src/init.c) registers onboard NOR flash. The startup script mounts an existing LittleFS filesystem without formatting it. [MAVLink](https://github.com/pennaerial/PX4-Autopilot/blob/b2af04da365253f4c625142fb4c7f2224171d563/src/modules/mavlink/mavlink_log_handler.cpp) can derive UTC timestamps from log paths. The [logger](https://github.com/pennaerial/PX4-Autopilot/blob/b2af04da365253f4c625142fb4c7f2224171d563/src/modules/logger/util.cpp) lowers its fixed 50 MiB start threshold to 10% of capacity on small filesystems. | The free-space check also affects other small filesystems. [Board defaults](https://github.com/pennaerial/PX4-Autopilot/blob/b2af04da365253f4c625142fb4c7f2224171d563/boards/holybro/kakuteh7mini/init/rc.board_defaults) still set `SDLOG_BACKEND` to zero. Check mount, log creation, retrieval and low-space behavior separately. The two-board CI excludes Kakute. |
| GPS correction delivery | [GPS injection queue](https://github.com/pennaerial/PX4-Autopilot/blob/b2af04da365253f4c625142fb4c7f2224171d563/msg/GpsInjectData.msg) grows from 8 to 16 fragments for large RTCM epochs. The [driver](https://github.com/pennaerial/PX4-Autopilot/blob/b2af04da365253f4c625142fb4c7f2224171d563/src/drivers/gps/gps.cpp) bounds work per pass and counts complete, partial and failed writes. | Replay a fragmented epoch and check receiver delivery alongside the write counters. A successful write alone cannot establish an RTK fix. |
| Parameter provenance | [ARK quad](https://github.com/pennaerial/PX4-Autopilot/blob/b2af04da365253f4c625142fb4c7f2224171d563/params_history/12-14-26_qav_ark.params) and [Pixhawk 6C Mini](https://github.com/pennaerial/PX4-Autopilot/blob/b2af04da365253f4c625142fb4c7f2224171d563/params_history/12-14-26_x500_pixhawk6cmini.params) exports preserve vehicle settings. | Historical snapshots only. Confirm values against the relevant vehicle and flight log. |

## Advanced Class flight changes

The [tailsitter frame checks](aircraft-behavior-map.md#tailsitter-frame-checks) exercise
the fixed-wing controllers on the host and record open wheel and startup findings.
[CMake](../src/modules/fw_att_control/CMakeLists.txt) registers the frame suite only
for host testing with fixed-wing rate control enabled. The [PR checks](aircraft-behavior-map.md#run-the-existing-checks)
verify that the required suites ran. The test target leaves flight control code unchanged.

### Takeoff and guidance

- **Runway entry and rotation.** The upstream airborne bypass can skip the runway roll
  when a VTOL arms in fixed-wing mode. [VtolRunwayStart](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_mode_manager/runway_takeoff/VtolRunwayStart.hpp)
  retains a single qualified stationary start. [Rotation](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_mode_manager/runway_takeoff/RunwayTakeoffRotation.hpp)
  adds confirmed along-runway GPS speed alongside the airspeed trigger. `RWTO_ROT_SRC`,
  `RWTO_ROT_GSPD` and `RWTO_GSPD_TIME` govern the selection. Wind separates groundspeed
  from airspeed. See the [qualification and validation limits](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/records/vtol-runway-takeoff.md).
- **Ground steering.** The [mode manager](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_mode_manager/FixedWingModeManager.cpp)
  publishes takeoff roll and runway heading. [Attitude control](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_att_control/FixedwingAttitudeControl.cpp)
  adds bounded yaw-rate demand through `FW_W_HDG_P` and `FW_W_HDG_RMAX` when bank authority
  is limited. Differential thrust depends on `VT_FW_DIFTHR_EN` and actual actuator allocation.
  Landing wheel feedback follows a separate path.
- **Pitch and course.** [Longitudinal and lateral guidance](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_lateral_longitudinal_control/FwLateralLongitudinalControl.cpp)
  propagates the underspeed-protection request, restores `FW_PSP_OFF` on TECS pitch only,
  and compares track with airplane yaw. The mode manager also captures airplane heading
  on back-transition fallback. Direct pitch commands already represent aircraft attitude.

### Hover and transition

- **Hover motors and surfaces.** [Motor rate control](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/mc_rate_control/MulticopterRateControl.cpp)
  adds `MC_HOV_R_*` roll gains. [Surface rate control](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/fw_rate_control/FixedwingRateControl.cpp)
  separates steady-hover pitch and yaw (`FW_HOV_P_*`, `FW_HOV_Y_*`) from wing-borne gains,
  fades trim with attitude and uses separate integrators. Hover yaw uses the fixed-wing
  roll channel. Check `VT_ELEV_MC_LOCK` before interpreting surface demand.
  [Attitude feedback](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/mc_att_control/AttitudeControl/AttitudeControl.cpp) adds
  `MC_HOV_ROLL_I`, `MC_HOV_PITCH_I` and `MC_HOV_YAW_I` with allocation feedback.
- **Forward transition.** Crossing the accepted heading while still rotating can start
  pitch-over. [Navigator](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/navigator/mission_block.cpp) adds optional measured
  rate and dwell checks (`VT_F_YAWR_MAX`, `VT_F_YAW_DWELL`) to automatic alignment.
  A direct pilot request does not exercise this gate.
- **Back-transition.** The [tailsitter](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/vtol_att_control/tailsitter.cpp) extends
  the timed pitch ramp with a pitch lead bound, thrust floor and optional speed gate
  (`VT_B_PITCH_LEAD`, `VT_B_THR_MIN`, `VT_B_HOV_SPD`, `VT_B_SPD_WAIT`, `VT_B_TRANS_TOUT`).
  [Transition position control](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/flight_mode_manager/tasks/Transition/FlightTaskTransition.cpp)
  can tolerate climb through `VT_B_CLMB_MAX`. The surface controller adds `FW_BTRANS_P_*`
  pitch terms and `VT_B_STALL_SCL` scaling. Optional `VT_B_PATH_*` feedback counters
  drift against the captured mission leg. Roll and pitch quadchute checks use airplane
  attitude in fixed-wing flight. See the [December engineering checks](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/records/2026-12-05-firmware.md).
- **Descent and mission sequencing.** [Position smoothing](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/lib/motion_planning/PositionSmoothing.cpp)
  separates vertical progression from horizontal lag. [Auto](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/flight_mode_manager/tasks/Auto/FlightTaskAuto.cpp)
  applies `MPC_Z_ERR_MAX` so falling behind in XY need not freeze descent. [Mission feasibility](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/navigator/MissionFeasibility/FeasibilityChecker.cpp)
  allows another takeoff after a valid landing. Neither change supplies runway touchdown detection.

- **Tailsitter back-transition pitch trim.** The [fixed-wing rate controller](../src/modules/fw_rate_control/FixedwingRateControl.cpp) adds a [guarded pitch offset](../src/modules/fw_rate_control/BackTransitionPitchTrim.hpp) before the delayed integral checks command margin. The fixed-wing trim fade and pitch offset use the same attitude sample each cycle. Both Commander messages must be fresh and report armed for the offset to apply. [Parameters](../src/modules/fw_rate_control/module.yaml) are `VT_B_ADD_TRIM` (0 to +0.80, default 0) and `VT_B_ADD_FADE` (15° to 85°, default 45°). Old research keys `VT_B_TRIM`, `VT_B_FADE` and `VT_B_TR_EN` do not enable or configure this feature. Set the new trim explicitly to opt in. Recheck saved values before updating because values above +0.30 through +0.80 previously returned zero and now take effect. The existing ramp, gains, path steering, Navigator prediction and handoff remain unchanged. [Tests and SITL evidence](aircraft-behavior-map.md#additive-back-transition-pitch-trim) show concurrent steering and trim, a large entry pitch rate and unsuccessful crosswind landings.

### Home altitude during mission commands

[Navigator](../src/modules/navigator/mission_base.cpp) backports
[PX4 #26662](https://github.com/PX4/PX4-Autopilot/pull/26662). A home update during
a command without a position, including VTOL transition, leaves the previous, current
and next altitude targets intact. Navigator records the update immediately so the next
waypoint cannot apply it again. Items with a position keep their existing altitude handling.
See the [back-transition regression](aircraft-behavior-map.md#home-updates-during-back-transition).

### Optional back-transition turning

TURN steers a tailsitter toward the mission target captured at the start of back
transition. It is experimental and **off by default**. For a SITL comparison, set
these [parameters](../src/modules/vtol_att_control/module.yaml) in QGroundControl
before entering the transition. Check saved values when reusing a simulation profile.

| `VT_B_PATH_EN` | `VT_B_TURN_EN` | Lateral guidance |
|---|---|---|
| 0 | 0 | Nominal pitch-up attitude |
| 0 | 1 | TURN toward the captured target if entry checks pass |
| 1 | Either | Existing PATH correction relative to the captured leg |

`VT_B_TURN_RATE` limits how quickly TURN adds or removes bank in degrees per second.
The [controller](../src/modules/vtol_att_control/BackTransitionTurn.hpp) reads it at
entry. With sustained demand, moving from level to the 6° cap takes 0.6 s at the
10°/s default or 1.2 s at 5°/s. A slower setting also delays leveling. The 1–20°/s
range is a software constraint. Actual roll rate and ground track depend on the
aircraft. The heading offset has separate limits. Set `VT_B_TURN_EN` to 0 to
disable TURN. Leave PATH at 0 as well to disable both corrections.

TURN leaves the pitch ramp, thrust schedule, handoff criteria and landing sequence
in place. It has no dependency on additive pitch trim. See the
[guidance checks and trim interaction](aircraft-behavior-map.md#back-transition-turning).

### VTOL Land options

[PR #9](https://github.com/pennaerial/PX4-Autopilot/pull/9) adds two opt-in multicopter
approaches to [simple VTOL Land items](../src/modules/mavlink/mavlink_mission.cpp).
[Navigator](../src/modules/navigator/mission_base.cpp) holds multicopter entry altitude
for Param1 2 and allows descent toward a touchdown-relative floor for Param1 3. The
landing-specific radius, speed and dwell are independent of waypoint acceptance.
The [settling gate](../src/modules/navigator/VtolLandSettling.hpp) measures only time
supported by both sample streams. After timeout, the approach holds the current altitude
until a fresh position is inside the landing radius. LAND keeps the original horizontal
target during descent. Options 0 and 1 retain the legacy path and the new behavior begins
after back-transition.

The [landing record](vtol-land-updated.md) gives parameters and separates the current
fallback tests from the earlier [wind, floor entry, and legacy simulation cases](vtol-land-review-results.csv).
Native tests cover timing, estimator resets, level altitude capture, and position-only
handoff after timeout. The Pixhawk Advanced and ARK VTOL packages built at
[`7cc8f1d5a9`](https://github.com/pennaerial/PX4-Autopilot/commit/7cc8f1d5a988dc860650a9637b0c67c121c8c7c9)
predate the level timeout fallback. Hardware testing remains open.

### Inward-facing payload dock

Optional settling and dock alignment during vertical tailsitter mission descent.
[Navigator](../src/modules/navigator/mission_base.cpp) signals eligibility
by identifying the eligible LAND setpoint in the internal
[Navigator mission item](../msg/NavigatorMissionItem.msg).
[FlightTaskAuto](../src/modules/flight_mode_manager/tasks/Auto/FlightTaskAuto.cpp)
keeps the XY target and weathervane active. The [controller](../src/modules/flight_mode_manager/tasks/Auto/InwardDockYaw.hpp)
can request one pause near 1 m when the aircraft has drifted, is tilted
or is outside the surveyed radius. It can turn only during a quiet pause.
Wind immediately takes back yaw. The pause ends by 6 s, or by 11 s total
if a turn began. Expiry returns vertical speed to the normal landing
controller without a new mission item, retry, climb or go-around.
Pilot inputs, emergency braking and failsafes retain priority.

See [setup, parameter defaults and verification](inward-dock.md) before
enabling `MIS_DOCK_YAW` and the [behavior map](aircraft-behavior-map.md#inward-dock-alignment)
for logs. The option ships off. Board builds and simulated landings do
not establish real-aircraft stability or clearance in wind.

### Identification and hardware

- **Hover data collection.** [MC AutoTune](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/mc_autotune_attitude_control/mc_autotune_attitude_control.cpp)
  adds logging-only timed steps and sweeps (`MC_AT_EXC`, `MC_AT_SW_*`). The
  [waveform specification](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/README.md#penn-air-hover-collection-waveform) distinguishes
  chirps from fixed multisine. [MAVLink requests](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/mavlink/mavlink_receiver.cpp)
  and [RC input](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/rc_update/rc_update.cpp) feed guarded start and stop paths.
  [Attitude control](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/mc_att_control/mc_att_control_main.cpp) records the applied
  reference after limiting. [Logging](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/logger/logger.cpp) drains queued samples
  to distinguish requested excitation from what reached the controller.
- **Integration.** [QGC sweep buttons](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/boards/px4/fmu-v6c/pennair-hover-sweep.json) issue
  requests. [SITL MAVLink](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/mavlink/mavlink_main.cpp) binds explicit `lo`
  links to loopback. The [Pixhawk Advanced](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/boards/px4/fmu-v6c/pennair_advanced.px4board)
  and [ARK VTOL](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/boards/ark/fpv/vtol.px4board) profiles exclude the uXRCE-DDS client.
  ARK also removes selected diagnostics for space. Verify required modules per target.

## Separate development lines

Check the linked revisions before attributing an experiment to either maintained branch.

| Source | Distinction |
|---|---|
| [PR #5](https://github.com/pennaerial/PX4-Autopilot/pull/5) · `codex/gps-runway-rotation` | Earlier runway and controller work is in the flight history through `32dd7484e1`. The proposal targets `pennair-main`. |
| [`research/tailsitter-back-trim`](https://github.com/pennaerial/PX4-Autopilot/blob/ea959e5176151935f66ba7fcf11349dc7b75d835/src/lib/rate_control/BackTransition.hpp) · [`research/tailsitter-controls`](https://github.com/pennaerial/PX4-Autopilot/blob/c7ad7da2e00504a573479157c1a7c2d1d473bb2b/test/pennair/front-transition.md) | Research combines rate-aware back-transition (`VT_B_TR_EN`) with fixed-heading front transition (`VT_F_WIND_EN`). Its [checks](https://github.com/pennaerial/PX4-Autopilot/blob/c7ad7da2e00504a573479157c1a7c2d1d473bb2b/.github/workflows/pennair-tailsitter.yml) depend on branch-specific code. |
| [`tailsitter-hover-gains`](https://github.com/pennaerial/PX4-Autopilot/compare/96e2f636609bff70247b79b21d371898b87cbd75...28bee802711c65b93fab80cc1cae78f55e513ce6) | Separate port of hover surface gains based on `96e2f63660`. Its [unit tests](https://github.com/pennaerial/PX4-Autopilot/blob/28bee802711c65b93fab80cc1cae78f55e513ce6/src/modules/fw_rate_control/TailsitterHoverGainsTest.cpp) cover that implementation. |
| `main`, `px4-v1.18.0`, `release/1.17` | Upstream tracking or version baselines. The fork's `release/1.17` already includes the standard VTOL simulator change. Use the pinned comparison base above. |

The simulation work on `betterDroneModel`, the tooling on `advanced/firmware-ci` and the
hardware, GPS and setup work on `user/*` are grouped with the features above. For a different checkout, inspect `git rev-parse HEAD`
and `git diff --name-status 6737fe1c37 HEAD` on the 1.17 line. For a port, compare against
its own upstream ancestor first so version upgrades stay separate from Penn AiR work.
