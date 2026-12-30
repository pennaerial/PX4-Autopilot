# Inward-facing payload dock

A tailsitter landing near the pad edge can leave the rover without room to
reverse. Navigator can request one turn while hovering above the landing point
so the side with tag 21 faces toward pad center. The feature is **off by
default**. Its only output is an aircraft heading. It neither authorizes rover
movement nor controls the winch.

## Set up a simulation

Use a normal automatic mission with a simple VTOL Land item (command 85) and
Param1 2 or 3. Use a tailsitter with the dock opposite upright body X. Check
that mounting assumption before interpreting a heading. The approach and
[back-transition turn](px4-modifications.md#optional-back-transition-turning)
are separate from this maneuver.

| Parameter | Default | Meaning |
|---|---|---|
| `MIS_DOCK_YAW` | 0 | 0 keeps the existing behavior. 1 enables one hover alignment. All other values skip it. |
| `MIS_DOCK_N` | 0 m | Signed north distance from the landing waypoint to surveyed pad center. South is negative. |
| `MIS_DOCK_E` | 0 m | Signed east distance from the landing waypoint to surveyed pad center. West is negative. |

Set these [parameters](../src/modules/navigator/module.yaml) before starting.
They apply to every eligible landing. For a waypoint at pad center, leave
both offsets at zero. If the waypoint is 0.90 m **south** of center, set
`MIS_DOCK_N` to **+0.90 m**. An aircraft hovering exactly over that waypoint
will request upright heading south so the dock faces north. The aircraft
still aims to land on the original waypoint.

The [calculation](../src/modules/navigator/InwardDockYaw.hpp) subtracts the
center offsets from the estimated aircraft position relative to the waypoint
in the local north/east frame. The upright heading is `atan2(east, north)`.
This cannot detect a shared GNSS bias, correct a bad survey or guarantee a
particular resting position. Wind can move the aircraft after the decision.

## How the turn ends

| Stage | Condition and action |
|---|---|
| Enter | Only an armed tailsitter in multicopter Auto Mission, after ordinary position settling. Skip RTL, failsafe, transition, precision landing, active ROI, conflicting resume alignment and landed states. |
| Choose | Wait up to 4 s after the first settled sample for horizontal speed ≤0.15 m/s. Skip below 4 m above planned touchdown or if the estimated position is within 0.25 m of center when choosing. |
| Turn once | Latch the bearing. Require heading error below 10° and heading rate at most 10°/s for 0.4 s with the position dwell satisfied. Losing position evidence resets heading dwell without extending the 11 s turn deadline. |
| Continue | Pass the settled bearing into LAND. Never recompute it during descent. Mode changes or cancellations after handoff do not request a second turn. |
| Cancel | Drop an unfinished request on timeout, invalid estimates, stale samples, relevant estimator resets, override or a different mission item. A resumed mission starts a new approach. |

The additional wait is bounded to 4 s plus 11 s, subject to Navigator's
update interval. **There is no unconditional descent deadline.** On cancellation
[Navigator](../src/modules/navigator/mission_base.cpp) returns to the existing
[position checks](../src/modules/navigator/VtolLandSettling.hpp). After timeout,
the aircraft can remain at approach altitude if a fresh position inside the
landing radius is unavailable. A yaw timeout cannot force it to descend there.
See the [signals to inspect](aircraft-behavior-map.md#inward-dock-alignment).

## Verification

The [dock tests](../src/modules/navigator/InwardDockYawTest.cpp) exercise
heading geometry, slow-down and turn deadlines, conflicting modes, lost
position dwell, resets, stale samples and mission replacement. The
[landing gate tests](../src/modules/navigator/VtolLandSettlingTest.cpp)
also exercise the transition back to the normal position-only fallback.

The PR source at [`49143efae7`](https://github.com/pennaerial/PX4-Autopilot/commit/49143efae7259465ebe330a56ab24f183a85c608) built for `px4_sitl_default` on
`advanced/flight` at `ee138e2c1d`. Four registered CTest suites passed.
To repeat after configuring `px4_sitl_test` and its test dependencies, run

```sh
cmake --build build/px4_sitl_test --target unit-InwardDockYaw unit-VtolLandSettling unit-TransitionHeadingSettling unit-PositionSmoothing
ctest --test-dir build/px4_sitl_test --output-on-failure -R '^unit-(InwardDockYaw|VtolLandSettling|TransitionHeadingSettling|PositionSmoothing)$'
```

### Straight-approach simulation

The supplied Apollo XI run 05 settings require `VT_B_ADD_TRIM=0.40` and
`VT_B_ADD_FADE=45` from [the separate trim change](https://github.com/pennaerial/PX4-Autopilot/pull/14).
For the flight runs only, the same Navigator tree was applied to Apollo XI
`c08512a7e3` in a local checkout. The PR contains no trim changes. These
flights do not test the steering interaction on the current target branch.

The saved 30 m approach used VTOL Land option 3, steady wind, mission
`2755479958` and Penn AiR's continuous-extended simulator at `1947ac4cfc`.
The approach coordinates stayed fixed. Moving the surveyed center relative
to the waypoint deliberately reproduces difficult off-center geometry.
The measured miss is from the waypoint at first contact. The dock bearing
uses the final second of the ground trace. Each row represents one flight.

For the south, southeast and west cases, the pad center was respectively
(+0.90, 0), (+0.33528, −0.89916) and (0, +0.90) m north/east of the unchanged
landing point. The wind bearings point **toward** the direction of flow.
The simulator imported the run 05 settings alone. It applied its standard
arming and failure detector settings (`CBRK_VTOLARMING`, `FD_FAIL_P`,
`FD_FAIL_R`) and magnetic declination for Zürich (`EKF2_MAG_DECL`).
The other 716 entries matched the logged initial values.

| Target | Wind | Distinct requests | Request to LAND [s] | Contact [s] | Miss [cm] | Dock [°] | Both paths | Plane margin [mm] |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| South, off | Calm | 0 | — | 77.7 | 2.6 | 198.5 | 0/4 | 69 |
| Center | Calm | 0 | — | 79.1 | 2.3 | 198.0 | 4/4 | 762 |
| South | Calm | 1 | 4.80 | 83.8 | 1.6 | 359.4 | 4/4 | 171 |
| Southeast | 5 kn to 106° | 1 | 7.70 | 86.5 | 9.9 | 296.9 | 3/4 | -82 |
| West | 5 kn to 286° | 1 | 7.90 | 87.1 | 10.2 | 79.9 | 4/4 | 2 |
| Center | 7 kn to 196° | 1 | 7.60 | 85.5 | 12.9 | — | Rejected | — |

**Both paths** counts waiting corners with a delivery path followed by a
capture path in the original v4 planner. The four checks reuse one resting
pose per flight. They measure geometry, without simulating rover motion,
camera tracking, winching or aircraft support. **Plane margin** is the
smallest gap between the modeled airframe box and the pad boundary. Below
35 mm the planner flags the landing separately. Negative means overhang.

A could leave in all 12 corner checks across the three offset flights with
alignment enabled. B could reach the dock in 11. The southeast waiting corner
conflicted with the aircraft in the southeast landing. Only the south case
passed the planner's separate 35 mm aircraft margin. The plane in the flight
model sits on level ground, so these simulations do not verify pad support.

The simulator accepted five of six contacts. In the 7 kn headwind, even with
the waypoint at center, the aircraft was still offset when the turn began.
It entered LAND 7.60 s later with one fixed request. At contact, tilt was
17.1° against the simulator's 15° limit. The original Apollo XI build also
failed that case at 20.4°. No completion or landed state was confirmed for
the rejected contact. No run triggered a failsafe, and all logs ended armed.
The centered calm control skipped alignment as intended.

### Why the turn happens before LAND

In an earlier comparison, waiting until 3 m produced 164–181° of rotation
in the last 3 m and moved touchdown up to 0.51 m off target. Continuous
tracking issued 53 distinct bearings and added almost 50 s on a centered
approach. Neither strategy is included in the flight code.

These tests do not establish a flight success rate. Repeat with the intended
flight build and its parameter set, including the interaction with steering,
and verify actual support geometry and the direction of tag 21. No physical
flight or payload release was performed.
