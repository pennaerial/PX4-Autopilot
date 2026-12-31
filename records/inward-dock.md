# Tailsitter dock clearance before landing

**Leave a usable heading alone.** When a tailsitter is near an edge and the
aircraft or rover footprint would crowd it, Navigator can request one turn
toward the inside of the pad. It waits for stable hover first. The feature
defaults off. It changes only the requested yaw. The normal landing waypoint,
back-transition, position controller and rover path planner stay in place.

## Setup

Use an automatic mission with a simple VTOL Land item (command 85) and
Param1 2 or 3. Set the [mission parameters](../src/modules/navigator/module.yaml)
before the mission. They apply to every eligible landing in the mission.

| Parameter | Default | Meaning |
|---|---:|---|
| `MIS_DOCK_YAW` | 0 | Set to 1 to enable. All other values keep ordinary yaw behavior. |
| `MIS_DOCK_TURN` | 90° | Maximum requested change from the measured heading when choosing a target. Integer 0–180°. Zero prevents a correction. |
| `MIS_DOCK_AZ` | 0° | Bearing of any pad edge, clockwise from true north, in −180° to 180°. Zero means the edges run north–south and east–west. |
| `MIS_DOCK_N` | 0 m | Signed distance north from the landing waypoint to the surveyed center. |
| `MIS_DOCK_E` | 0 m | Signed distance east from the landing waypoint to the surveyed center. |

For a centered waypoint, leave N and E at zero. For a waypoint 0.90 m south
of center, N is **+0.90 m**. These offsets describe the survey. They do not
move the aircraft or encode the expected wind drift. Pad rotation only affects
the clearance calculation. N and E always use geographic north and east.

**Example.** With a 90° cap, a blocked pose needing 145° gets no additional
yaw command. With a 180° cap, the same pose can request 145° once the aircraft
settles. The cap limits the requested angle at selection. It cannot limit yaw
from the wind, controller overshoot or motion before and after the request.

## Decision in hover

1. **Let PX4 correct position.** [Navigator](../src/modules/navigator/mission_base.cpp)
   waits for normal position settling. Only armed, airborne tailsitters in
   multicopter Auto Mission qualify. Skip RTL, failsafe, transition, precision
   landing, active ROI and conflicting resume alignment.
2. **Check current clearance.** Use the estimated position relative to pad
   center and the current upright heading. If the aircraft and the release
   position both fit, return to ordinary yaw immediately. This also applies if
   the aircraft moves back into a usable position while waiting.
3. **Wait for stable hover.** Allow up to 4 s after the first settled sample.
   Require position dwell, horizontal speed ≤0.15 m/s, vertical speed ≤0.20 m/s,
   tilt ≤10° and heading rate ≤10°/s for 0.5 s. No new turn starts below 4 m
   above planned touchdown altitude. A gust can subside during this window.
4. **Try the smallest correction first.** Search both directions in 5° steps
   through the cap, checking the exact cap even between steps. Require
   improved alignment toward center and room for both footprints. Break a tie
   toward center. Skip if no candidate fits. A 180° cap permits at most
   72 candidates, evaluated once. The search never runs the rover planner.
5. **Hold one heading.** Allow up to 11 s. Drop the command if position
   settling is lost, the target no longer fits, tilt exceeds 15°, horizontal or
   vertical speed exceeds 0.50 m/s, or the deadline expires. A successful
   handoff needs another stable 0.5 s with the measured pose fitting, heading
   error below 10° and rate ≤10°/s. LAND inherits only a completed heading.
   No second turn or new dock target is requested during descent.

[Estimator and state checks](../src/modules/navigator/InwardDockYaw.hpp)
cancel on invalid data, a sample more than 250 ms old, a relevant estimator
reset, a changed mission item or lost eligibility. After an interrupted turn,
the finite yaw request clears. If the ordinary position gate has not timed
out, it must collect fresh evidence. Its original timer continues running.
A dock cancellation does not authorize descent, stop a landing or initiate a
go-around. The ordinary approach can keep holding outside its landing radius.
A change of mission mode can start a new approach.

In Mission mode, a finite yaw request takes priority over
[weathervaning](../src/modules/flight_mode_manager/tasks/Auto/FlightTaskAuto.cpp).
The normal behavior is available again when yaw clears. The feature neither
reverses the weathervane gain nor predicts wind during descent.

## How clearance is measured

[DockClearance](../src/modules/navigator/DockClearance.hpp) models the 8 ft
square as ±1.2192 m on both surveyed axes. The aircraft is a 0.29 × 0.85 m
rectangle centered at the estimated position. The rover is a 0.10 m radius
disk centered 0.28 m along the dock, opposite upright body X. Verify the
mount, position reference and footprint against the actual aircraft before
use. The planner dimensions do not establish wheel support.

Both shapes require 35 mm of edge clearance. Candidate headings are checked
at nominal yaw and ±10° with 2 mm extra. Between samples 10° apart, the
largest possible unobserved projection of a corner is at most
`hypot(0.145, 0.425) × (1 − cos(5°))`, under 2 mm. This covers angular
sampling only. It does not cover position error, moving air, model error or
the waiting rover. A center on the pad boundary cannot fit the whole aircraft
by turning alone. The payload must replan from the landed pose.

## Verification

The [dock tests](../src/modules/navigator/InwardDockYawTest.cpp) include a
20,736-case geometry sweep, rotated pads, headings near ±180°, a non-grid cap,
a full half-turn, gust recovery, cancellation, stale input and estimator resets.
The [landing tests](../src/modules/navigator/VtolLandSettlingTest.cpp) cover
position fallback. To rerun with a configured PX4 test tree, use

```sh
cmake --build build/px4_sitl_test --target unit-InwardDockYaw unit-VtolLandSettling unit-TransitionHeadingSettling unit-PositionSmoothing
ctest --test-dir build/px4_sitl_test --output-on-failure -R '^unit-(InwardDockYaw|VtolLandSettling|TransitionHeadingSettling|PositionSmoothing)$'
```

On the PR base `ee138e2c1d` plus these changes, the four suites passed
38 tests. The full `px4_sitl_default` build succeeded. Both board profiles
linked and packaged with Arm GNU 13.2.Rel1. The local ARK FPV VTOL image used
1,771,884 of 1,835,008 bytes. Pixhawk FMUv6C Advanced used 1,908,064 of
1,966,080 bytes. Both linkers warned about an RWX load segment. Builds do
not establish CPU timing, flight readiness or hardware performance.

### Straight approach

The flight simulations use the revised Navigator on a separate local Apollo
XI build, `914045a24b`, because the supplied run 05 settings require both
additive trim parameters from [PR 14](https://github.com/pennaerial/PX4-Autopilot/pull/14).
The PR does not contain those trim changes. The combination with the target
branch’s newer back-transition steering still needs flight simulation.

Mission 2755479958 used the saved straight 30 m approach and VTOL Land
option 3. The continuous-extended simulator was at `1947ac4cfc`. The same
waypoint served every flight. Survey offsets deliberately moved the virtual
pad under it. One row is one simulated flight. The turn column gives the
requested change from the measured heading. Miss is distance from the
waypoint at first contact. Routes count the four possible waiting corners in
the unchanged v4 planner, with A parking before B approaches.

| Wind toward 106° | Waypoint relative to pad | Cap | Turn | Miss [cm] | Tilt | Both routes |
|---|---|---:|---:|---:|---:|---:|
| Calm | 0.90 m south | 180° | 145° | 1.62 | 2.24° | 4/4 |
| Calm | 0.90 m south | 90° | None | 1.25 | 2.21° | 0/4 |
| Calm | Center | 180° | None | 2.39 | 2.23° | 4/4 |
| 5 kn steady | 0.50 m east-southeast | 180° | None | 2.14 | 13.9° | 4/4 |
| 5 kn with a 15 mph peak | 0.96 m southeast | 180° | None | 1.32 | 13.9° | 0/4 |
| 15 mph steady | 0.96 m southeast | 180° | None | 34.8 | 35.9° | Contact rejected |

The first two rows isolate the cap. The 145° request lasted 4.65 s before
LAND. The dock faced 346° at touchdown and the release disk cleared the edge
by 488 mm. At 90° the aircraft landed with the disk extending 37 mm past
the edge. The centered control skipped the turn and kept both routes.

**Wind remains a limitation.** The 4 s pulse peaked 1.38 s after LAND began.
The aircraft reached the waypoint, yet the release disk crossed the edge by
43 mm. Sustained 15 mph (6.71 m/s) exceeded the simulator's 15° contact
criterion. No windy flight demonstrated a large turn. Recovery after a lull
is covered by unit tests. These cases give no wind rating or success rate.

The simulator arrests motion on accepted contact. It cannot establish
tip resistance, latch alignment, safe release, or reliable driving. Confirm
the survey, estimator accuracy and physical stability independently. Recheck
the geometry if the aircraft, dock or rover dimensions change. The local
study is `2026-12-30-dock-clearance`. Raw logs remain local.
