# Inward dock alignment before landing

**Navigator can aim the dock toward the pad center once the aircraft settles
outside a configurable radius.** It can request one turn in hover, even if
the current heading already leaves room for the rover. The feature defaults
off. The normal landing waypoint, back-transition, position controller and
rover planner stay in place.

## Setup

Use an automatic mission with a simple VTOL Land item (command 85) and
Param1 2 or 3. Set the [mission parameters](../src/modules/navigator/module.yaml)
before the mission. They apply to every eligible landing in the mission.

| Parameter | Default | Meaning |
|---|---:|---|
| `MIS_DOCK_YAW` | 0 | Set to 1 to enable. All other values keep ordinary yaw behavior. |
| `MIS_DOCK_RAD` | 0.25 m | Horizontal radius around the surveyed center. A turn requires a distance strictly greater than this setting. Range 0–1.2192 m (4 ft). |
| `MIS_DOCK_TURN` | 90° | Maximum requested change from the measured heading when choosing a target. Integer 0–180°. Zero prevents a correction. |
| `MIS_DOCK_AZ` | 0° | Bearing of any pad edge, clockwise from true north, in −180° to 180°. Zero means the edges run north–south and east–west. |
| `MIS_DOCK_N` | 0 m | Signed distance north from the landing waypoint to the surveyed center. |
| `MIS_DOCK_E` | 0 m | Signed distance east from the landing waypoint to the surveyed center. |

For a centered waypoint, leave N and E at zero. For a waypoint 0.90 m south
of center, N is **+0.90 m**. These offsets describe the survey. They do not
move the aircraft or encode the expected wind drift. Pad rotation only affects
the clearance calculation. N and E always use geographic north and east.

### Choosing the radius

With `MIS_DOCK_YAW=1`, enter the radius in meters before the mission.

| Desired behavior | `MIS_DOCK_RAD` |
|---|---:|
| Try at every nonzero offset | 0 |
| Leave the inner 25 cm alone | 0.25 |
| Try only beyond 2 ft | 0.6096 |
| Try only beyond 4 ft | 1.2192 |

At the exact center there is no inward direction. With a zero radius even
small position noise can produce a large change in the desired heading.
At 4 ft, only the portions of the square beyond the inscribed circle and
positions outside the pad can trigger consideration. The fit checks still
apply. Use `MIS_DOCK_YAW=0` to switch the feature off.

The radius controls **when** to consider a turn. The turn cap controls
**how far** the requested heading may change at selection. If the inward
heading is 140° away and the cap is 90°, Navigator tries 90° first. With a
180° cap it can request all 140°. Wind and overshoot can move the aircraft
beyond a requested angle. The cap does not set yaw rate.

## Decision in hover

1. **Let PX4 correct position.** [Navigator](../src/modules/navigator/mission_base.cpp)
   waits for normal position settling. Only armed, airborne tailsitters in
   multicopter Auto Mission qualify. Skip RTL, failsafe, transition, precision
   landing, active ROI and conflicting resume alignment.
2. **Check the radius.** Use the horizontal position estimate in hover as
   the projected vertical touchdown point. Subtract the surveyed center
   offsets from the aircraft's north and east displacement from the waypoint.
   Compare the length of that vector with `MIS_DOCK_RAD`. At or inside the
   radius, skip immediately. Returning inside while waiting also ends the
   attempt. The vehicle can keep correcting its position or drift in descent,
   so final touchdown distance can differ substantially.
3. **Wait for stable hover.** Allow up to 4 s after the first settled sample.
   Require position dwell, horizontal speed ≤0.15 m/s, vertical speed ≤0.20 m/s,
   tilt ≤10° and heading rate ≤10°/s for 0.5 s. No new turn starts below 4 m
   above planned touchdown altitude. A gust can subside during this window.
4. **Aim inward within the cap.** The aircraft body X axis points away
   from center when the dock faces center. Limit the shortest heading change
   to `MIS_DOCK_TURN`. Require better inward alignment and edge clearance.
   If the preferred target fails and the current pose fits, leave it alone.
   If both fail, try both directions in 5° steps through the exact cap.
   Take the smallest feasible improvement, breaking ties toward center.
   At most 72 fallback candidates are checked once. If none fits, skip.
5. **Hold one heading.** Allow up to 11 s. Drop the command if position
   settling is lost, the target no longer fits, tilt exceeds 15°, horizontal or
   vertical speed exceeds 0.50 m/s, or the deadline expires. A successful
   handoff needs another stable 0.5 s with the measured pose fitting, heading
   error below 10° and rate ≤10°/s. LAND inherits only a completed heading.
   Once a turn starts, crossing the radius alone cannot interrupt it or
   change the target. No new dock target is requested during descent.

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
a full half-turn, radius boundaries, gust recovery, cancellation, stale input and estimator resets.
The [landing tests](../src/modules/navigator/VtolLandSettlingTest.cpp) cover
position fallback. To rerun with a configured PX4 test tree, use

```sh
cmake --build build/px4_sitl_test --target unit-InwardDockYaw unit-VtolLandSettling unit-TransitionHeadingSettling unit-PositionSmoothing
ctest --test-dir build/px4_sitl_test --output-on-failure -R '^unit-(InwardDockYaw|VtolLandSettling|TransitionHeadingSettling|PositionSmoothing)$'
```

On the PR base `ee138e2c1d` plus these changes, the four suites passed
42 tests. The full `px4_sitl_default` build succeeded. Both board profiles
linked and packaged with Arm GNU 13.2.Rel1. The local ARK FPV VTOL image used
1,772,228 of 1,835,008 bytes. Pixhawk FMUv6C Advanced used 1,908,368 of
1,966,080 bytes. Both linkers warned about an RWX load segment. Builds do
not establish CPU timing, flight readiness or hardware performance.

### Straight approach

These flights used the revised Navigator on a separate local Apollo
XI build, `246dd22766`, because the supplied run 05 settings require both
additive trim parameters from [PR 14](https://github.com/pennaerial/PX4-Autopilot/pull/14).
The PR does not contain those trim changes. The combination with the target
branch’s newer back-transition steering still needs flight simulation.

Mission 2755479958 used the saved straight 30 m approach and VTOL Land
option 3. The continuous-extended simulator was at `1947ac4cfc`. The same
waypoint served every flight. Survey offsets deliberately moved the virtual
pad under it. Each row is a separate simulation. The turn column gives the
requested change from the measured heading. Miss is distance from the
waypoint at first contact. Routes count the four possible waiting corners in
the unchanged v4 planner, with A parking before B approaches.

| Waypoint relative to pad and weather | Radius [m] | Cap | Turn | Miss [cm] | Tilt | Both routes |
|---|---:|---:|---:|---:|---:|---:|
| Center, calm | 0 | 180° | 32.9° | 1.39 | 2.20° | 4/4 |
| Center, calm | 0.6096 | 180° | None | 1.75 | 2.21° | 4/4 |
| Center, calm | 0.25 | 180° | None | 1.25 | 2.23° | 4/4 |
| 0.90 m south, calm | 0.25 | 180° | 155.7° | 0.87 | 2.21° | 4/4 |
| 0.90 m south, calm | 0.25 | 90° | None | 1.25 | 2.19° | 0/4 |
| 0.90 m south, calm | 0.6096 | 180° | 155.6° | 1.62 | 2.24° | 4/4 |
| 0.96 m southeast, 15 mph peak | 0.25 | 180° | None | 1.32 | 13.85° | 0/4 |
| 0.96 m southeast, 15 mph steady | 0.25 | 180° | None | 32.00 | 35.85° | Contact rejected |

With zero radius, a measured offset of about 34 mm at target selection
produced a 33° turn and a 2.15 s wait before LAND. At the same centered
waypoint, both larger radii skipped the turn. All three touched down within
2 cm of the waypoint. This illustrates why a small no-turn radius is useful.

The two south cases at 0.25 m radius isolate the cap. With a 180° cap
Navigator requested a 156° change and handed the target to LAND after
4.85 s. The dock faced 356° at touchdown. With a 90° cap, no allowed
heading fit, so Navigator skipped the turn. The release disk extended
33 mm beyond the pad edge. Restoring the 180° cap with a 2 ft radius
allowed the turn at an estimated distance of 0.879 m. Both paths were
available again.

**Wind remains a limitation.** The gust case used 5 kn toward 106° with a
4 s pulse to 15 mph (6.71 m/s). The pulse peaked 1.31 s after LAND began.
Contact was accepted but the release disk extended 43 mm beyond the edge.
Sustained 15 mph exceeded the simulator's 15° contact criterion. Neither
wind case commanded a turn.
Recovery after a lull is covered by a unit test. These
individual cases give no wind rating or success rate.

The simulator arrests motion on accepted contact. It cannot establish
tip resistance, latch alignment, safe release or reliable driving. Confirm
the survey, estimator accuracy and physical stability independently. Recheck
the geometry if the aircraft, dock or rover dimensions change. The local
study is `2026-12-30-dock-clearance`. Raw logs remain local.
