# Inward dock alignment during descent

**Weathervaning has priority throughout the landing.** With dock assistance
enabled, PX4 can use calm periods during vertical descent to point the dock
toward the surveyed pad center. A weathervane request releases the
heading immediately. The landing proceeds even if the dock never clears the edge.

## Setup

Use an automatic mission with a simple VTOL Land item (command 85) and
Param1 2 or 3. Set the [mission parameters](../src/modules/navigator/module.yaml)
before the mission. Enable weathervaning with `WV_EN=1`.
Leave the mission yaw free. These settings apply to every eligible landing
in the mission.

| Parameter | Default | Meaning |
|---|---:|---|
| `MIS_DOCK_YAW` | 0 | Set to 1 to enable. All other values keep ordinary yaw behavior. |
| `MIS_DOCK_RAD` | 0.25 m | Horizontal radius around the surveyed center. A turn requires a distance strictly greater than this setting. Range 0–1.2192 m (4 ft). |
| `MIS_DOCK_TURN` | 90° | Total movement of the dock heading reference per descent, summed in both directions. Integer 0–180°. Zero prevents a correction. |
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

## What happens during landing

1. **Finish the usual approach.** Navigator runs the normal transition and
   settling logic. Only a non-precision vertical VTOL Land reached through
   that settle step without timing out gets permission. An active ROI,
   resume alignment, RTL, failsafe, transition or pilot landing adjustment
   prevents a dock command. Navigator issues no dock yaw and adds no wait.
2. **Check the current position.** Use the horizontal estimate relative to
   the surveyed center each cycle. This is a live offset, with no prediction
   of future gusts. At or inside the radius, release the heading. Drifting
   outside again can start another attempt above 3 m. For example, moving
   from 0.20 m to 0.40 m can trigger the default 0.25 m setting even when
   the aircraft entered LAND inside the radius.
3. **Let wind take priority.** The [standard weathervane](../src/lib/weather_vane/WeatherVane.cpp)
   uses commanded roll. A zero request can occur in wind. Every nonzero
   weathervane request passes through unchanged, with free heading. To
   start or resume, require 0.4 s of zero demand, tilt at most 10°, horizontal
   speed at most 0.25 m/s and vertical speed between 0.1 m/s up and
   1.5 m/s down. A pause discards the previous target.
4. **Update the aim.** Recompute at least every 0.1 s during guidance or
   after 25 mm of displacement, whichever comes first. Try the inward
   bearing limited to the remaining turn allowance. If that fails and the
   present reference does not fit, try both directions in 5° steps through
   the cap. Require an improvement toward the center and a usable footprint.
   Recheck the target each cycle. A tight cap can rule out a useful turn.
5. **Limit the motion.** [FlightTaskAuto](../src/modules/flight_mode_manager/tasks/Auto/FlightTaskAuto.cpp)
   supplies a moving heading only while the usual yaw-rate request is zero.
   It leaves position control and the original yaw-alignment test intact.
   The reference moves at most 24°/s or 80% of `MPC_YAWRAUTO_MAX`, whichever
   is lower. It ramps up using `MPC_YAWRAUTO_ACC`, uses a 3° deadband near the
   target and tapers from 4 m to 3 m. Tracking error above 12° pauses it.
   Pauses and retargeting never refund the turn budget. Neither this budget
   nor the rate limit bounds actual rotation in wind.
6. **Finish without a late turn.** At 3 m or with less than 1° left in the
   budget, stop changing the aim. If already guiding, keep the measured
   heading reached at that moment while conditions stay quiet. Release on
   any wind request, loss of stability, return inside the radius or more
   than 4° tracking error. Once released here, no restart even if height
   bounces. With no active guidance at cutoff, the aircraft stays free to
   weathervane. A late gust can still block the dock.

Height uses the landing waypoint altitude and local altitude in the same
reference, or the smaller valid ground range. A bad altitude reference
can make the cutoff wrong. Stale estimates, invalid geometry inputs, a
control gap or a position, velocity, height, range or attitude reset
disable guidance for that landing. See the [diagnostic signals](aircraft-behavior-map.md#inward-dock-alignment).

## How clearance is measured

[DockClearance](../src/modules/flight_mode_manager/tasks/Auto/DockClearance.hpp) models the 8 ft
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

The [dock tests](../src/modules/flight_mode_manager/tasks/Auto/InwardDockYawTest.cpp) include a
20,736-case geometry sweep, rotated pads, headings near ±180°, a non-grid cap,
a full half-turn, radius boundaries, gust recovery, cancellation, stale input and estimator resets.
The [landing tests](../src/modules/navigator/VtolLandSettlingTest.cpp) cover
the existing settle gate. To rerun with a configured PX4 test tree, use

```sh
cmake --build build/px4_sitl_test --target unit-InwardDockYaw unit-VtolLandSettling unit-TransitionHeadingSettling unit-PositionSmoothing
ctest --test-dir build/px4_sitl_test --output-on-failure -R '^unit-(InwardDockYaw|VtolLandSettling|TransitionHeadingSettling|PositionSmoothing)$'
```

The four suites passed 38 tests on `ee138e2c1d` plus these PR changes.
The full `px4_sitl_default` build, module configuration validation and
newline check passed. Both boards linked with Arm GNU 13.2.Rel1. Both decoded
images match the declared sizes and contain the radius and turn parameters.

| Target | Flash used [bytes] | Available [bytes] |
|---|---:|---:|
| `ark_fpv_vtol` | 1,772,204 | 1,835,008 |
| `px4_fmu-v6c_pennair_advanced` | 1,908,376 | 1,966,080 |

Both linkers warned about an RWX load segment. Board builds do not measure
CPU time, establish stability or certify hardware for flight.

### Straight approach

Local session `2026-12-30-dock-weathervane` used the saved 30 m straight
approach 2755479958, VTOL Land option 3, the continuous-extended simulator
at `1947ac4cfc` and the Apollo XI run 05 effective SITL settings. The local
test firmware `091ab1f700` includes both trim parameters from [PR 14](https://github.com/pennaerial/PX4-Autopilot/pull/14)
to preserve those settings. This test used the same yaw controller with a permission flag on the
triplet. This PR passes permission through the internal Navigator item
keyed to the individual LAND timestamp to preserve the ROS 2 schema.
The branch
builds above use `advanced/flight` without the trim patch. Testing that
branch's newer back-transition steering with the Apollo trims remains open.

The waypoint stayed fixed. Moving a virtual pad around it created deliberate
offsets. Those offsets do not measure wind drift. Miss is distance from the
waypoint at contact. The unchanged v4 HTML planner replays the pose at rest
with each of four waiting corners. A successful route requires A to park
and B to reach the dock in sequence. Check aircraft margin separately.
The planner cannot establish physical support or a successful exchange.

These three runs use a 0.25 m radius, a 180° allowance and a waypoint
0.90 m south of center. The gust rises from calm to 5 kn toward 106° and
back over 3 s, starting at 2.8 m. Positive margin means the aircraft
rectangle is inside the pad. The target margin is at least 35 mm.

| Run | Wind | Assist | Waypoint miss [cm] | Contact tilt | Dock bearing | Margin [mm] | Both routes |
|---|---|---|---:|---:|---:|---:|---:|
| 15 | Calm | On | 6.6 | 2.24° | 344° | +123 | 4/4 |
| 16 | Late gust | On | 18.0 | 2.37° | 283° | −192 | 4/4 |
| 17 | Late gust | Off | 18.8 | 2.35° | 228° | +19 | 4/4 |

**A late gust can still make the landing worse.** Run 16 released the
heading during the pulse. The simulated aircraft reached 9.59° peak tilt
during descent, versus 3.98° with assistance disabled. Both contact tilts
were small, but neither run met the aircraft clearance target. Yielding to
wind cannot undo the orientation the aircraft already reached.

Strong wind is a separate limitation. In runs 11–13 on `161bd8e081`,
the virtual waypoint was 0.96 m southeast of center. Neither side of the
comparison issued a dock heading in a 5 kn wind with a 4 s pulse to
15 mph (6.71 m/s). Both landed about 37 mm from the waypoint, with the
release disk about 61 mm outside the pad. Sustained 15 mph produced a
hard contact at 35.8° tilt. Exclude it from route counts.

### Why use a moving heading

A fixed mission heading suppresses normal weathervaning and goes stale
as the aircraft moves. A direct rate request also performed poorly on
this model. In the calm southern case (run 01, `82fa5a6f68`), requesting up
to 28°/s produced a 142°/s measured peak. A ramped heading (run 07,
`161bd8e081`) reduced the peak to 25.5°/s, but releasing the heading at
3 m allowed about 66° of rotation before contact. That motivated keeping
only the heading already reached through the final quiet stretch.

### Limits

No estimate of wind tolerance or success probability follows from individual
runs. The simulator arrests the aircraft on accepted contact and cannot test
tipping, latch alignment, load transfer or rover motion. Validate the
survey, heading sign, time margins, actual footprints and tip resistance
before enabling this on hardware. Recheck at rest before any payload motion.
Raw simulation logs remain local.
