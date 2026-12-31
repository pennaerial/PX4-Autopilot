# Inward dock alignment during descent

**First let the aircraft recover its position. Only consider a turn if
it remains outside the radius.** The normal position controller keeps
tracking the waypoint. The aircraft can pause once near 1 m if it has
drifted, is leaning substantially or is outside the survey radius.
Weathervaning keeps priority. When time runs out, the assist releases
the pause even if the dock is blocked. The feature ships disabled.

## Setup

Use an automatic mission with a simple VTOL Land item (command 85) and
Param1 2 or 3. Set the [mission parameters](../src/modules/navigator/module.yaml)
before the mission. Enable weathervaning with `WV_EN=1`.
Leave the mission yaw free. These settings apply to every eligible landing
in the mission.

| Parameter | Default | Meaning |
|---|---:|---|
| `MIS_DOCK_YAW` | 0 | Set to 1 to enable the conditional pause and alignment. Other values leave ordinary LAND unchanged. |
| `MIS_DOCK_RAD` | 0.25 m | Horizontal radius around the surveyed center. A turn requires a distance strictly greater than this setting. Range 0–1.2192 m (4 ft). |
| `MIS_DOCK_TURN` | 90° | Total movement of the dock heading reference per descent, summed in both directions. Integer 0–180°. Zero allows the pause but prevents a turn. |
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
| Allow a turn at any nonzero offset | 0 |
| Skip turns in the inner 25 cm | 0.25 |
| Try only beyond 2 ft | 0.6096 |
| Try only beyond 4 ft | 1.2192 |

At the exact center there is no inward direction. With a zero radius even
small position noise can produce a large change in the desired heading.
At 4 ft, only the portions of the square beyond the inscribed circle and
positions outside the pad can trigger consideration. The fit checks still
apply. Use `MIS_DOCK_YAW=0` to switch the feature off.

## What happens during landing

1. **Approach normally.** [Navigator](../src/modules/navigator/mission_base.cpp)
   authorizes a specific LAND setpoint after a successful VTOL settling
   step. It leaves mission yaw free. A prior settling timeout, precision
   landing, RTL, active ROI or resume alignment excludes the feature.
   Pilot landing adjustments, a failsafe, emergency braking, invalid data,
   a control gap or estimator reset release the assist for this landing.
2. **Decide once whether to pause.** At the first downward crossing of
   1.17 m, check whether the horizontal speed exceeded 0.10 m/s during
   the preceding second, tilt exceeds about 15°, or current horizontal
   distance from the surveyed center exceeds `MIS_DOCK_RAD`. Any of
   these can trigger the pause. Otherwise continue straight down.
   Braking starts above 1 m to allow for deceleration. Height uses the
   waypoint and aircraft altitude in the same local frame, limited by
   valid ground range when smaller. A height error can move the trigger.
   No late entry if LAND starts below it. Below 0.60 m abandon the pause.
3. **Recenter first.** [FlightTaskAuto](../src/modules/flight_mode_manager/tasks/Auto/FlightTaskAuto.cpp)
   requests zero vertical speed through PX4's normal trajectory smoothing.
   This is a vertical speed command, so height can vary. XY still targets
   the original waypoint. For a centered landing use the surveyed center
   as that waypoint. Survey offsets change the clearance calculation only.
4. **Look for a lull.** Require zero [weathervane](../src/lib/weather_vane/WeatherVane.cpp)
   yaw demand, at most 8° of tilt, horizontal speed below 0.12 m/s
   and vertical speed below 0.12 m/s in either direction. Wind demand is
   based on commanded roll. Zero demand does not prove calm air. Inside
   the radius, resume descent after 0.7 s of quiet without turning.
   Outside it, wait for 0.85 s of quiet if within 16 cm of the waypoint,
   otherwise allow 1.5 s for the position controller to recover first.
5. **Use only the remaining turn budget.** The [assist](../src/modules/flight_mode_manager/tasks/Auto/InwardDockYaw.hpp)
   checks heading feasibility against the current pad offset. Refresh
   the target every 100 ms or after 25 mm of motion. Try the inward
   bearing within the available budget, then alternatives in 5° steps
   if the present heading does not fit. Turn at up to 24°/s or 80% of
   `MPC_YAWRAUTO_MAX`, whichever is lower. Ramp using `MPC_YAWRAUTO_ACC`
   and slow near the 3° deadband. The budget counts reference travel in
   both directions. Actual rotation can exceed it.
6. **Give wind priority.** Any nonzero weathervane yaw request releases the heading
   immediately. A turn also yields for excessive tilt, vertical motion,
   tracking error above 12° or horizontal speed reaching 0.25 m/s.
   The wider speed threshold during an active turn avoids dropping the
   heading for small sideways movements induced by the turn itself.
   Returning inside the radius releases alignment. Another attempt
   requires a fresh quiet interval. Neither timer nor budget resets.
7. **Continue landing.** After 0.7 s of settled alignment or no useful
   correction, resume descent. A pause ends no later than **6 s** without
   a turn or **11 s total** if a turn started. Both deadlines run from
   the start of the same pause. PX4 may spend additional time smoothing
   vertical speed. No new dock turns, hover retries, climbs, mission
   changes or go-arounds follow expiry. An active quiet turn can keep
   only the heading actually reached. Any wind demand, a return inside
   the radius, tilt above 10°, horizontal speed of at least 0.25 m/s,
   climb above 0.10 m/s, descent above 1.5 m/s or heading error above
   4° releases it permanently. The timer never overrides
   a pilot command, emergency braking or a PX4 failsafe.

The timeout limits the pause request. It does not establish that
the aircraft is upright, the wheels are supported or the rover can drive.
A gust arriving after the one-time decision can still affect touchdown.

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
cmake --build build/px4_sitl_test --target unit-InwardDockYaw unit-VtolLandSettling unit-TransitionHeadingSettling unit-PositionSmoothing unit-BackTransitionPitchTrim
ctest --test-dir build/px4_sitl_test --output-on-failure -R '^unit-(InwardDockYaw|VtolLandSettling|TransitionHeadingSettling|PositionSmoothing|BackTransitionPitchTrim)$'
```


All 55 tests passed across these five targets. The SITL build, parameter
validation, newline check and formatting check passed. Both board targets
linked. `ark_fpv_vtol` used 96.68% of flash and
`px4_fmu-v6c_pennair_advanced` used 97.17%. Both linkers warned about a
segment with read, write and execute permissions. These builds establish
that the code fits. CPU load, stack use and real-time margins on the
aircraft still need measurement.

### Straight-approach simulation

Local study `2026-12-30-dock-landing` used mission 2755479958 (30 m
straight approach, VTOL Land 3), Apollo XI run 05 simulation settings
including both trim parameters, and JSBSim continuous-extended
`1947ac4cfc`. Both firmware builds include `advanced/flight` at
`aaba2e55e9`. Runs 01–11 tested the initial integration `31bec687b7`.
Runs 12–18 tested the correction in `e745cccc0b`. Each row is one flight.

The **south** cases move the surveyed pad center 0.90 m north of the
same waypoint. This intentionally leaves the aircraft near the south
edge, even if its waypoint tracking is perfect. Miss is distance from
the waypoint at contact. Tilt is relative to upright at first contact.
The pause column estimates how long the smoothed descent command
stayed near zero. It excludes much of the braking interval.

For confirmed landings the unchanged v4 HTML planner tested rover A
delivery followed by rover B capture from each waiting corner. Margins
use the supported pose. Negative values mean overhang. A complete result
needs a confirmed landing without a failsafe, at most 10° tilt, at
least 35 mm aircraft clearance, a contained rover disk and all four
route pairs. These are study criteria. They do not gate descent.

| Run | Pad and wind | Cap [°] | Pause [s] | Miss [cm] | Tilt [°] | Dock [°] | Plane [cm] | Rover [cm] | Pairs | Result |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 01 | Center, calm | 180 | 0.0 | 1.8 | 2.2 | 198.6 | 75.8 | 86.6 | 4/4 | Pass |
| 02 | South, calm | 180 | 10.4 | 8.4 | 2.2 | 278.7 | -15.8 | 22.5 | 4/4 | Aircraft |
| 03 | Center, 8 kn pulse | 180 | 5.6 | 8.2 | 2.3 | 163.7 | 70.2 | 80.3 | 4/4 | Pass |
| 04 | Center, 5 kn steady | 180 | 0.0 | 2.4 | 13.9 | 114.3 | 76.1 | 84.6 | 4/4 | Tilt |
| 05 | South, late 5 kn pulse | 180 | 8.2 | 28.9 | 2.4 | 346.4 | 32.9 | 74.2 | 4/4 | Pass |
| 06 | Center, 5 kn to 15 mph | 180 | 5.6 | 64.8 | 19.1 | 111.7 | — | — | — | Hard contact |
| 07 | Center, calm to 15 mph | 180 | 5.4 | 16.6 | 2.1 | 196.8 | 70.8 | 101.2 | 4/4 | Pass |
| 08 | Center, 15 mph steady | 180 | 0.0 | 32.4 | 35.9 | 109.2 | — | — | — | Hard contact |
| 09 | South, calm | Off | 0.0 | 2.6 | 2.2 | 198.6 | 6.3 | -3.0 | 0/4 | Release |
| 10 | South, early 8 kn pulse | 180 | 10.6 | 10.7 | 2.4 | 78.0 | -4.5 | 35.9 | 4/4 | Aircraft |
| 11 | South, calm | 90 | 1.6 | 0.6 | 2.2 | 197.5 | 5.5 | -4.6 | 0/4 | Release |
| 12 | South, calm | 180 | 10.0 | 19.6 | 2.3 | 346.2 | 24.9 | 66.3 | 4/4 | Pass |
| 13 | South, late 5 kn pulse | 180 | 8.0 | 27.5 | 2.4 | 346.5 | 32.4 | 73.6 | 4/4 | Pass |
| 14 | South, early 8 kn pulse | 180 | 10.2 | 16.8 | 2.4 | 12.4 | 25.4 | 66.0 | 4/4 | Pass |
| 15 | South, calm | 90 | 1.6 | 2.1 | 2.2 | 197.5 | 5.8 | -4.3 | 0/4 | Release |
| 16 | Center, 8 kn pulse | 180 | 5.6 | 8.2 | 2.3 | 164.0 | 70.1 | 80.3 | 4/4 | Pass |
| 17 | Center, 5 kn steady | 180 | 0.0 | 2.1 | 13.9 | 114.5 | 76.7 | 84.2 | 4/4 | Tilt |
| 18 | Center, 5 kn to 15 mph | 180 | 5.4 | 64.1 | 19.0 | 111.7 | — | — | — | Hard contact |

Wind directions here point **toward** 106° except run 07, toward 196°.
The early and late pulses begin at 7 m and 2.8 m. The centered 8 kn
pulse begins at 2.1 m. The 15 mph pulses begin at 2.6 m. One knot is
0.514 m/s and 15 mph is 6.71 m/s. The corrected build met every study
criterion in four of seven selected repeats.

### What changed the decision

- **Give XY a chance first.** Runs 01 and 04 skipped the pause. In
  run 03 the aircraft waited near 0.99 m and descended without a dock
  turn. In sustained 15 mph wind (run 08) Navigator never granted the
  low assist. The earlier settle gate still matters.
- **Avoid dropping a good turn.** Run 02 lost the reference near
  0.13 m/s mid-turn and landed with 15.8 cm of modeled overhang. With
  the same 0.12 m/s entry threshold and 0.25 m/s release threshold,
  run 12 retained the turn and left 24.9 cm of clearance. Run 14 also
  cleared the aircraft where run 10 overhung. This cost position accuracy.
  Run 12 missed the waypoint by 19.6 cm versus 2.6 cm with assistance
  off in run 09.
- **A cap is permission, not a command.** A 90° cap could not reach a
  useful heading in this south placement. The controller skipped yaw.
  A 180° cap allowed the three corrected offset cases to turn in quiet
  air. All 12 corner checks passed. These runs do not establish that a
  half-turn is appropriate in flight.
- **Timeout means continue landing.** The log audit checked for a
  resumed descent command after every measured pause and found no
  simultaneous finite dock yaw and nonzero weathervane rate. Both
  timeout branches have deterministic unit tests. Sampled setpoints
  cannot identify every control cycle.

**Wind remains a limitation.** On the corrected build, steady 5 kn produced 13.9°
of contact tilt. A pulse from 5 kn to 15 mph led to a hard contact at 19.0° after
descent resumed without a dock turn. In the first integration, a pulse from calm to
15 mph toward a different bearing ended with 2.1° tilt, while sustained 15 mph
produced 35.9°. Wind direction, duration and residual wind differed. These cases
cannot establish a safe wind limit.

### Limits

Raw logs remain local with Drive receipts pending. The simulator arrests
the aircraft on accepted contact. It cannot establish tip resistance,
latch alignment or actual rover motion. Verify the survey, heading sign,
height reference, aircraft support and timing before enabling on hardware.
Recheck the landed pose and stability before any payload motion.
