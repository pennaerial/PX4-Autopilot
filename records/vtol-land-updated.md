# VTOL Land Updated

Experimental firmware for bench and simulation testing. **The Flight 198 route triggered the geofence before the landing correction could start.** Neither board has been tested on hardware with these changes.

## Select the landing in stock QGroundControl

1. Plan for a PX4 VTOL. Put the last approach waypoint at the intended approach height.
2. Add a simple mission item at the touchdown point. Change its command to **VTOL land**. Use the simple command, since the landing-pattern editor generates its own items.
3. Open that item's menu, enable **Show all values** and set **Param1** using the table below.
4. Set the landing parameters on the vehicle's **Parameters** page before the mission. For option 3, check the planned touchdown altitude and its reference.
5. Save and reopen the plan. Check the landing item still has command 85 and that the first element of `params` is the intended option. Download the uploaded mission and check the option again.

| Param1 | Behavior in this build |
| --- | --- |
| 0 | Ordinary PX4 VTOL Land. |
| 1 | Retains this branch's existing default behavior. Reads back as 0. |
| 2 | Hold the multicopter entry altitude while moving to the point, settle, then land vertically. |
| 3 | Approach diagonally down to a configurable floor, finish any remaining correction level, settle and land vertically. |

Option 3 is a Penn AiR extension to [MAVLink VTOL Land](https://mavlink.io/en/messages/common.html#MAV_CMD_NAV_VTOL_LAND). Stock QGC labels all options VTOL land. Older firmware can accept the mission while ignoring the selection. Both updated images include option 2 as a level-approach fallback.

| Parameter | Default | Applies to |
| --- | ---: | --- |
| `MIS_VT_LND_RAD` | 1 m | Horizontal distance to the target in options 2 and 3. Resolution is 0.01 m. |
| `MIS_VT_LND_VEL` | 0.5 m/s | Maximum horizontal speed during settling in options 2 and 3. |
| `MIS_VT_LND_T` | 0.5 s | Continuous time inside both limits in options 2 and 3. |
| `MIS_VT_LND_TOUT` | 30 s | Time allowed for the multicopter approach and settling in options 2 and 3. |
| `MIS_VT_LND_ALT` | 10 m | Approach floor above the planned touchdown altitude in option 3. |

## What changes in flight

Both 2 and 3 use the existing fixed-wing approach and back-transition distance calculation. The new behavior begins in multicopter mode.

For option 3, Navigator targets the landing coordinates at the planned touchdown altitude plus `MIS_VT_LND_ALT`. The parameter is in meters, defaults to 10 and has a minimum of 1. It applies to every option 3 item and is sampled at multicopter approach entry. For example, a landing 2.5 m above home with a 15 m setting gives a 17.5 m target above home. For an absolute landing altitude, the same offset applies above that altitude.

PX4 smooths the motion toward that 3D target. Reaching the point early allows a vertical landing from higher up. Reaching the floor first leaves the altitude target fixed while the aircraft finishes moving horizontally. If already over the point or below the floor at entry, the aircraft holds entry altitude while settling. The floor limits the commanded altitude during the approach. Terrain, obstacles, incorrect elevation data and tracking errors can reduce actual clearance.

Options 2 and 3 hand off to LAND as soon as both limits have held for the configured dwell. The radius is independent of `NAV_ACC_RAD`. The overlap begins at the later of the first qualifying position and velocity timestamps and can advance only as far as the older of the latest samples. Stale, invalid or discontinuous data and estimator resets interrupt the dwell. Hold/resume reinitializes the correction and requires new settling evidence.

If the time limit expires, Navigator warns the pilot and immediately hands off to standard LAND with the original touchdown coordinates, even if the aircraft is fast or outside the radius. LAND can descend while correcting horizontally. The timeout can shorten an unsuccessful hover but gives up the settling gate. The default is provisional. Measure the entire multicopter segment through touchdown to budget the descent as well as the approach. Normal pilot overrides and PX4 failsafes remain in effect.

Once the final landing starts, standard PX4 landing control tracks the same coordinates through touchdown. The settling check does not pause descent for later drift or guarantee a touchdown radius or attitude. Normal landing detection and disarm settings still apply. Options 0 and 1 use the existing mission path and ignore the new settling parameters.

## Board packages

Both targets use the same Navigator code. Build from the Penn AiR flight source containing this change. The packages built from `aa04d7194a` predate the review changes described above.

| Flight controller | Build command | Board ID |
| --- | --- | --- |
| Pixhawk 6C Mini | `make px4_fmu-v6c_pennair_advanced` | 56 |
| ARK FPV | `make ark_fpv_vtol` | 59 |

Use the matching `.px4` file in QGC's custom firmware loader. Each board has its own bootloader ID and hardware configuration.

## Review validation

The [review results](vtol-land-review-results.csv) report multicopter entry to LAND, multicopter entry to touchdown, and time in the correction before handoff. The Hold/resume row reports the last correction and includes the pause in the entry-to-LAND and entry-to-touchdown times. Handoff error and speed use PX4's position and velocity estimates. Touchdown error uses simulated ground position. Neither harness supplied usable voltage and current data for an energy comparison.

The reviewed revision (`bfe69bd313`) and this revision both built for `px4_sitl_default`. The Navigator unit suite exercises the full 500 ms overlap with both sensor orderings, repeated and invalid samples, reversed clocks, dropped samples, estimator resets, explicit limits, timeout inside and outside the radius, and a new attempt after a pause. The heading-settling and both runway-takeoff suites also passed.

The [standard VTOL harness](../test/vtol_land_sitl.py) compares options 0 and 1 against the reviewed firmware, with additional runs applying a 1 cm pad radius and a 1 s timeout. Legacy handoffs still occurred at the roughly 10 m legacy acceptance radius. Their timings varied across runs. Options 2 and 3 normally waited for their independent limits. For the short, forced timeout while over the target, the speed limit was 0.01 m/s and the dwell was deliberately longer than the timeout. LAND started 0.037 m from the target at 0.031 m/s. For the run still outside the pad at timeout, LAND started 15.5 m away at 2.22 m/s. In both runs the original pad coordinates remained the LAND target.

The [Zenith wind harness](../test/vtol_land_zenith_sitl.py) uses the existing loaded T-Motor model and translated Flight 198 route with a synthetic fence. Run it with the controls directory, PX4 SITL checkout, synthetic plan and parameter export, output directory, wind case and option number. Steady cases use 1.5 m/s along or across the route. The gust case uses repeated two-second crosswind pulses with a peak of 3 m/s and one second between pulses. These are scenario inputs. They do not establish an aircraft wind envelope. Runs end at simulated ground contact.

The 30 s timeout is provisional. On the synthetic Zenith route it expired before settling in every wind case. The modeled back-transition left the aircraft about 140 m from the target. Option 2 reached ground contact about 113 s after multicopter entry and option 3 took about 85 s, despite both handing off to LAND at about 30 s. The wait limit does not limit total multicopter time or guarantee a touchdown radius. No board or physical-flight validation was performed for the review revision.

## Validation of the initial implementation

The six `unit-VtolLandSettling` tests cover the dwell, speed, radius, invalid or stale data, time reversal, repeated samples, estimator resets, altitude arithmetic and level fallback. Position and heading smoothing, runway start, transition heading settling and mission feasibility suites also passed.

Local MAVLink upload and download preserved options 0, 2 and 3. Option 1 retained its existing readback of 0. Repeatedly switching options cleared the previous selection. PX4 rejected option 3 missions with NaN or either infinite touchdown altitude and retained the last accepted mission.

### Standard VTOL

In PX4's standard VTOL SIH model, a 36 m mission used VTOL takeoff and a waypoint 120 m and 320 m north of home respectively, followed by VTOL Land 650 m north. The option 3 run started the correction 18.39 m from the target at 4.92 m/s. The vehicle descended about 23.3 m while approaching the point. Option 2 held its altitude setpoint throughout the correction.

| Param1 | Distance at LAND handoff | Horizontal speed then | Estimated distance at touchdown |
| --- | ---: | ---: | ---: |
| 0 | 10.00 m | 0.59 m/s | 0.51 m |
| 1 | 9.83 m | 4.01 m/s | 0.80 m |
| 2 | 0.21 m | 0.36 m/s | 0.47 m |
| 3 (10 m floor) | 0.53 m | 0.33 m/s | 0.59 m |

Four additional option 3 missions started in multicopter flight. They exercised a nonzero home-relative landing altitude, an absolute altitude of 489.5 m with a 12 m offset, entry below the floor, and entry already over the target. The absolute case held a 501.5 m target. Below-floor entry held the original altitude setpoint over a 66.82 m correction.

All eight missions landed and disarmed. A separate mission paused in Hold for 5.5 s during a diagonal correction. On resumption the target was again 11 m above the current home altitude. The vehicle switched to LAND 0.89 m from the point at 0.25 m/s and disarmed after touchdown.

### Tailsitter

The generic SIH X-vert model reported a roll failure on takeoff with options 0 and 2. For a separate check, the team's Zenith JSBSim runner used the loaded T-Motor model, the Flight 198 plan and settings, and firmware defaults for newly introduced controls. The runner checked 758 PX4 settings against the ULog for each case. It stops at ground contact, so these runs cannot verify disarm.

On the recovered route in calm air, both options 0 and 3 triggered the geofence about 2.6 s before hover handoff. Neither completed the mission. The model climbed to roughly 97 m above launch during back-transition. The recorded flight reached hover at about 35 m. That discrepancy limits what the simulation can predict about the aircraft.

To isolate the landing correction, a synthetic course translated the horizontal route to the SITL site with a separate rectangular simulation fence roughly 1.3 km across. The original plan and fence were left intact. All four runs reached ground contact without a failsafe. Option 2 held the entry altitude target. Option 3 held the target at 10 m above the planned touchdown altitude until LAND. Estimated altitude stayed above that floor during the correction in all three option 3 runs.

| Option and along-track wind | Error at hover handoff | Error at LAND handoff | Horizontal speed at LAND | Ground contact error |
| --- | ---: | ---: | ---: | ---: |
| 2, calm | 140.76 m | 0.35 m | 0.34 m/s | 0.68 m |
| 3, calm | 142.27 m | 0.37 m | 0.36 m/s | 0.66 m |
| 3, 1.5 m/s headwind | 117.47 m | 0.26 m | 0.35 m/s | 0.68 m |
| 3, 1.5 m/s tailwind | 166.64 m | 0.27 m | 0.34 m/s | 0.86 m |

These runs check the correction after back-transition. They do not establish safe route clearance, improved touchdown accuracy or flight readiness. Verify transition clearance separately and bench-test the actual airframe before flight.
