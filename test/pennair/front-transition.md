# Fixed-heading front transition experiments

Simulation only. `VT_F_WIND_EN` defaults to zero. The December 17 readback disabled sensor airspeed, so enabling this option on that setup would block the front transition and flag fixed-wing failure. Neither the feature nor the simulator settings are cleared for flight.

## Control path

* In automatic takeoff or mission alignment, hold position and send explicit yaw toward the departure waypoint. A finite yaw suppresses weather-vane yaw for that item. A takeoff target within 1 m uses a distinct following waypoint if available. With no usable direction the automatic heading check cannot complete. The heading must stay inside `MIS_YAW_ERR` with rate at most `VT_F_YAWR_MAX` for at least `VT_F_YAW_DWELL`. In the experiment, zero rate limit selects 15°/s and the minimum dwell is 0.5 s. Entry also requires alignment within 12°. A direct pilot request captures the current heading and bypasses the automatic alignment sequence.
* On entry, require armed, airborne, attitude and rate control, fresh estimates, tilt at most 35°, body rate at most 30°/s, and sensor CAS. Start from measured roll, pitch and yaw. Blend residual mission heading error over 1 s. Keep nominal pitch speed at 90° divided by `VT_F_TRANS_DUR`. A backward start passes through upright and takes longer to reach forward flight. End pitch follows `FW_PSP_OFF`.
* Keep the measured side lean until 15° forward tilt, or the entry tilt if already farther forward. Reduce it smoothly to zero at 60° of measured forward pitch, even if there is a later rebound. The controller preserves initial compensation without estimating wind or tracking lateral error. A fixed heading can still produce substantial sideways travel.
* Require `FW_USE_AIRSPD`, a selected physical airspeed source and fresh raw and selected data (150 ms). Check the weight-adjusted `VT_ARSP_TRANS`, forward tilt from 1.05 rad to 95°, and fixed-wing bank and nose error each within 12° for 0.2 s. Respect the minimum transition time. Missing data, estimator reset, low speed after the open-loop interval or timeout can cause a quad-chute. Pilot cancellation returns to hover. Never credit a timeout as a handoff.

## Reproduction

Use the same hover source overlay and build environment as the [back-transition tests](README.md). From the PX4 root with `PX4` set to that absolute checkout path, run

```sh
make px4_sitl_default
g++ -std=c++17 -Wall -Wextra -Werror -I. test/pennair/front_transition.cpp -o build/front-guidance-test
build/front-guidance-test
```

In Advanced Class `controls/`, use the project's Linux simulator environment and fresh output directories. These fixtures connect to loopback only.

```sh
python "$PX4/test/pennair/front_hover_yaw.py" "$PX4" local/wind-yaw --speed 3
python "$PX4/test/pennair/front_auto_align.py" "$PX4" local/wind-align
for case in legacy mixed low lost lost-high rejected heading cancel no-pitot
do
    python "$PX4/test/pennair/front_transition_sitl.py" "$PX4" "local/front-$case" --case "$case" || exit 1
done
```

The Position-mode test applies a 2 s wind ramp after takeoff in calm air. It checks yaw lock, navigation mode and centered yaw input, with a separate run for each setting. The alignment fixture exercises automatic VTOL takeoff in a simulated hover. The direct-command suite prescribes motion after takeoff with simulated differential pressure and tests state changes and setpoints. It cannot establish actual recovery. The Advanced Class study in `analysis/front-transition-wind/` separately tests this guidance against provisional JSBSim loads with a substitute attitude controller.
