# Tailsitter back transition experiments

Simulation development only. The release images still use timed back transition. No test here establishes flight limits or clears a vehicle for flight.

## Two different ways to brake

Reducing pitch rate stops rotation. Holding a small tilt past upright can slow the aircraft's forward motion. The second task requires the correct velocity direction and sufficient thrust. Deliberate lean is a reference, never an upper bound on the angle the aircraft can reach.

The existing transition rotates the attitude target on a timer, with optional pitch lead limiting. It uses rate feedback, rate feedforward and a separate integral that starts after one second of persistent same-sign rate error. An accumulated integral can still be positive after the rate error changes sign. The [December 5 evidence](https://github.com/pennaerial/advanced-class-2026-2027/tree/main/analysis/back-transition-trim) includes high closing rates and limited actuator authority. It does not identify a feedforward value for this vehicle.

The experiment samples configuration at entry. `VT_B_TR_EN` defaults to 0. When enabled it requires a valid attitude and entry direction, valid settings, an airborne armed vehicle, a positive `VT_B_TRANS_TOUT` and path correction disabled. A rejected entry issues a warning and uses the timed transition. An invalid active solution or timeout requests a quad-chute. Treat that as failure even if the mode then reads MC.

- Guidance uses the signed angle remaining to upright in the entry plane and its measured closing rate. It normally leads by at most `VT_B_TR_LEAD` (6 degrees). Above 15 degrees/s it can request additional opposing motion, with lag limited to 24 degrees. These are exploratory values.
- The added pitch budget projects 0.4 seconds ahead at positive closing rate. It fades linearly from `VT_B_FADE` (45 degrees remaining) to zero at 3 degrees projected remaining. It latches off at the first measured crossing until the next transition. `VT_B_TRIM` defaults to zero and is a normalized command budget, not a servo angle.
- In active mode the delayed pitch integral resets. The rate controller retains P, D and feedforward. It can supplement positive feedforward only for a shortfall while below the requested pitch rate, with fresh feedback, command margin and no positive unallocated pitch demand. Base flight trim and feedback can still command surfaces at vertical.
- Optional `VT_B_LEAN` defaults to zero. Lean grows near upright with positive ground velocity projected along the entry heading. It is not a full velocity-vector controller. Reverse or unavailable velocity removes the lean request.
- Normal capture requires 200 ms within 3 degrees of the lean reference, total body rate at most 10 degrees/s and tilt at most 16 degrees. The existing speed or wait criterion still applies. Hover then takes control with its own target and gains. Check for a step at this boundary.

## Reproduce

Use a clean checkout of this branch with recursive submodules. The tested source also includes the 16 files from the [shared hover release](https://github.com/pennaerial/advanced-class-2026-2027/releases/tag/hover-autotuner-2026-12-18). Verify and extract `pennair-hover-transition-source.tar.gz` at the root as in the [team setup guide](https://github.com/pennaerial/advanced-class-2026-2027/blob/main/controls/docs/setup.md), keeping this branch checked out. The files do not overlap the trim diff. The ARK target requires this overlay.

```sh
make px4_sitl_default
make ark_fpv_vtol
make px4_fmu-v6c_pennair_advanced
g++ -std=c++17 -O2 -Wall -Wextra -Werror -Isrc test/pennair/back_transition.cpp -o build/bt-screen
build/bt-screen > build/bt-screen.csv
```

Run the following from Advanced Class `controls/` with its simulation dependencies and an absolute path in `PX4` to the PX4 checkout. Use fresh output directories. The fixture runs an isolated simulator on loopback. Test-only values include a 0.20 budget and an 8 degree lean limit.

```sh
uv run "$PX4/test/pennair/back_transition_sitl.py" "$PX4" local/bt-active
uv run "$PX4/test/pennair/back_transition_sitl.py" "$PX4" local/bt-disabled --legacy
uv run "$PX4/test/pennair/back_transition_sitl.py" "$PX4" local/bt-timeout --timeout
uv run "$PX4/test/pennair/back_transition_sitl.py" "$PX4" local/bt-rejected --rejected
```

## What the tests measure

The native test runs the production guidance and supplement in an illustrative pitch model. Its timed comparator is approximate. The model prescribes speed, omits other axes and continues the transition controller past the first capture window. Across 72 nominal cases the maximum excess above the intended lean was 5.45 degrees. Injecting 87.8 degrees/s at 15 degrees remaining yielded 14 of 72 cases above 15 degrees excess and up to 37.27 degrees past vertical. All 144 candidate runs eventually reached a capture window. This screen was used for development and gives no probability of a real upset.

SITL prescribes motion after takeoff, including an overshoot and rebound. Inspect `tailsitter_trim.budget` and `tailsitter_trim_applied.extra` separately. The latter is the supplement before allocation. Neither is measured elevon position. The audit checks for zero supplement after crossing, sustained capture, timeout failure, disabled and rejected entry behavior. The two command samples in checks.json are nearest 4 ms before and 12 ms after MC handover. Pitch rate is in rad/s and the instance 1 Y command is normalized.

In the December 18 active replay, the supplement peaked at 0.071 and stayed zero after crossing. Normal capture took 6.17 seconds. Across handover the pitch-rate request changed from 0.066 to 0.426 rad/s and normalized pitch command from 0.046 to 0.347. The aircraft was following a prescribed trace. This discontinuity deserves further investigation even though the extra trim was zero.

Before merging, validate closed-loop pitch, thrust and speed together, with credible actuator limits, delays, wind, off-axis motion and hover commands. Resolve the command step at handover. Check estimator resets, reordered data, allocator loss and recovery. Independently establish the acceptable attitude and rate envelope and verify the separate unresolved lift and roll-control issue recorded in the [team status](https://github.com/pennaerial/advanced-class-2026-2027/blob/main/controls/PROJECT_STATUS.md).
