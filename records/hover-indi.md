# Hover inner loop on advanced/hover-indi

This branch implements experimental incremental nonlinear dynamic inversion (INDI) in the two rate modules of [advanced/flight at ac2a0e84b0](https://github.com/pennaerial/PX4-Autopilot/commit/ac2a0e84b03e5a65a002cbfffc4d829ef0b708f9). **All three axes default to disabled.** The settings below support offline investigation. No flight gains have been validated.

## Signal path

PX4 retains the attitude controller, rate targets, thrust commands, allocator, manual rate mode, failsafes, transitions and fixed-wing flight logic. Each selected axis replaces the existing normalized rate torque only while the reported state qualifies for airborne tailsitter hover.

| Hover axis | Rate module and command | Mode | K [1/s] | B [rad/s² per unit] | Lag [ms] | Delay approximation [ms] |
|---|---|---|---:|---:|---:|---:|
| Roll | [MC X](../src/modules/mc_rate_control/MulticopterRateControl.cpp), differential motors | HINDI_R_MODE | 10 | 204.5 | 34.2 | 5.02 |
| Pitch | [FW Y](../src/modules/fw_rate_control/FixedwingRateControl.cpp), common elevons | HINDI_P_MODE | 8 | 107.1 | 8.4 | 6.75 |
| Yaw | FW negative X, differential elevons | HINDI_Y_MODE | 6 | 57.8 | 23.1 | 0 |

Each mode accepts 0 for native, 1 for shadow and 2 for active. See the [motor](../src/modules/mc_rate_control/hover_indi.yaml) and [surface parameters](../src/modules/fw_rate_control/hover_indi.yaml) for the corresponding K, B, LAG and DLY names and bounds. K values are provisional engineering choices. The other entries come from the Vehicle 15 December 18 logs 9 and 10 fit in [Advanced Class](../../advanced-class-2026-2027/analysis/hover-identification/README.md). Log 11 showed pitch sensitivity and the yaw delay reached its lower bound. Zero is an unresolved estimate. Keep yaw on native control pending further evidence.

The [axis adapter](../src/lib/rate_control/HoverIndiAxis.hpp) reads rates and filtered derivatives in hover body coordinates. Surface commands already include native trim and scaling on entry. The yaw sign changes at the FW boundary in both directions. The [controller](../src/lib/rate_control/HoverIndi.hpp) computes

```text
desired acceleration = K × (rate setpoint − measured rate)
candidate = aligned command + (desired acceleration − measured acceleration) / B
```

The aligned command follows the previous selected output through three first-order filters. DLY approximates transport phase at low frequency. LAG models the effective actuator pole. A 5.3 ms filter approximates the additional derivative filtering observed with the 40 Hz gyro and 30 Hz derivative settings. The estimate uses normalized requests and has no direct feedback of motor speed or loaded surface position. Recheck delay, coupling, authority and filtering when the operating point or hardware changes.

## Guards and telemetry

- Require armed attitude and rate control, reported rotary-wing tailsitter mode outside transition, no failsafe, no landed or maybe-landed indication, and no integral reset. Roll requires MC battery scaling off. Surfaces require unlocked elevons.
- Rate target and allocator status must be no older than 100 ms. Gyro age and interval must be at most 20 ms. Repeated or reversed samples reseed from native torque. Nonfinite inputs, invalid settings and absolute unallocated torque above 0.001 return control to the native path.
- Candidate changes are limited to 12 normalized units/s relative to the last command and bounded to ±1. Entry seeds from native torque and blends over 250 ms in active mode. Once fully active the corresponding native integral is reset each update. Exit is immediate and can cause a command step. Neither blending nor the candidate slew limit guarantees a smooth fallback.
- [hover_indi_status](../msg/HoverIndiStatus.msg) uses multiple instances. Identify axes by the axis field (0 roll, 1 pitch, 2 yaw). Compare native, aligned, candidate and selected commands with measured and desired acceleration. A valid shadow sample has zero blend and native output. The [default logger](../src/modules/logger/logged_topics.cpp) subscribes to all three instances. The existing hover gain topics still describe the native controllers.

## Verification

- The seven [controller tests](../src/lib/rate_control/HoverIndiTest.cpp) passed in a standalone host GoogleTest build. They check native pass-through, shadow history, signed response, blending, limits, allocator rejection, bad samples and timing. They are also registered with PX4. The full PX4 test suite was not run.
- An offline shadow check fed the compiled core the measured rate and derivative at each gyro sample from [Vehicle 15 logs 9, 10, 11 and 14](../../advanced-class-2026-2027/testing/flight-tests/2026-12-18/post-flight.md). Each sweep excluded the first and last 0.5 s. The last published total rate target and torque request were both less than 10 ms old. All 125,128 outputs equaled their supplied native torques and candidates stayed finite within ±1. Exact timestamp matching alone discarded samples, so the full check used the latest available publications. It assumed eligibility and zero allocator residual. It does not exercise onboard scheduling, the uORB guards or closed-loop performance.
- WSL build `make -j12 px4_fmu-v6c_pennair_advanced` passed with the working-tree edits. The cache initially had a different MAVLink generator. Restoring the pinned pymavlink revision `fcaa2c7d25` fixed the compile errors. Board ID 56, base hash, decoded image size (1,905,440 of 1,966,080 bytes), 15 INDI parameters and all three disabled defaults were checked. Package SHA-256 is `7bd2404f94754298bb24ef280c1ab1c7dd0280d2fc68c53279023566d86ff143`. The base hash alone cannot distinguish these edits.
- The [Flight 1 crosswind comparison](../../advanced-class-2026-2027/testing/simulations/2026-12-29-hover-indi/post-simulation.md) integrated these changes locally with trim PR 14. The trim-only baseline and all four active INDI sets failed the contact tilt check. The direct VTOL state changed up to 4.17 ms before the last blended command at front entry. The integrated SITL and Advanced board builds passed. No hardware or flight testing was performed.
