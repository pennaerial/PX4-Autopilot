# PX4 lint checks for Penn AiR

Keep the [existing compiler warnings](../cmake/px4_add_common_flags.cmake) for accidental
assignment in conditions, variable shadowing and uninitialized reads. Avoid a blanket
conversion ban. For example, [heading settling](https://github.com/pennaerial/PX4-Autopilot/blob/6d104acb1278585e4e16b917087d8148c8b1aa63/src/modules/navigator/TransitionHeadingSettling.hpp#L48-L69)
bounds elapsed microseconds before converting to float.

## Review ignored parameter reads

In `advanced/flight` at `6d104acb12`, Penn AiR added four unchecked `param_get` calls
in transition control, fixed-wing rate control and MAVLink. Check whether each fallback
is intentional if a read fails. [PX4's C++ wrapper](../src/lib/parameters/param.h)
redirects typed reads to `param_get_cplusplus`, so include both names.

To review these files with Clang-Tidy 18 and an existing Clang SITL compilation database,
run this optional command from the flight checkout. Compare warnings with the PR diff.

```sh
clang-tidy -p build/px4_sitl_default-clang \
  --config='{"Checks":"-*,bugprone-unused-return-value","CheckOptions":{"bugprone-unused-return-value.CheckedFunctions":"::param_get;::param_get_cplusplus"}}' \
  src/modules/flight_mode_manager/tasks/Transition/FlightTaskTransition.cpp \
  src/modules/fw_rate_control/FixedwingRateControl.cpp \
  src/modules/mavlink/mavlink_receiver.cpp
```
