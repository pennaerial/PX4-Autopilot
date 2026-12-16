# Selected tailsitter hover rate gains, in hover body axes [roll, pitch, yaw].
# Motor topic uses index 0. Surface topic uses indices 1 and 2. Unused entries are zero.
# Includes roll K and surface airspeed scaling, before trim, saturation and battery compensation.
# Integral gain is the configured coefficient. State and anti-windup gates still apply.
uint64 timestamp  # [us] Time since system start
float32[3] p
float32[3] i
float32[3] d
float32[3] ff
uint8 explicit_axes  # Bit 0 roll, 1 pitch, 2 yaw. Set when all terms on that axis are dedicated.

# TOPICS hover_motor_gains hover_surface_gains
