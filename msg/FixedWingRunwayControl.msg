# Auxiliary control fields for fixed-wing runway takeoff/landing

# Passes information from the FixedWingModeManager to the FixedWingAttitudeController

uint64 timestamp # [us] time since system start

bool wheel_steering_enabled		# Flag that enables the wheel steering.
float32 wheel_steering_nudging_rate	# [norm] [@range -1, 1] [FRD] Manual wheel nudging, added to controller output. NAN is interpreted as 0.

bool takeoff_ground_roll		# True during runway takeoff before rotation (throttle ramp and ground roll)
float32 runway_heading			# [rad] [@range -pi, pi] Heading to hold during the ground roll. NAN: hold the heading at the start of the roll.
