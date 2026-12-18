uint64 timestamp                 # controller time (us)
uint64 timestamp_sample          # attitude sample time (us)
float32 remaining                # rad, positive before vertical in the entry plane
float32 pitch_rate               # rad/s, positive toward hover
float32 pitch_target             # rad, zero upright
float32 brake_lean               # rad, deliberate tilt past upright
float32 budget                   # normalized pitch feedforward budget before rate FF deduction
bool active                      # measured-angle mode owns this back transition
bool captured                    # attitude and rate inside handoff bounds
