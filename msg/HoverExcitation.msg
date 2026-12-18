# Reference actually summed in mc_att_control, in hover body axes.
uint64 timestamp             # [us] Same as vehicle_rates_setpoint.timestamp
uint64 source_timestamp      # [us] AutotuneAttitudeControlStatus timestamp
uint64 run_id                # [us] Start timestamp of this request
uint32 sequence              # Applied sample number, starting at 1
float32[3] rate_sp           # [rad/s] Applied injection, zero during pauses or rejection
float32[3] requested_rate_sp # [rad/s] Active injection before rate limiting, zero during pauses and stops
float32[3] base_rate_sp      # [rad/s] Before injection
float32[3] total_rate_sp     # [rad/s] Final vehicle_rates_setpoint, same publication
uint8 ORB_QUEUE_LENGTH = 8
uint8 state                  # AutotuneAttitudeControlStatus.STATE_*
uint8 mode                   # MC_AT_EXC
uint8 timing_version         # 1 elapsed-time A/log chirp, 2 fixed multisine profile v1
uint8 waveform               # Bound MC_AT_SW_TYPE: 0 logarithmic chirp, 1 fixed multisine
uint8 rate_limit_mask        # Bits 0/1/2 for roll/pitch/yaw sweep clipping on this sample only
uint8 reason                 # AutotuneAttitudeControlStatus.STOP_*
