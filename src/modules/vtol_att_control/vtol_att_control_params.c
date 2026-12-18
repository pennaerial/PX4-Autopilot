/****************************************************************************
 *
 *   Copyright (c) 2014-2023 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file vtol_att_control_params.c
 * Parameters for vtol attitude controller.
 *
 * @author Roman Bapst <roman@px4.io>
 * @author Sander Smeets <sander@droneslab.com>
 */

/**
 * VTOL Type (Tailsitter=0, Tiltrotor=1, Standard=2)
 *
 * @value 0 Tailsitter
 * @value 1 Tiltrotor
 * @value 2 Standard
 * @min 0
 * @max 2
 * @reboot_required true
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_INT32(VT_TYPE, 0);

/**
 * Lock control surfaces in hover
 *
 * If set to 1 the control surfaces are locked at the disarmed value in multicopter mode.
 *
 * @boolean
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_INT32(VT_ELEV_MC_LOCK, 1);

/**
 * Duration of a front transition
 *
 * Time in seconds used for a transition
 *
 * @unit s
 * @min 0.1
 * @max 20.00
 * @increment 1
 * @decimal 2
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_F_TRANS_DUR, 5.0f);

/**
 * Maximum duration of a back transition
 *
 * Transition is also declared over if the groundspeed drops below MPC_XY_CRUISE.
 *
 * @unit s
 * @min 0.1
 * @max 20.00
 * @increment 1
 * @decimal 2
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_B_TRANS_DUR, 10.0f);

/**
 * Target throttle value for the transition to fixed-wing flight.
 *
 * @min 0.0
 * @max 1.0
 * @increment 0.01
 * @decimal 3
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_F_TRANS_THR, 1.0f);

/**
 * Approximate deceleration during back transition
 *
 * Used to calculate back transition distance in an auto mode.
 * For standard vtol and tiltrotors a controller is used to track this value during the transition.
 *
 * @unit m/s^2
 * @min 0.5
 * @max 10
 * @increment 0.1
 * @decimal 2
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_B_DEC_MSS, 2.0f);

/**
 * Transition blending airspeed
 *
 * Airspeed at which we can start blending both fw and mc controls. Set to 0 to disable.
 *
 * @unit m/s
 * @min 0.00
 * @max 30.00
 * @increment 1
 * @decimal 2
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_ARSP_BLEND, 8.0f);

/**
 * Transition airspeed
 *
 * Airspeed at which we can switch to fw mode
 *
 * @unit m/s
 * @min 0.00
 * @max 30.00
 * @increment 1
 * @decimal 2
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_ARSP_TRANS, 10.0f);

/**
 * Front transition timeout
 *
 * Time in seconds after which transition will be cancelled.
 *
 * @unit s
 * @min 0.1
 * @max 30.00
 * @increment 1
 * @decimal 2
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_TRANS_TIMEOUT, 15.0f);

/**
 * Front transition minimum time
 *
 * Minimum time in seconds for front transition.
 *
 * @unit s
 * @min 0.0
 * @max 20.0
 * @increment 0.1
 * @decimal 1
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_TRANS_MIN_TM, 2.0f);

/**
 * Quad-chute altitude
 *
 * Minimum altitude for fixed-wing flight. When the vehicle is in fixed-wing mode
 * and the altitude drops below this altitude (relative altitude above local origin),
 * it will instantly switch back to MC mode and execute behavior defined in COM_QC_ACT.
 *
 * @unit m
 * @min 0.0
 * @max 200.0
 * @increment 1
 * @decimal 1
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_FW_MIN_ALT, 0.0f);

/**
 * Quad-chute uncommanded descent threshold
 *
 * Altitude error threshold for quad-chute triggering during fixed-wing flight.
 * The check is only active if altitude is controlled and the vehicle is below the current altitude reference.
 * The altitude error is relative to the highest altitude the vehicle has achieved since it has flown below the current
 * altitude reference.
 *
 * Set to 0 do disable.
 *
 * @unit m
 * @min 0.0
 * @max 200.0
 * @increment 1
 * @decimal 1
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_QC_ALT_LOSS, 0.0f);

/**
 * Quad-chute transition altitude loss threshold
 *
 * Altitude loss threshold for quad-chute triggering during VTOL transition to fixed-wing flight
 * in altitude-controlled flight modes.
 * Active until 5s after completing transition to fixed-wing.
 * If the current altitude is more than this value below the altitude at the beginning of the
 * transition, it will instantly switch back to MC mode and execute behavior defined in COM_QC_ACT.
 *
 * Set to 0 do disable this threshold.
 *
 * @unit m
 * @min 0
 * @max 50
 * @increment 1
 * @decimal 1
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_QC_T_ALT_LOSS, 20.0f);

/**
 * Quad-chute max pitch threshold
 *
 * Absolute pitch threshold for quad-chute triggering in FW mode.
 * Above this the vehicle will transition back to MC mode and execute behavior defined in COM_QC_ACT.
 * Set to 0 do disable this threshold.
 *
 * @unit deg
 * @min 0
 * @max 180
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_INT32(VT_FW_QC_P, 0);

/**
 * Quad-chute max roll threshold
 *
 * Absolute roll threshold for quad-chute triggering in FW mode.
 * Above this the vehicle will transition back to MC mode and execute behavior defined in COM_QC_ACT.
 * Set to 0 do disable this threshold.
 *
 * @unit deg
 * @min 0
 * @max 180
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_INT32(VT_FW_QC_R, 0);

/**
 * Quad-chute maximum height
 *
 * Maximum height above the ground (if available, otherwise above
 * Home if available, otherwise above the local origin) where triggering a quad-chute is possible.
 * At high altitudes there is a big risk to deplete the battery and therefore crash if quad-chuting there.
 *
 * @unit m
 * @min 0
 * @increment 1
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_INT32(VT_FW_QC_HMAX, 0);

/**
 * Airspeed-less front transition time (open loop)
 *
 * The duration of the front transition when there is no airspeed feedback available.
 * When airspeed is used, transition timeout is declared if airspeed does not
 * reach VT_ARSP_BLEND after this time.
 *
 * @unit s
 * @min 1.0
 * @max 30.0
 * @increment 0.5
 * @decimal 1
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_F_TR_OL_TM, 6.0f);

/**
 * Differential thrust in forwards flight.
 *
 * Enable differential thrust seperately for roll, pitch, yaw in forward (fixed-wing) mode.
 * The effectiveness of differential thrust around the corresponding axis can be
 * tuned by setting VT_FW_DIFTHR_S_R / VT_FW_DIFTHR_S_P / VT_FW_DIFTHR_S_Y.
 *
 * @min 0
 * @max 7
 * @bit 0 Yaw
 * @bit 1 Roll
 * @bit 2 Pitch
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_INT32(VT_FW_DIFTHR_EN, 0);

/**
 * Roll differential thrust factor in forward flight
 *
 * Differential thrust in forward flight is enabled via VT_FW_DIFTHR_EN.
 *
 * @min 0.0
 * @max 2.0
 * @decimal 2
 * @increment 0.1
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_FW_DIFTHR_S_R, 1.f);

/**
 * Pitch differential thrust factor in forward flight
 *
 * Differential thrust in forward flight is enabled via VT_FW_DIFTHR_EN.
 *
 * @min 0.0
 * @max 2.0
 * @decimal 2
 * @increment 0.1
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_FW_DIFTHR_S_P, 1.f);

/**
 * Yaw differential thrust factor in forward flight
 *
 * Differential thrust in forward flight is enabled via VT_FW_DIFTHR_EN.
 *
 * @min 0.0
 * @max 2.0
 * @decimal 2
 * @increment 0.1
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_FW_DIFTHR_S_Y, 0.1f);

/**
 * Backtransition deceleration setpoint to pitch I gain.
 *
 * @unit rad s/m
 * @min 0
 * @max 0.3
 * @decimal 2
 * @increment 0.05
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_B_DEC_I, 0.1f);

/**
 * Minimum pitch angle during hover.
 *
 * Any pitch setpoint below this value is translated to a forward force by the fixed-wing forward actuation if
 * VT_FWD_TRHUST_EN is set.
 *
 * @unit deg
 * @min -10.0
 * @max 45.0
 * @increment 0.1
 * @decimal 1
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_PITCH_MIN, -5.0f);

/**
 * Minimum pitch angle during hover landing.
 *
 * Overrides VT_PITCH_MIN when the vehicle is in LAND mode (hovering).
 * During landing it can be beneficial to reduce the pitch angle to reduce the generated lift in head wind.
 *
 * @unit deg
 * @min -10.0
 * @max 45.0
 * @increment 0.1
 * @decimal 1
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_LND_PITCH_MIN, -5.0f);

/**
 * Spoiler setting while landing (hover)
 *
 * @unit norm
 * @min -1
 * @max 1
 * @decimal 1
 * @increment 0.1
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_SPOILER_MC_LD, 0.f);

/**
 * Minimum thrust during back-transition (tailsitter only)
 *
 * Lower limit on the collective thrust while transitioning from fixed-wing to hover.
 * Keeping thrust up maintains prop wash over the control surfaces. Usually combined with
 * VT_B_CLMB_MAX, otherwise the altitude controller works against the extra thrust.
 *
 * Set to 0 to disable (thrust purely from the multicopter altitude controller).
 *
 * @unit norm
 * @min 0.0
 * @max 1.0
 * @increment 0.01
 * @decimal 2
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_B_THR_MIN, 0.0f);

/**
 * Maximum climb rate accepted during back-transition (tailsitter only)
 *
 * By default the multicopter altitude controller holds altitude during the back-transition and
 * cuts thrust when the still-flying wing makes the vehicle climb. With this set, climbs up to
 * this rate are accepted instead: thrust (and prop wash over the control surfaces) stays up,
 * and forward speed is traded for height, which shortens the back-transition distance.
 * Faster climbs are pulled back to this rate; descents are still corrected.
 * Expect a height gain of up to roughly v^2/(2g) (about 15-20 m from 18-20 m/s).
 *
 * Set to 0 to disable (hold altitude).
 *
 * @unit m/s
 * @min 0.0
 * @max 10.0
 * @increment 0.5
 * @decimal 1
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_B_CLMB_MAX, 0.0f);

/**
 * Low-speed control surface scaling during back-transition (tailsitter only)
 *
 * Without a used airspeed sensor, the fixed-wing rate controller (which drives the control
 * surfaces of a tailsitter in hover and transitions) scales its gains for trim airspeed during
 * the back-transition, but for stall airspeed in hover. This gives the control surfaces less
 * authority exactly when they have to rotate the vehicle against the still-flying wing.
 * When enabled, stall airspeed is also assumed during the back-transition, so the surface gains
 * there match hover (feed-forward x FW_AIRSPD_TRIM/FW_AIRSPD_STALL, P x its square) without
 * changing the cruise tuning.
 *
 * @boolean
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_INT32(VT_B_STALL_SCL, 0);

/**
 * Maximum pitch setpoint lead during back-transition (tailsitter only)
 *
 * Limits how far the back-transition pitch setpoint may run ahead of the actual vehicle
 * attitude. The setpoint still ramps towards hover at the rate given by VT_B_TRANS_DUR, but
 * waits for the vehicle if it falls behind by more than this angle. This prevents the control
 * surfaces from saturating against aerodynamic resistance and then over-rotating the
 * vehicle once that resistance drops as speed bleeds off.
 * A smaller lead also means less control-surface command while the vehicle is behind, so don't
 * set it tighter than the lag seen in good transitions (35-40 deg is a reasonable start).
 *
 * Set to 0 to disable (open-loop, time-based pitch ramp).
 *
 * @unit deg
 * @min 0.0
 * @max 90.0
 * @increment 1
 * @decimal 0
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_B_PITCH_LEAD, 0.0f);

/**
 * Maximum ground speed to complete back-transition (tailsitter only)
 *
 * The back-transition is only declared complete on attitude once the horizontal ground
 * speed is also below this value. Prevents handing over to hover while the vehicle is still
 * fast, which makes the hover controller command a large pitch-back to brake.
 * VT_B_TRANS_TOUT still ends the transition regardless of speed.
 *
 * Set to 0 to disable (complete on attitude alone).
 *
 * @unit m/s
 * @min 0.0
 * @max 30.0
 * @increment 0.5
 * @decimal 1
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_B_HOV_SPD, 0.0f);

/**
 * Back-transition timeout (tailsitter only)
 *
 * Time after which the back-transition is ended and the vehicle switches to hover, whether
 * or not the attitude and speed conditions were met.
 * Should be longer than VT_B_TRANS_DUR when VT_B_PITCH_LEAD or VT_B_HOV_SPD are used, as
 * those can make the transition take longer than the nominal pitch ramp.
 *
 * Set to 0 to use VT_B_TRANS_DUR as the timeout.
 *
 * @unit s
 * @min 0.0
 * @max 40.0
 * @increment 1
 * @decimal 1
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_B_TRANS_TOUT, 0.0f);

/**
 * Maximum wait for VT_B_HOV_SPD once vertical (tailsitter only)
 *
 * Once the back-transition has reached the hover pitch, wait at most this long for the ground
 * speed to drop below VT_B_HOV_SPD, then switch to hover anyway. The transition holds the vehicle
 * vertical without leaning into the wind, so in wind it drifts at about the wind speed and may
 * never get slow enough.
 *
 * Set to 0 to wait until VT_B_TRANS_TOUT.
 *
 * @unit s
 * @min 0.0
 * @max 20.0
 * @increment 0.5
 * @decimal 1
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_B_SPD_WAIT, 3.0f);

/**
 * Correct cross-track drift during tailsitter mission back transition
 *
 * Use the straight incoming mission leg at transition entry as a reference.
 * Bank toward the line and damp lateral ground velocity. Experimental.
 *
 * @boolean
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_INT32(VT_B_PATH_EN, 0);

/**
 * Back-transition cross-track position gain
 *
 * Lateral acceleration per metre of displacement from the mission leg (1/s^2).
 * Zero disables the displacement term.
 *
 * @min 0
 * @decimal 2
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_B_PATH_P, 0.20f);

/**
 * Back-transition cross-track velocity gain
 *
 * Lateral acceleration per m/s of ground velocity across the mission leg (1/s).
 * Zero disables the velocity term.
 *
 * @min 0
 * @decimal 2
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_B_PATH_D, 0.80f);

/**
 * Maximum additional bank for back-transition path correction
 *
 * Limits the magnitude of the tilt added to the nominal pitch-up command.
 * Zero suppresses the correction.
 *
 * @unit deg
 * @min 0
 * @max 90
 * @decimal 1
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_B_PATH_ANG, 8.0f);

/**
 * Experimental measured-angle tailsitter back transition
 *
 * Replaces the timed ramp and delayed pitch integral for a new transition.
 * Requires a positive VT_B_TRANS_TOUT. Settings are sampled at entry.
 * Leave disabled outside simulation and controlled development.
 *
 * @boolean
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_INT32(VT_B_TR_EN, 0);

/**
 * Experimental measured-attitude tailsitter front transition
 *
 * Simulation only. Hold departure heading and fade initial lateral tilt.
 * Requires valid sensor airspeed throughout. Missing data rejects entry
 * or triggers a quad-chute. Direct requests use measured hover heading.
 *
 * @boolean
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_INT32(VT_F_WIND_EN, 0);

/**
 * Back-transition pitch feedforward budget
 *
 * Normalized demand including existing rate feedforward, not servo travel.
 * Zero disables extra effort. No physical value has been established.
 *
 * @min 0
 * @max 0.30
 * @decimal 3
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_B_TRIM, 0.0f);

/**
 * Remaining angle at start of pitch trim fade
 *
 * Positive pitch rate anticipates the fade. Trim is zero by capture.
 *
 * @min 15
 * @max 85
 * @unit deg
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_B_FADE, 45.0f);

/**
 * Pitch-up lead limit in measured-angle mode
 *
 * High closing rates permit up to 24 degrees of braking lag.
 *
 * @min 1
 * @max 12
 * @unit deg
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_B_TR_LEAD, 6.0f);

/**
 * Maximum deliberate lean past vertical in measured-angle mode
 *
 * Scheduled on positive ground velocity along the entry direction.
 * Only applies during back transition, not after multicopter handoff.
 *
 * @min 0
 * @max 12
 * @unit deg
 * @group VTOL Attitude Control
 */
PARAM_DEFINE_FLOAT(VT_B_LEAN, 0.0f);
