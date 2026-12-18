/****************************************************************************
 *
 *   Copyright (c) 2015-2023 PX4 Development Team. All rights reserved.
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
* @file tailsitter.cpp
*
* @author Roman Bapst 		<bapstroman@gmail.com>
* @author David Vorsin     <davidvorsin@gmail.com>
*
*/

#include "tailsitter.h"
#include "vtol_att_control_main.h"
#include <lib/geo/geo.h>
#include <px4_platform_common/events.h>

using namespace matrix;

const Quatf Tailsitter::_q_fw_to_mc{Eulerf{0.f, M_PI_2_F, 0.f}};

Tailsitter::Tailsitter(VtolAttitudeControl *attc) :
	VtolType(attc)
{
	_trim_pub.advertise();
}

void
Tailsitter::parameters_update()
{
	VtolType::updateParams();

}

Eulerf Tailsitter::getFixedWingAttitudeEuler() const
{
	// Tailsitter attitude is estimated in MC frame; rotate it to FW frame before checking FW limits.
	return Eulerf(Quatf(_v_att->q) * _q_fw_to_mc);
}

bool Tailsitter::isPitchExceeded()
{
	if (_common_vtol_mode != mode::FIXED_WING) {
		return false;
	}

	// fixed-wing maximum pitch angle
	if (_param_vt_fw_qc_p.get() > 0) {
		const Eulerf euler = getFixedWingAttitudeEuler();

		if (fabsf(euler.theta()) > fabsf(math::radians(static_cast<float>(_param_vt_fw_qc_p.get())))) {
			return true;
		}
	}

	return false;
}

bool Tailsitter::isRollExceeded()
{
	if (_common_vtol_mode != mode::FIXED_WING) {
		return false;
	}

	// fixed-wing maximum roll angle
	if (_param_vt_fw_qc_r.get() > 0) {
		const Eulerf euler = getFixedWingAttitudeEuler();

		if (fabsf(euler.phi()) > fabsf(math::radians(static_cast<float>(_param_vt_fw_qc_r.get())))) {
			return true;
		}
	}

	return false;
}

void Tailsitter::update_vtol_state()
{
	/* simple logic using a two way switch to perform transitions.
	 * after flipping the switch the vehicle will start tilting in MC control mode, picking up
	 * forward speed. After the vehicle has picked up enough and sufficient pitch angle the uav will go into FW mode.
	 * For the backtransition the pitch is controlled in MC mode again and switches to full MC control reaching the sufficient pitch angle.
	*/


	if (_vtol_vehicle_status->fixed_wing_system_failure) {
		// Failsafe event, switch to MC mode immediately
		if (_vtol_mode != vtol_mode::MC_MODE) {
			_bridge_fw_thrust = _vtol_mode == vtol_mode::FW_MODE;
			_transition_start_timestamp = hrt_absolute_time();
		}

		_vtol_mode = vtol_mode::MC_MODE;

	} else if (!_attc->is_fixed_wing_requested()) {

		switch (_vtol_mode) { // user switchig to MC mode
		case vtol_mode::MC_MODE:
			break;

		case vtol_mode::FW_MODE:
			resetTransitionStates();
			_bridge_fw_thrust = true;
			_vtol_mode = vtol_mode::TRANSITION_BACK;
			_back_trans_vertical_since = 0;
			captureBackTransitionLeg();
			beginTrimTransition();

			if (_param_trim_enabled.get() && !_trim_state.active) {
				events::send(events::ID("vtol_att_ctrl_back_rejected"), events::Log::Warning,
					     "Measured-angle back transition unavailable, using timed transition");
			}

			break;

		case vtol_mode::TRANSITION_FRONT_P1:
			// failsafe into multicopter mode
			_vtol_mode = vtol_mode::MC_MODE;
			break;

		case vtol_mode::TRANSITION_BACK: {
				const float pitch = Eulerf(Quatf(_v_att->q)).theta();
				const bool fault = _trim_state.active && (_trim_invalid || _attitude_reset != _v_att->quat_reset_counter
							|| hrt_elapsed_time(&_trim_state.timestamp) > 100_ms);

				if (fault) {
					_attc->quadchute(QuadchuteReason::BackTransitionInvalid);
					_vtol_mode = vtol_mode::MC_MODE;
					break;
				}

				const bool pitch_reached = _trim_state.active
							   ? (_trim_state.captured && back_transition::fresh(hrt_absolute_time(), _trim_state.timestamp_sample, 100_ms))
							   : pitch >= PITCH_THRESHOLD_AUTO_TRANSITION_TO_MC;

				// optionally also require the vehicle to have slowed down before handing over to hover
				bool slow_enough = true;

				if (_trim_state.active && _param_vt_b_hov_spd.get() > FLT_EPSILON
				    && (!_local_pos->v_xy_valid || !back_transition::fresh(hrt_absolute_time(), _local_pos->timestamp_sample, 300_ms))) {
					slow_enough = false;

				} else if (_param_vt_b_hov_spd.get() > FLT_EPSILON && _local_pos->v_xy_valid) {
					slow_enough = Vector2f(_local_pos->vx, _local_pos->vy).norm() <= _param_vt_b_hov_spd.get();
				}

				// don't wait for the speed forever once vertical: in wind the vehicle drifts at about the wind
				// speed while the transition holds it vertical, so it may never get slow enough
				bool waited_long_enough = false;

				if (pitch_reached) {
					if (_back_trans_vertical_since == 0) {
						_back_trans_vertical_since = hrt_absolute_time();
					}

					waited_long_enough = _param_vt_b_spd_wait.get() > FLT_EPSILON
							     && hrt_elapsed_time(&_back_trans_vertical_since) > _param_vt_b_spd_wait.get() * 1_s;

				} else {
					_back_trans_vertical_since = 0;
				}

				const float legacy_timeout = (_param_vt_b_trans_tout.get() > FLT_EPSILON)
						      ? math::max(_param_vt_b_trans_tout.get(), _param_vt_b_trans_dur.get())
						      : _param_vt_b_trans_dur.get();

				// check if we have reached pitch angle (and speed) to switch to MC mode
				const bool expired = _trim_state.active
						     ? hrt_elapsed_time(&_transition_start_timestamp) > _trim_config.timeout * 1_s
						     : _time_since_trans_start > legacy_timeout;

				const bool settled = !_trim_state.active || (_back_trans_vertical_since
						     && hrt_elapsed_time(&_back_trans_vertical_since) >= 200_ms);

				if (expired && _trim_state.active) {
					_attc->quadchute(QuadchuteReason::TransitionTimeout);
				}

				if ((pitch_reached && settled && (slow_enough || waited_long_enough)) || expired) {
					_vtol_mode = vtol_mode::MC_MODE;
				}

				break;
			}
		}

	} else {  // user switchig to FW mode

		switch (_vtol_mode) {
		case vtol_mode::MC_MODE:
			// initialise a front transition
			_bridge_fw_thrust = false;
			_wind_active = _param_wind_enabled.get();

			if (_wind_active && !beginWindTransition(hrt_absolute_time())) {
				_attc->quadchute(QuadchuteReason::FrontTransitionInvalid);
				break;
			}

			_vtol_mode = vtol_mode::TRANSITION_FRONT_P1;
			resetTransitionStates();
			break;

		case vtol_mode::FW_MODE:
			break;

		case vtol_mode::TRANSITION_FRONT_P1: {

				if (_wind_active ? updateWindTransition(hrt_absolute_time()) : isFrontTransitionCompleted()) {
					_vtol_mode = vtol_mode::FW_MODE;
					_trans_finished_ts = hrt_absolute_time();
				}

				break;
			}

		case vtol_mode::TRANSITION_BACK:
			// failsafe into fixed wing mode
			_vtol_mode = vtol_mode::FW_MODE;
			_trans_finished_ts = hrt_absolute_time();
			break;
		}
	}

	if (_vtol_mode != vtol_mode::TRANSITION_FRONT_P1) {
		_wind_active = false;
	}

	if (_trim_state.active && _vtol_mode != vtol_mode::TRANSITION_BACK) {
		_trim_state = {};
		_trim_state.timestamp = hrt_absolute_time();
		_trim_pub.publish(_trim_state);
	}

	// map tailsitter specific control phases to simple control modes
	switch (_vtol_mode) {
	case vtol_mode::MC_MODE:
		_common_vtol_mode = mode::ROTARY_WING;
		_flag_was_in_trans_mode = false;
		break;

	case vtol_mode::FW_MODE:
		_common_vtol_mode = mode::FIXED_WING;
		_flag_was_in_trans_mode = false;
		break;

	case vtol_mode::TRANSITION_FRONT_P1:
		_common_vtol_mode = mode::TRANSITION_TO_FW;
		break;

	case vtol_mode::TRANSITION_BACK:
		_common_vtol_mode = mode::TRANSITION_TO_MC;
		break;
	}
}

bool Tailsitter::frontInputsValid(hrt_abstime now, vehicle_angular_velocity_s &gyro)
{
	const Quatf attitude(_v_att->q);
	return _v_control_mode->flag_armed && !_land_detected->landed
	       && _v_control_mode->flag_control_attitude_enabled && _v_control_mode->flag_control_rates_enabled
	       && _attc->fresh_sensor_airspeed() && getTransitionAirspeed() > 0.f
	       && back_transition::fresh(now, _v_att->timestamp_sample, 100_ms)
	       && attitude.isAllFinite() && fabsf(attitude.norm() - 1.f) < 0.01f
	       && back_transition::fresh(now, _mc_virtual_att_sp->timestamp, 200_ms)
	       && PX4_ISFINITE(_mc_virtual_att_sp->thrust_body[2])
	       && _gyro_sub.copy(&gyro) && back_transition::fresh(hrt_absolute_time(), gyro.timestamp_sample, 100_ms)
	       && Vector3f(gyro.xyz).isAllFinite();
}

bool Tailsitter::beginWindTransition(hrt_abstime now)
{
	vehicle_angular_velocity_s gyro{};
	const float duration = _param_vt_f_trans_dur.get();
	const float offset = math::radians(_param_fw_psp_off.get());

	if (!frontInputsValid(now, gyro) || !(duration >= 0.1f && PX4_ISFINITE(duration))
	    || !(fabsf(offset) < math::radians(29.f)) || !(getFrontTransitionTimeout() > getMinimumFrontTransitionTime())
	    || Vector3f(gyro.xyz).norm() > math::radians(30.f)) {
		return false;
	}

	const Quatf attitude = Quatf(_v_att->q).normalized();

	if (attitude.dcm_z()(2) < cosf(math::radians(35.f))) {
		return false;
	}

	const Eulerf entry(attitude);
	_departure_yaw = entry.psi();

	if (_attc->automatic_departure()) {
		const auto &hold = _attc->get_pos_sp_triplet()->current;

		if (!hold.valid || !PX4_ISFINITE(hold.yaw) || fabsf(wrap_pi(hold.yaw - entry.psi())) > math::radians(12.f)) {
			return false;
		}

		_departure_yaw = hold.yaw;
	}

	_front_guidance.start(entry.phi(), entry.theta(), entry.psi(), duration, offset);
	_front_sample = _v_att->timestamp_sample;
	_front_reset = _v_att->quat_reset_counter;
	_q_trans_sp = attitude;
	return true;
}

bool Tailsitter::updateWindTransition(hrt_abstime now)
{
	const float elapsed = (now - _transition_start_timestamp) * 1.e-6f;
	vehicle_angular_velocity_s gyro{};

	if (elapsed >= getFrontTransitionTimeout()
	    || (elapsed > getOpenLoopFrontTransitionTime() && _attc->get_calibrated_airspeed() < getBlendAirspeed())) {
		_attc->quadchute(QuadchuteReason::TransitionTimeout);
		_vtol_mode = vtol_mode::MC_MODE;
		return false;
	}

	if (!frontInputsValid(now, gyro) || _v_att->quat_reset_counter != _front_reset
	    || _v_att->timestamp_sample < _front_sample || _v_att->timestamp_sample - _front_sample > 100_ms) {
		_attc->quadchute(QuadchuteReason::FrontTransitionInvalid);
		_vtol_mode = vtol_mode::MC_MODE;
		return false;
	}

	if (_v_att->timestamp_sample == _front_sample) {
		return false;
	}

	const float dt = (_v_att->timestamp_sample - _front_sample) * 1.e-6f;
	_front_sample = _v_att->timestamp_sample;
	const Quatf attitude = Quatf(_v_att->q).normalized();
	const auto target = _front_guidance.update(Eulerf(attitude).theta(), dt);
	// Blend any residual mission heading error without a step at entry.
	const float yaw = target.yaw + math::min(elapsed, 1.f) * wrap_pi(_departure_yaw - target.yaw);
	_q_trans_sp = Eulerf(target.roll, target.pitch, yaw);

	// Check the actual nose, not MC yaw (ill-conditioned near FW flight).
	const Vector3f nose = -attitude.dcm_z();
	const float along = nose(0) * cosf(_departure_yaw) + nose(1) * sinf(_departure_yaw);
	const float tilt = atan2f(along, -nose(2));
	const float heading_error = wrap_pi(atan2f(nose(1), nose(0)) - _departure_yaw);
	const float bank = Eulerf(attitude * _q_fw_to_mc).phi();
	const bool ready = _front_guidance.ready(tilt, heading_error, bank, _attc->get_calibrated_airspeed(),
			   getTransitionAirspeed(), dt);
	return ready && elapsed >= getMinimumFrontTransitionTime();
}

void Tailsitter::beginTrimTransition()
{
	_trim_config = {_param_pitch_budget.get(), math::radians(_param_fade.get()), math::radians(_param_lead.get()),
			math::radians(_param_lean.get()), _param_vt_b_trans_tout.get()};
	_guidance = {};
	_trim_invalid = false;
	_last_gyro = 0;
	_trim_state = {};

	if (!_param_trim_enabled.get() || _param_vt_b_path_en.get() || !_trim_config.valid() || !_v_control_mode->flag_armed || _land_detected->landed) {
		return;
	}

	const Quatf attitude(_v_att->q);
	const Vector3f nose = -attitude.dcm_z();

	if (!attitude.isAllFinite() || fabsf(attitude.norm() - 1.f) > 0.01f
	    || !back_transition::fresh(hrt_absolute_time(), _v_att->timestamp_sample, 100_ms)
	    || hypotf(nose(0), nose(1)) < 0.5f) {
		return;
	}

	_entry_yaw = atan2f(nose(1), nose(0));
	_attitude_reset = _v_att->quat_reset_counter;
	_trim_state.active = true;
	_trim_state.timestamp = hrt_absolute_time();
	_trim_pub.publish(_trim_state);
}

void Tailsitter::updateTrimTransition(hrt_abstime now)
{
	vehicle_angular_velocity_s gyro{};
	const Quatf attitude(_v_att->q);
	const bool valid = _gyro_sub.copy(&gyro) && back_transition::fresh(now, gyro.timestamp_sample, 40_ms)
			   && PX4_ISFINITE(gyro.xyz[1]) && back_transition::fresh(now, _v_att->timestamp_sample, 100_ms)
			   && attitude.isAllFinite() && fabsf(attitude.norm() - 1.f) <= 0.01f
			   && _v_att->quat_reset_counter == _attitude_reset
			   && _v_control_mode->flag_armed && !_land_detected->landed
			   && _v_control_mode->flag_control_attitude_enabled && _v_control_mode->flag_control_rates_enabled;

	if (valid && _trim_state.timestamp_sample && (_v_att->timestamp_sample == _trim_state.timestamp_sample
			|| gyro.timestamp_sample == _last_gyro)) {
		// Repeated callbacks are not new sensor data. Never advance on old samples.
		return;
	}

	_trim_state.timestamp = now;
	_trim_state.captured = false;
	_trim_state.budget = 0.f;

	if (valid && (!_trim_state.timestamp_sample || (_v_att->timestamp_sample > _trim_state.timestamp_sample
			&& _v_att->timestamp_sample - _trim_state.timestamp_sample <= 100_ms
			&& gyro.timestamp_sample > _last_gyro && gyro.timestamp_sample - _last_gyro <= 100_ms))) {
		// Project the thrust axis into the entry plane. Unlike unsigned tilt this
		// changes sign at upright, also for entries pitched below the horizon.
		const Vector3f down = attitude.dcm_z();
		const Vector2f forward(cosf(_entry_yaw), sinf(_entry_yaw));
		const float along = -forward.dot(Vector2f(down(0), down(1)));
		const float remaining = atan2f(along, down(2));
		const float projection_sq = along * along + down(2) * down(2);
		const Dcmf rotation(attitude);
		const Vector3f omega(gyro.xyz);
		const Vector3f derivative = rotation * Vector3f(omega(1), -omega(0), 0.f);
		const float along_dot = -forward.dot(Vector2f(derivative(0), derivative(1)));

		if (!omega.isAllFinite() || projection_sq < 0.75f || fabsf(remaining) > math::radians(130.f)) {
			_trim_invalid = true;
			_trim_state.timestamp_sample = 0;
			_trim_pub.publish(_trim_state);
			return;
		}

		// Negative derivative of atan2(along, down.z). This includes bank coupling.
		const float closing_rate = (along * derivative(2) - down(2) * along_dot) / projection_sq;
		const float interval = _trim_state.timestamp_sample ?
				       static_cast<float>(_v_att->timestamp_sample - _trim_state.timestamp_sample) * 1.e-6f : 0.f;
		_last_gyro = gyro.timestamp_sample;
		const Vector2f velocity(_local_pos->vx, _local_pos->vy);
		const float speed = _local_pos->v_xy_valid && velocity.isAllFinite()
				    && back_transition::fresh(now, _local_pos->timestamp_sample, 300_ms)
				    ? forward.dot(velocity) : 0.f;

		const auto demand = _guidance.update(_trim_config, remaining, closing_rate, speed, interval);
		_q_trans_sp = Eulerf(0.f, demand.pitch, _entry_yaw);
		_trim_state.timestamp_sample = _v_att->timestamp_sample;
		_trim_state.remaining = remaining;
		_trim_state.pitch_rate = closing_rate;
		_trim_state.pitch_target = demand.pitch;
		_trim_state.brake_lean = demand.lean;
		_trim_state.budget = demand.budget;
		_trim_state.captured = demand.captured && omega.norm() <= math::radians(10.f) && down(2) >= cosf(math::radians(16.f));

	} else {
		// Report a failed transition on the next state-machine tick.
		_trim_invalid = true;
		_trim_state.timestamp_sample = 0;
	}

	_trim_pub.publish(_trim_state);
}

void Tailsitter::update_transition_state()
{
	VtolType::update_transition_state();

	const hrt_abstime now = hrt_absolute_time();

	// we need the incoming (virtual) mc attitude setpoints to be recent, otherwise return (means the previous setpoint stays active)
	if (_mc_virtual_att_sp->timestamp < (now - 1_s)) {
		return;
	}

	if (_wind_active) {
		// Guidance is advanced in the state machine, once per attitude sample.
		_q_trans_sp.copyTo(_v_att_sp->q_d);
		_v_att_sp->yaw_sp_move_rate = 0.f;
		_v_att_sp->thrust_body[2] = _mc_virtual_att_sp->thrust_body[2];
		_v_att_sp->timestamp = now;
		return;
	}

	if (!_flag_was_in_trans_mode) {
		_flag_was_in_trans_mode = true;

		if (_vtol_mode == vtol_mode::TRANSITION_BACK) {
			// calculate rotation axis for transition.
			_q_trans_start = Quatf(_v_att->q);
			Vector3f z = -_q_trans_start.dcm_z();
			_trans_rot_axis = z.cross(Vector3f(0.f, 0.f, -1.f));

			// as heading setpoint we choose the heading given by the direction the vehicle points
			const float yaw_sp = atan2f(z(1), z(0));

			// the intial attitude setpoint for a backtransition is a combination of the current fw pitch setpoint,
			// the yaw setpoint and zero roll since we want wings level transition.
			// If for some reason the fw attitude setpoint is not recent then don't use it and assume 0 pitch
			if (_fw_virtual_att_sp->timestamp > (now - 1_s)) {
				const float pitch_body = Eulerf(Quatf(_fw_virtual_att_sp->q_d)).theta();
				_q_trans_start = Eulerf(0.f, pitch_body, yaw_sp);

			} else {
				_q_trans_start = Eulerf(0.f, 0.f, yaw_sp);
			}

			// attitude during transitions are controlled by mc attitude control so rotate the desired attitude to the
			// multirotor frame
			_q_trans_start = _q_trans_start * Quatf(Eulerf(0, -M_PI_2_F, 0));

			// tilt of the start setpoint away from hover, used by the closed-loop pitch ramp
			_back_trans_tilt_start = acosf(math::constrain(Dcmf(_q_trans_start)(2, 2), -1.f, 1.f));
			_back_trans_angle = 0.f;

		} else if (_vtol_mode == vtol_mode::TRANSITION_FRONT_P1) {
			// initial attitude setpoint for the transition should be with wings level
			const Eulerf setpoint_euler(Quatf(_mc_virtual_att_sp->q_d));
			_q_trans_start = Eulerf(0.f, setpoint_euler.theta(), setpoint_euler.psi());
			Vector3f x = Dcmf(Quatf(_v_att->q)) * Vector3f(1.f, 0.f, 0.f);
			_trans_rot_axis = -x.cross(Vector3f(0.f, 0.f, -1.f));
		}

		_q_trans_sp = _q_trans_start;
	}

	// ensure input quaternions are exactly normalized because acosf(1.00001) == NaN
	_q_trans_sp.normalize();

	// tilt angle (zero if vehicle nose points up (hover))
	const float cos_tilt = math::constrain(_q_trans_sp(0) * _q_trans_sp(0) - _q_trans_sp(1) * _q_trans_sp(1) -
					       _q_trans_sp(2) * _q_trans_sp(2) + _q_trans_sp(3) * _q_trans_sp(3), -1.f, 1.f);
	const float tilt = acosf(cos_tilt);

	if (_vtol_mode == vtol_mode::TRANSITION_FRONT_P1) {

		// calculate pitching rate - and constrain to at least 0.1s transition time
		const float trans_pitch_rate = M_PI_2_F / math::max(_param_vt_f_trans_dur.get(), 0.1f);

		if (tilt < M_PI_2_F - math::radians(_param_fw_psp_off.get())) {
			_q_trans_sp = Quatf(AxisAnglef(_trans_rot_axis,
						       _time_since_trans_start * trans_pitch_rate)) * _q_trans_start;
		}

	} else if (_vtol_mode == vtol_mode::TRANSITION_BACK && _trim_state.active) {
		updateTrimTransition(now);

	} else if (_vtol_mode == vtol_mode::TRANSITION_BACK) {

		// calculate pitching rate - and constrain to at least 0.1s transition time
		const float trans_pitch_rate = M_PI_2_F / math::max(_param_vt_b_trans_dur.get(), 0.1f);

		if (_param_vt_b_pitch_lead.get() > FLT_EPSILON) {
			// closed-loop ramp: advance at the nominal rate, but never more than VT_B_PITCH_LEAD ahead of
			// how far the vehicle has actually rotated towards hover
			const float tilt_vehicle = acosf(math::constrain(Dcmf(Quatf(_v_att->q))(2, 2), -1.f, 1.f));
			const float progress_vehicle = math::max(_back_trans_tilt_start - tilt_vehicle, 0.f);

			_back_trans_angle += trans_pitch_rate * _transition_dt;
			_back_trans_angle = math::min(_back_trans_angle, progress_vehicle + math::radians(_param_vt_b_pitch_lead.get()));
			_back_trans_angle = math::constrain(_back_trans_angle, 0.f, _back_trans_tilt_start);

			_q_trans_sp = Quatf(AxisAnglef(_trans_rot_axis, _back_trans_angle)) * _q_trans_start;

		} else if (tilt > 0.01f) {
			_q_trans_sp = Quatf(AxisAnglef(_trans_rot_axis,
						       _time_since_trans_start * trans_pitch_rate)) * _q_trans_start;
		}
	}

	_v_att_sp->thrust_body[2] = _mc_virtual_att_sp->thrust_body[2];

	if (_vtol_mode == vtol_mode::TRANSITION_BACK) {
		const float progress = math::constrain(_time_since_trans_start / B_TRANS_THRUST_BLENDING_DURATION, 0.f, 1.f);
		blendThrottleBeginningBackTransition(progress);

		// thrust floor (note: MC thrust is negative z)
		if (_param_vt_b_thr_min.get() > FLT_EPSILON) {
			_v_att_sp->thrust_body[2] = math::min(_v_att_sp->thrust_body[2], -_param_vt_b_thr_min.get());
		}
	}

	_v_att_sp->timestamp = hrt_absolute_time();

	if (_vtol_mode == vtol_mode::TRANSITION_BACK && !_trim_state.active && _leg_ref_timestamp != 0) {
		backTransitionAttitude().copyTo(_v_att_sp->q_d);

	} else {
		_q_trans_sp.copyTo(_v_att_sp->q_d);
	}
}

void Tailsitter::captureBackTransitionLeg()
{
	_leg_ref_timestamp = 0;
	_path_bank = 0.f;

	if (!_param_vt_b_path_en.get() || !_attc->in_auto_mission() || !_v_control_mode->flag_control_position_enabled
	    || !_local_pos->xy_global || !_local_pos->ref_timestamp
	    || !PX4_ISFINITE(_local_pos->ref_lat) || !PX4_ISFINITE(_local_pos->ref_lon)) {
		return;
	}

	const auto &triplet = *_attc->get_pos_sp_triplet();
	const auto &from = triplet.previous;
	const auto &to = triplet.current;

	if (!from.valid || !to.valid || (to.type != position_setpoint_s::SETPOINT_TYPE_POSITION
					 && to.type != position_setpoint_s::SETPOINT_TYPE_LAND)
	    || !PX4_ISFINITE(from.lat) || !PX4_ISFINITE(from.lon) || !PX4_ISFINITE(to.lat) || !PX4_ISFINITE(to.lon)) {
		return;
	}

	const MapProjection projection(_local_pos->ref_lat, _local_pos->ref_lon);
	_leg_start = projection.project(from.lat, from.lon);
	const Vector2f leg = projection.project(to.lat, to.lon) - _leg_start;
	const float length = leg.norm();

	if (PX4_ISFINITE(length) && length >= 1.f) {
		_leg_direction = leg / length;
		_leg_ref_timestamp = _local_pos->ref_timestamp;
		_leg_xy_reset_counter = _local_pos->xy_reset_counter;
		_leg_vxy_reset_counter = _local_pos->vxy_reset_counter;
	}
}

Quatf Tailsitter::backTransitionAttitude()
{
	const Vector2f position(_local_pos->x, _local_pos->y);
	const Vector2f velocity(_local_pos->vx, _local_pos->vy);

	if (!_param_vt_b_path_en.get() || !_attc->in_auto_mission() || !_v_control_mode->flag_control_position_enabled
	    || !_local_pos->xy_valid || !_local_pos->v_xy_valid || !_local_pos->xy_global
	    || hrt_elapsed_time(&_local_pos->timestamp_sample) > 500_ms
	    || _local_pos->ref_timestamp != _leg_ref_timestamp || _local_pos->xy_reset_counter != _leg_xy_reset_counter
	    || _local_pos->vxy_reset_counter != _leg_vxy_reset_counter
	    || !position.isAllFinite() || !velocity.isAllFinite()) {
		_leg_ref_timestamp = 0;
		return _q_trans_sp;
	}

	// Right of the leg is positive in the local north/east frame.
	const Vector2f right(-_leg_direction(1), _leg_direction(0));
	const float offset = right.dot(position - _leg_start);
	const float drift = right.dot(velocity);
	const float position_gain = math::max(_param_vt_b_path_p.get(), 0.f);
	const float velocity_gain = math::max(_param_vt_b_path_d.get(), 0.f);
	const float lateral_accel = -position_gain * offset - velocity_gain * drift;
	const float limit = math::radians(math::constrain(_param_vt_b_path_ang.get(), 0.f, 90.f));
	const float target = math::constrain(atan2f(lateral_accel, CONSTANTS_ONE_G), -limit, limit);
	const float step = math::radians(10.f) * _transition_dt;
	_path_bank = math::constrain(_path_bank + math::constrain(target - _path_bank, -step, step), -limit, limit);

	// Rotate the nominal pitch-up attitude about the horizontal leg in earth axes.
	// Keep _q_trans_sp unmodified so this correction never accumulates in the pitch ramp.
	const Vector3f axis(_leg_direction(0), _leg_direction(1), 0.f);
	return Quatf(AxisAnglef(axis, _path_bank)) * _q_trans_sp;
}

void Tailsitter::waiting_on_tecs()
{
	// copy the last trust value from the front transition
	_v_att_sp->thrust_body[0] = -_last_thr_in_mc;
}

void Tailsitter::update_fw_state()
{
	VtolType::update_fw_state();

}

/**
* Write data to actuator output topic.
*/
void Tailsitter::fill_actuator_outputs()
{
	_torque_setpoint_0->timestamp = hrt_absolute_time();
	_torque_setpoint_0->timestamp_sample = _vehicle_torque_setpoint_virtual_mc->timestamp_sample;
	_torque_setpoint_0->xyz[0] = 0.f;
	_torque_setpoint_0->xyz[1] = 0.f;
	_torque_setpoint_0->xyz[2] = 0.f;

	_torque_setpoint_1->timestamp = hrt_absolute_time();
	_torque_setpoint_1->timestamp_sample = _vehicle_torque_setpoint_virtual_fw->timestamp_sample;
	_torque_setpoint_1->xyz[0] = 0.f;
	_torque_setpoint_1->xyz[1] = 0.f;
	_torque_setpoint_1->xyz[2] = 0.f;

	_thrust_setpoint_0->timestamp = hrt_absolute_time();
	_thrust_setpoint_0->timestamp_sample = _vehicle_thrust_setpoint_virtual_mc->timestamp_sample;
	_thrust_setpoint_0->xyz[0] = 0.f;
	_thrust_setpoint_0->xyz[1] = 0.f;
	_thrust_setpoint_0->xyz[2] = 0.f;

	_thrust_setpoint_1->timestamp = hrt_absolute_time();
	_thrust_setpoint_1->timestamp_sample = _vehicle_thrust_setpoint_virtual_fw->timestamp_sample;
	_thrust_setpoint_1->xyz[0] = 0.f;
	_thrust_setpoint_1->xyz[1] = 0.f;
	_thrust_setpoint_1->xyz[2] = 0.f;

	// Motors
	if (_vtol_mode == vtol_mode::FW_MODE) {

		_thrust_setpoint_0->xyz[2] = -_vehicle_thrust_setpoint_virtual_fw->xyz[0];

		/* allow differential thrust if enabled */
		if (_param_vt_fw_difthr_en.get() & static_cast<int32_t>(VtFwDifthrEnBits::YAW_BIT)) {
			_torque_setpoint_0->xyz[0] = _vehicle_torque_setpoint_virtual_fw->xyz[0] * _param_vt_fw_difthr_s_y.get();
		}

		if (_param_vt_fw_difthr_en.get() & static_cast<int32_t>(VtFwDifthrEnBits::PITCH_BIT)) {
			_torque_setpoint_0->xyz[1] = _vehicle_torque_setpoint_virtual_fw->xyz[1] * _param_vt_fw_difthr_s_p.get();
		}

		if (_param_vt_fw_difthr_en.get() & static_cast<int32_t>(VtFwDifthrEnBits::ROLL_BIT)) {
			_torque_setpoint_0->xyz[2] = _vehicle_torque_setpoint_virtual_fw->xyz[2] * _param_vt_fw_difthr_s_r.get();
		}

		// for the short period after switching to FW where there is no thrust published yet from the FW controller,
		// keep publishing the last MC thrust to keep the motors running
		if (hrt_elapsed_time(&_trans_finished_ts) < 50_ms) {
			_thrust_setpoint_0->xyz[2] = _last_thr_in_mc;
			_torque_setpoint_0->xyz[0] = 0.f;
			_torque_setpoint_0->xyz[1] = 0.f;
			_torque_setpoint_0->xyz[2] = 0.f;
		}

	} else {
		_thrust_setpoint_0->xyz[2] = _vehicle_thrust_setpoint_virtual_mc->xyz[2];

		// for the short period after starting the backtransition where there is no thrust published yet from the MC controller,
		// keep publishing the last FW thrust to keep the motors running
		if (_bridge_fw_thrust && hrt_elapsed_time(&_transition_start_timestamp) < 50_ms) {
			_thrust_setpoint_0->xyz[2] = -_last_thr_in_fw_mode;
		}

		_torque_setpoint_0->xyz[0] = _vehicle_torque_setpoint_virtual_mc->xyz[0];
		_torque_setpoint_0->xyz[1] = _vehicle_torque_setpoint_virtual_mc->xyz[1];
		_torque_setpoint_0->xyz[2] = _vehicle_torque_setpoint_virtual_mc->xyz[2];
	}

	// Control surfaces
	if (!_param_vt_elev_mc_lock.get() || _vtol_mode != vtol_mode::MC_MODE) {
		_torque_setpoint_1->xyz[0] = _vehicle_torque_setpoint_virtual_fw->xyz[0];
		_torque_setpoint_1->xyz[1] = _vehicle_torque_setpoint_virtual_fw->xyz[1];
		_torque_setpoint_1->xyz[2] = _vehicle_torque_setpoint_virtual_fw->xyz[2];
	}
}


bool Tailsitter::isFrontTransitionCompletedBase()
{
	const bool airspeed_triggers_transition = PX4_ISFINITE(_attc->get_calibrated_airspeed());

	bool transition_to_fw = false;
	const float pitch = Eulerf(Quatf(_v_att->q)).theta();

	if (pitch <= PITCH_THRESHOLD_AUTO_TRANSITION_TO_FW) {
		if (airspeed_triggers_transition) {
			transition_to_fw = _attc->get_calibrated_airspeed() >= _param_vt_arsp_trans.get() ;

		} else {
			transition_to_fw = true;
		}
	}

	return transition_to_fw;
}

void Tailsitter::blendThrottleAfterFrontTransition(float scale)
{
	// note: MC throttle is negative (as in negative z), while FW throttle is positive (positive x)
	_v_att_sp->thrust_body[0] = scale * _v_att_sp->thrust_body[0] + (1.f - scale) * (-_last_thr_in_mc);
}

void Tailsitter::blendThrottleBeginningBackTransition(float scale)
{
	_v_att_sp->thrust_body[2] = scale * _v_att_sp->thrust_body[2] + (1.f - scale) * (-_last_thr_in_fw_mode);
}
