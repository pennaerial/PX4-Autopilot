/****************************************************************************
 *
 *   Copyright (c) 2024 PX4 Development Team. All rights reserved.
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

#pragma once

#include <mathlib/mathlib.h>
#include <matrix/matrix/math.hpp>
#include <cmath>
#include <lib/system_identification/signal_generator.hpp>
#include <lib/system_identification/HoverMultisine.hpp>
#include <uORB/topics/autotune_attitude_control_status.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/vehicle_status.h>

namespace hover_id
{
using Status = autotune_attitude_control_status_s;

// Apply the same validity and override checks at the generator and the adder.
inline bool pilotCentered(const manual_control_setpoint_s &pilot, uint64_t now)
{
	// Physical runs require a radio. Unavailable MAVLink stick channels
	// can be reported as centered. Only the private simulation uses a virtual pilot.
	bool source = pilot.data_source == manual_control_setpoint_s::SOURCE_RC;
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
	source = source || (pilot.data_source >= manual_control_setpoint_s::SOURCE_MAVLINK_0
			    && pilot.data_source <= manual_control_setpoint_s::SOURCE_MAVLINK_5);
#endif
	return source && pilot.valid && pilot.timestamp_sample && now >= pilot.timestamp_sample
	       && now - pilot.timestamp_sample <= 250000
	       && fabsf(pilot.roll) <= .05f && fabsf(pilot.pitch) <= .05f
	       && fabsf(pilot.yaw) <= .05f && fabsf(pilot.throttle) <= .05f;
}

inline bool inHover(const vehicle_status_s &v, uint8_t entry_mode, uint64_t now)
{
	return v.timestamp && now >= v.timestamp && now - v.timestamp <= 1500000
	       && v.arming_state == vehicle_status_s::ARMING_STATE_ARMED && !v.failsafe
	       && v.is_vtol && v.is_vtol_tailsitter && !v.in_transition_mode
	       && v.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING
	       && v.nav_state == entry_mode && (entry_mode == vehicle_status_s::NAVIGATION_STATE_POSCTL
			       || entry_mode == vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER);
}

// Limit only the added sweep. A clipped sample must not change the clock or
// displace the base command. Commit all axes together after validating them.
inline bool addExcitation(const Status &request, const matrix::Vector3f &limits,
			  matrix::Vector3f &rates, matrix::Vector3f &applied, uint8_t &rate_limit_mask)
{
	uint8_t clipped = 0;
	matrix::Vector3f delta(request.rate_sp);
	matrix::Vector3f total = rates + delta;

	if (!total.isAllFinite() || !limits.isAllFinite()) {
		return false;
	}

	for (int i = 0; i < 3; ++i) {
		if (limits(i) <= 0.f || fabsf(rates(i)) > limits(i)) {
			return false;
		}

		if (fabsf(total(i)) > limits(i)) {
			if (request.excitation_mode != 2) {
				return false;
			}

			total(i) = math::constrain(total(i), -limits(i), limits(i));
			delta(i) = total(i) - rates(i);
			clipped |= 1u << i;
		}
	}

	rates = total;
	applied = delta;
	rate_limit_mask = clipped;
	return true;
}

// PX4's shrinking step pattern, with the raw signal minus its 0.2 s lag.
// Calls between 100 ms boundaries hold the value. Only the waveform clock
// runs at 10 Hz. The controller heartbeat and abort checks stay at full rate.
struct StepSequence {
	uint32_t next_tick{};
	uint8_t axis{3};
	uint8_t count{5};
	uint8_t maximum{10};
	bool high{true};
	float lag{};
	float output{};

	float sample(unsigned current_axis, uint64_t elapsed_us, float amplitude)
	{
		const uint32_t tick = static_cast<uint32_t>(elapsed_us / 100000);

		if (axis != current_axis) {
			*this = StepSequence{};
			axis = current_axis;
		}

		while (next_tick <= tick) {
			if (count > maximum) {
				high = !high;
				count = 0;
				maximum = maximum > 1 ? maximum - 1 : 5;
			}

			++count;
			output = (high ? amplitude : 0.f) - lag;
			lag += (.1f / (.1f + .2f)) * output;
			++next_tick;
		}

		return output;
	}
};

struct TimedProfile {
	float amplitude{};
	float f0{};
	float f1{};
	float duration{};
	int32_t axes{};
	uint8_t mode{};
	float peak_override[3]{}; // Zero inherits the common peak on this axis.
	int32_t waveform{}; // Raw MC_AT_SW_TYPE; validate before narrowing for logging.
	StepSequence steps{};

	bool sameSweepSettings(const TimedProfile &other) const
	{
		for (int i = 0; i < 3; ++i) {
			if (fabsf(peak_override[i] - other.peak_override[i]) > 0.f) {
				return false;
			}
		}

		return waveform == other.waveform && fabsf(f0 - other.f0) <= 0.f && fabsf(f1 - other.f1) <= 0.f;
	}

	bool valid() const
	{
		if (!(amplitude > 0.f && std::isfinite(amplitude)
		      && duration >= 4.f && duration <= 87.f && axes >= 1 && axes <= 7)) {
			return false;
		}

		if (mode != 1 && !(mode == 2 && f0 >= .1f && f1 > f0 && f1 <= 25.f)) {
			return false;
		}

		if (waveform < 0 || waveform > 1 || (mode != 2 && waveform != 0)) {
			return false;
		}

		if (mode == 2) {
			// Fixed profile metadata must describe the waveform actually generated.
			if (waveform == 1 && (fabsf(f0 - .3f) > 0.f || fabsf(f1 - 8.f) > 0.f || fabsf(duration - 30.f) > 0.f)) {
				return false;
			}

			for (float peak : peak_override) {
				if (!std::isfinite(peak) || peak < 0.f || peak > amplitude) {
					return false;
				}
			}

			return true;
		}

		return scheduledUs() <= 89000000;
	}

	// One explicit start runs a single pass. Match sample()'s rounding and trailing pause.
	uint64_t scheduledUs() const
	{
		const int count = (axes & 1) + ((axes >> 1) & 1) + ((axes >> 2) & 1);
		return count * (static_cast<uint64_t>(duration * 1e6f) + 2000000);
	}

	uint64_t timeoutUs() const
	{
		// Keep the step watchdog. Allow a final callback after the scheduled sweep end.
		return mode == 2 ? scheduledUs() + 1000000 : 90000000;
	}

	uint32_t maxIntervalUs() const
	{
		const float highest_frequency = waveform == 1 ? 8.f : f1;
		return mode == 1 ? 20000 : static_cast<uint32_t>(math::min(20000.f, 125000.f / highest_frequency));
	}

	// Both profiles have two seconds at zero after each selected axis.
	void sample(uint64_t elapsed_us, Status &out)
	{
		const uint64_t active = static_cast<uint64_t>(duration * 1e6f);
		const uint8_t states[] {Status::STATE_ROLL, Status::STATE_PITCH, Status::STATE_YAW};
		const uint8_t pauses[] {Status::STATE_ROLL_PAUSE, Status::STATE_PITCH_PAUSE, Status::STATE_YAW_PAUSE};
		out.rate_sp[0] = out.rate_sp[1] = out.rate_sp[2] = 0.f;
		out.state = Status::STATE_COMPLETE;

		for (unsigned axis = 0; axis < 3; ++axis) {
			if ((axes & (1 << axis)) == 0) {
				continue;
			}

			if (elapsed_us < active) {
				if (mode == 1) {
					out.state = states[axis];
					out.rate_sp[axis] = steps.sample(axis, elapsed_us, amplitude);
					return;
				}

				const float t = elapsed_us * 1e-6f;
				const float edge = math::min(t, duration - t);
				const float fade = math::min(1.f, duration * .1f);
				const float envelope = edge < fade ? .5f * (1.f - cosf(M_PI_F * edge / fade)) : 1.f;
				out.state = states[axis];
				const float peak = peak_override[axis] > 0.f ? peak_override[axis] : amplitude;
				if (waveform == 1) {
					out.rate_sp[axis] = peak * envelope * multisine::evaluate(t);

				} else {
					out.rate_sp[axis] = peak * envelope * signal_generator::getLogSineSweep(f0, f1, duration, t);
				}
				return;
			}

			if (elapsed_us < active + 2000000) {
				out.state = pauses[axis];
				return;
			}

			elapsed_us -= active + 2000000;
		}
	}
};
} // namespace hover_id
