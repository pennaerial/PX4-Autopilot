/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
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

#include <cmath>
#include <cstdint>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_local_position.h>

// VTOL Land Vertical requires a continuous dwell, not a single crossing of the waypoint radius.
class VtolLandSettling
{
public:
	struct Limits {
		float radius_m{1.f};
		float speed_m_s{0.5f};
		uint64_t dwell_us{500000};
		uint64_t timeout_us{30000000};
	};

	enum class Result { Waiting, Settled, LevelApproach, PadReachedAfterTimeout };

	// Option 3 only. Both absolute altitudes use AMSL. Choose a single 3D target
	// at MC entry so a late horizontal arrival cannot keep lowering the target.
	static float diagonalTargetAltitude(uint64_t now, const vehicle_global_position_s &global, float entry_alt,
					    float touchdown_alt, float height, float distance, float radius)
	{
		const float floor_alt = touchdown_alt + height;

		if (!global.lat_lon_valid || !global.alt_valid || !freshSample(now, global.timestamp_sample)
		    || !std::isfinite(entry_alt) || !std::isfinite(floor_alt) || height < 1.f
		    || !std::isfinite(distance) || !(distance > radius) || floor_alt >= entry_alt) {
			return entry_alt;
		}

		return floor_alt;
	}

	void start(const Limits &limits)
	{
		_limits = limits;
		_attempt_start = 0;
		_timed_out = false;
		_level_altitude_amsl_m = NAN;
		resetEvidence();
	}

	void resetEvidence()
	{
		_last_position = 0;
		_last_velocity = 0;
	}

	bool timedOut() const { return _timed_out; }

	float levelApproachAltitudeAmslM(uint64_t now, const vehicle_global_position_s &global,
					 const vehicle_local_position_s &local)
	{
		if (!_timed_out) {
			return NAN;
		}

		if (!std::isfinite(_level_altitude_amsl_m)) {
			if (local.z_valid && local.z_global && freshSample(now, local.timestamp_sample)
			    && std::isfinite(local.ref_alt) && std::isfinite(local.z)) {
				_level_altitude_amsl_m = local.ref_alt - local.z;

			} else if (global.alt_valid && freshSample(now, global.timestamp_sample)
				   && std::isfinite(global.alt)) {
				_level_altitude_amsl_m = global.alt;
			}
		}

		return _level_altitude_amsl_m;
	}

	Result update(uint64_t now, const vehicle_global_position_s &global, const vehicle_local_position_s &local,
		      float distance_m, uint64_t turn_deadline_us = 0)
	{
		if (!_timed_out) {
			if (_attempt_start == 0 || now < _attempt_start) {
				_attempt_start = now;
				resetEvidence();
			}

			if (settled(now, global, local, distance_m)) {
				return Result::Settled;
			}

			if (now - _attempt_start < _limits.timeout_us || now < turn_deadline_us) {
				return Result::Waiting;
			}

			_timed_out = true;
		}

		return withinRadius(now, global, local, distance_m)
		       ? Result::PadReachedAfterTimeout : Result::LevelApproach;
	}

private:
	static constexpr uint64_t max_sample_gap_us = 250000;

	static bool freshSample(uint64_t now, uint64_t sample)
	{
		return sample && sample <= now && now - sample <= max_sample_gap_us;
	}

	bool withinRadius(uint64_t now, const vehicle_global_position_s &global, const vehicle_local_position_s &local,
			  float distance_m) const
	{
		return freshSample(now, global.timestamp_sample) && global.lat_lon_valid && local.xy_valid
		       && distance_m >= 0.f && distance_m <= _limits.radius_m;
	}

	bool settled(uint64_t now, const vehicle_global_position_s &global, const vehicle_local_position_s &local,
		     float distance_m)
	{
		const uint64_t position = global.timestamp_sample;
		const uint64_t velocity = local.timestamp_sample;

		if (!withinRadius(now, global, local, distance_m) || !freshSample(now, velocity)
		    || !global.alt_valid || !std::isfinite(global.alt) || !local.v_xy_valid
		    || !(local.vx * local.vx + local.vy * local.vy <= _limits.speed_m_s * _limits.speed_m_s)) {
			resetEvidence();
			return false;
		}

		if (!_last_position || position < _last_position || velocity < _last_velocity
		    || position - _last_position > max_sample_gap_us || velocity - _last_velocity > max_sample_gap_us
		    || global.lat_lon_reset_counter != _position_reset || local.vxy_reset_counter != _velocity_reset) {
			// Both streams must have qualifying evidence before the interval begins.
			_since = position > velocity ? position : velocity;

			if (_since < _attempt_start) {
				_since = _attempt_start;
			}

			_position_reset = global.lat_lon_reset_counter;
			_velocity_reset = local.vxy_reset_counter;
		}

		_last_position = position;
		_last_velocity = velocity;
		// The slower stream limits how far the overlap can extend.
		const uint64_t overlap_end = position < velocity ? position : velocity;
		return overlap_end >= _since && overlap_end - _since >= _limits.dwell_us;
	}

	Limits _limits{};
	uint64_t _attempt_start{0};
	bool _timed_out{false};
	float _level_altitude_amsl_m{NAN};
	uint64_t _last_position{0};
	uint64_t _last_velocity{0};
	uint64_t _since{0};
	uint8_t _position_reset{0};
	uint8_t _velocity_reset{0};
};
