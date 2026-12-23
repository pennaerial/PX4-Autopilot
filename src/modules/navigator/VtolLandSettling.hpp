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
	static constexpr float radius_m = 1.f;

	// Option 3 only. Both absolute altitudes use AMSL. Choose a single 3D target
	// at MC entry so a late horizontal arrival cannot keep lowering the target.
	static float diagonalTargetAltitude(uint64_t now, const vehicle_global_position_s &global, float entry_alt,
					    float touchdown_alt, float height, float distance, float radius)
	{
		const float floor_alt = touchdown_alt + height;

		if (!global.lat_lon_valid || !global.alt_valid || !global.timestamp_sample
		    || global.timestamp_sample > now || now - global.timestamp_sample > 250000
		    || !std::isfinite(entry_alt) || !std::isfinite(floor_alt) || height < 1.f
		    || !std::isfinite(distance) || !(distance > radius) || floor_alt >= entry_alt) {
			return entry_alt;
		}

		return floor_alt;
	}

	void reset() { _last_sample = 0; }

	bool update(uint64_t now, const vehicle_global_position_s &global, const vehicle_local_position_s &local,
		    float distance_m, float radius)
	{
		constexpr uint64_t max_gap_us = 250000;
		constexpr uint64_t dwell_us = 500000;
		constexpr float max_speed = 0.5f; // m/s

		const auto fresh = [now](uint64_t t) { return t && t <= now && now - t <= max_gap_us; };

		if (!fresh(global.timestamp_sample) || !fresh(local.timestamp_sample)
		    || !global.lat_lon_valid || !global.alt_valid || !std::isfinite(global.alt)
		    || !local.xy_valid || !local.v_xy_valid
		    || !(distance_m >= 0.f && distance_m <= radius)
		    || !(local.vx * local.vx + local.vy * local.vy <= max_speed * max_speed)) {
			reset();
			return false;
		}

		// Repeated navigator cycles with the same measurements cannot advance the dwell.
		const uint64_t sample = global.timestamp_sample < local.timestamp_sample
					? global.timestamp_sample : local.timestamp_sample;

		if (!_last_sample || sample < _last_sample || sample - _last_sample > max_gap_us
		    || global.lat_lon_reset_counter != _position_reset || local.vxy_reset_counter != _velocity_reset) {
			_since = sample;
			_position_reset = global.lat_lon_reset_counter;
			_velocity_reset = local.vxy_reset_counter;
		}

		_last_sample = sample;
		return sample - _since >= dwell_us;
	}

private:
	uint64_t _last_sample{0};
	uint64_t _since{0};
	uint8_t _position_reset{0};
	uint8_t _velocity_reset{0};
};
