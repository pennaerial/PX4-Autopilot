/****************************************************************************
 *
 *   Copyright (c) 2014 PX4 Development Team. All rights reserved.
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
#include <matrix/matrix/helper_functions.hpp>

class TransitionHeadingSettling
{
public:
	void reset() { _last_sample = 0; _settled_since = 0; }

	// Angles in radians, rate in rad/s, timestamps in microseconds.
	bool update(uint64_t now, uint64_t sample, uint8_t reset_counter, float heading, float target,
		    bool heading_valid, float tolerance, float max_rate, float dwell_seconds)
	{
		constexpr uint64_t max_sample_gap = 500000;

		if (!heading_valid || !std::isfinite(heading) || !std::isfinite(target)
		    || sample == 0 || sample > now || now - sample > max_sample_gap
		    || !(fabsf(matrix::wrap_pi(target - heading)) < tolerance)) {
			reset();
			return false;
		}

		if (!_last_sample || sample < _last_sample || sample - _last_sample > max_sample_gap
		    || reset_counter != _reset_counter) {
			_last_sample = sample;
			_last_heading = heading;
			_reset_counter = reset_counter;
			_settled_since = 0;
			return false;
		}

		if (sample > _last_sample) {
			const float dt = (sample - _last_sample) * 1e-6f;
			const float angle_change = fabsf(matrix::wrap_pi(heading - _last_heading));

			if (angle_change > max_rate * dt) {
				_settled_since = 0;

			} else if (!_settled_since) {
				_settled_since = _last_sample;
			}

			_last_sample = sample;
			_last_heading = heading;
		}

		return _settled_since && (sample - _settled_since) >= static_cast<uint64_t>(dwell_seconds * 1e6f);
	}

private:
	uint64_t _last_sample{0};
	uint64_t _settled_since{0};
	float _last_heading{0.f};
	uint8_t _reset_counter{0};
};
