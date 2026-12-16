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
#include <float.h>
#include <mathlib/math/Functions.hpp>

// Isolated state for one optional tailsitter hover axis. Store the contribution
// in output units. Stop accumulating into a limit, but always allow unwinding.
class HoverIntegral
{
public:
	void reset() { _output = 0.f; }
	float output() const { return _output; }

	float update(float gain, float error, float dt, float base, float output_limit, float integral_limit,
		     float unallocated = 0.f)
	{
		const float step = gain * error * dt;

		if (!(gain > 0.f && dt > 0.f && output_limit > 0.f && integral_limit > 0.f)
		    || !std::isfinite(step) || !std::isfinite(base) || !std::isfinite(unallocated)
		    || !std::isfinite(output_limit) || !std::isfinite(integral_limit)) {
			reset();
			return 0.f;
		}

		const float limit = math::min(output_limit, integral_limit);
		_output = math::constrain(_output, -limit, limit);
		const float command = base + _output;
		const float lower = unallocated < -FLT_EPSILON ? 0.f : math::min(0.f, -output_limit - command);
		const float upper = unallocated > FLT_EPSILON ? 0.f : math::max(0.f, output_limit - command);
		_output = math::constrain(_output + math::constrain(step, lower, upper), -limit, limit);
		return _output;
	}

private:
	float _output{0.f};
};
