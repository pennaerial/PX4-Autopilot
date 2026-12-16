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

#include <lib/rate_control/HoverIntegral.hpp>
#include <matrix/matrix/math.hpp>

// Control and error are in airplane axes. Allocator instance 1 reports
// residuals in hover axes. FW roll is negative hover yaw in both directions.
struct HoverSurfaceIntegral {
	HoverIntegral pitch{};
	HoverIntegral roll{};

	void reset()
	{
		pitch.reset();
		roll.reset();
	}

	void apply(matrix::Vector3f &control, const matrix::Vector3f &trim, const matrix::Vector3f &error,
		   float dt, float scaling, float pitch_i, float yaw_i, float pitch_max, float yaw_max,
		   float pitch_unallocated, float yaw_unallocated)
	{
		const float scale_squared = scaling * scaling;
		control(1) += pitch.update(pitch_i * scale_squared, error(1), dt, control(1) + trim(1), 1.f,
					   pitch_max, pitch_unallocated);
		control(0) += roll.update(yaw_i * scale_squared, error(0), dt, control(0) + trim(0), 1.f,
					  yaw_max, -yaw_unallocated);
	}
};
