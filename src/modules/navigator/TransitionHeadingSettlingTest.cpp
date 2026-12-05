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

#include <gtest/gtest.h>
#include "TransitionHeadingSettling.hpp"

// Radians and microseconds. Inputs stay inside a 0.2 rad heading window unless otherwise specified.
TEST(TransitionHeadingSettling, RejectsCrossingInEitherDirectionAndRequiresContinuousDwell)
{
	TransitionHeadingSettling gate;
	auto sample = [&](uint64_t t, float heading) {
		return gate.update(t, t, 0, heading, 0.f, true, 0.2f, 0.25f, 0.2f);
	};

	EXPECT_FALSE(sample(100000, -0.1f));
	EXPECT_FALSE(sample(200000, 0.1f)); // 2 rad/s across the target
	EXPECT_FALSE(sample(300000, 0.f)); // 1 rad/s crossing back
	EXPECT_FALSE(sample(400000, 0.f));
	EXPECT_TRUE(sample(500000, 0.f));
	EXPECT_FALSE(sample(600000, 0.21f)); // loses alignment
	EXPECT_FALSE(sample(700000, 0.01f));
	EXPECT_FALSE(sample(800000, 0.01f));
	EXPECT_TRUE(sample(900000, 0.01f));
}

TEST(TransitionHeadingSettling, ZeroDwellStillNeedsTwoSamplesAndWrapsAtPi)
{
	TransitionHeadingSettling gate;
	auto sample = [&](uint64_t t, float heading) {
		return gate.update(t, t, 3, heading, 3.14f, true, 0.2f, 0.25f, 0.f);
	};

	EXPECT_FALSE(sample(100000, 3.14f));
	EXPECT_FALSE(sample(100000, 3.14f));
	EXPECT_TRUE(sample(200000, -3.14f));
}

TEST(TransitionHeadingSettling, InvalidStaleResetOrInterruptedDataCannotCompleteDwell)
{
	TransitionHeadingSettling gate;
	auto sample = [&](uint64_t now, uint64_t t, unsigned counter, bool valid) {
		return gate.update(now, t, counter, 0.f, 0.f, valid, 0.2f, 0.25f, 0.1f);
	};

	EXPECT_FALSE(sample(100000, 100000, 1, true));
	EXPECT_FALSE(sample(200000, 100000, 1, true)); // same measurement
	EXPECT_TRUE(sample(200000, 200000, 1, true));
	EXPECT_FALSE(sample(300000, 300000, 2, true)); // estimator reset
	EXPECT_FALSE(sample(400000, 400000, 2, false));
	EXPECT_FALSE(sample(500000, 500000, 2, true));
	EXPECT_FALSE(sample(1200000, 1200000, 2, true)); // measurement gap
	EXPECT_FALSE(sample(1250000, 1300000, 2, true)); // future
	EXPECT_FALSE(sample(1300000, 1300000, 2, true));
	EXPECT_FALSE(sample(1900000, 1300000, 2, true)); // stale
	EXPECT_FALSE(sample(2000000, 2000000, 2, true));
	EXPECT_FALSE(sample(2000000, 1950000, 2, true)); // out of order
	EXPECT_FALSE(gate.update(2100000, 2100000, 2, NAN, 0.f, true, 0.2f, 0.25f, 0.f));
	gate.reset();
	EXPECT_FALSE(sample(2200000, 2200000, 2, true));
}
