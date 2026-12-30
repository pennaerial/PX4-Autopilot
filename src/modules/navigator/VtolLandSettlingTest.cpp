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

#include <gtest/gtest.h>
#include "VtolLandSettling.hpp"

class VtolLandSettlingTest : public ::testing::Test
{
protected:
	using Result = VtolLandSettling::Result;

	VtolLandSettling gate;
	vehicle_global_position_s global{};
	vehicle_local_position_s local{};

	void SetUp() override
	{
		global.lat_lon_valid = global.alt_valid = true;
		local.xy_valid = local.v_xy_valid = true;
	}

	bool sample(uint64_t t, float distance = 0.5f)
	{
		global.timestamp_sample = local.timestamp_sample = t;
		return gate.update(t, global, local, distance) == Result::Settled;
	}
};

TEST_F(VtolLandSettlingTest, TurnDefersFallbackOnlyUntilItsFixedDeadline)
{
	gate.start({1.f, 0.5f, 100000, 200000});
	EXPECT_FALSE(sample(1000000));
	ASSERT_TRUE(sample(1100000));
	const uint64_t deadline_us = 2100000;
	local.vx = 0.6f;
	global.timestamp_sample = local.timestamp_sample = 1300000;
	EXPECT_EQ(gate.update(1300000, global, local, 0.5f, deadline_us), Result::Waiting);
	global.timestamp_sample = local.timestamp_sample = deadline_us;
	EXPECT_EQ(gate.update(deadline_us, global, local, 1.2f, deadline_us), Result::LevelApproach);
	EXPECT_TRUE(gate.timedOut());
	EXPECT_EQ(gate.update(deadline_us + 300000, global, local, 0.5f), Result::LevelApproach);
	global.timestamp_sample = local.timestamp_sample = deadline_us + 400000;
	EXPECT_EQ(gate.update(deadline_us + 400000, global, local, 0.5f), Result::PadReachedAfterTimeout);
}

TEST_F(VtolLandSettlingTest, RequiresContinuousPositionAndSpeed)
{
	EXPECT_FALSE(sample(100000, 114.f));
	local.vx = 0.4f;
	local.vy = -0.4f;
	EXPECT_FALSE(sample(200000, 0.f)); // total speed exceeds the limit even over the target
	local.vx = 0.f;
	EXPECT_FALSE(sample(300000));
	EXPECT_FALSE(sample(500000));
	EXPECT_FALSE(sample(700000, 1.01f)); // drifting out restarts the dwell
	EXPECT_FALSE(sample(800000));
	EXPECT_FALSE(sample(1000000));
	EXPECT_FALSE(sample(1200000));
	EXPECT_TRUE(sample(1300000, 1.f));
	gate.resetEvidence();
	EXPECT_FALSE(sample(1400000));
}

TEST_F(VtolLandSettlingTest, RejectsBadOrStaleEstimates)
{
	EXPECT_FALSE(sample(100000));
	EXPECT_FALSE(sample(300000));
	EXPECT_FALSE(sample(500000));
	EXPECT_EQ(gate.update(600000, global, local, 0.f), Result::Waiting); // duplicate sample
	EXPECT_EQ(gate.update(800000, global, local, 0.f), Result::Waiting);
	EXPECT_FALSE(sample(900000));
	global.lat_lon_valid = false;
	EXPECT_FALSE(sample(1000000));
	global.lat_lon_valid = true;
	local.v_xy_valid = false;
	EXPECT_FALSE(sample(1100000));
	local.v_xy_valid = true;
	local.vy = NAN;
	EXPECT_FALSE(sample(1200000));
	local.vy = 0.f;
	EXPECT_FALSE(sample(1300000, NAN));
	EXPECT_FALSE(sample(1400000));
	EXPECT_FALSE(sample(1600000));
	EXPECT_FALSE(sample(1800000));
	++global.lat_lon_reset_counter;
	EXPECT_FALSE(sample(1900000));
	EXPECT_FALSE(sample(2100000));
	EXPECT_FALSE(sample(2300000));
	++local.vxy_reset_counter;
	EXPECT_FALSE(sample(2400000));
	EXPECT_FALSE(sample(3000000)); // missing samples
	EXPECT_FALSE(sample(3200000));
	EXPECT_FALSE(sample(3400000));
	EXPECT_TRUE(sample(3500000));
}

TEST_F(VtolLandSettlingTest, RespectsTighterRadiusAndBothSampleClocks)
{
	gate.start({0.5f, 0.25f, 500000, 30000000});
	EXPECT_FALSE(sample(100000));
	EXPECT_FALSE(sample(300000));
	EXPECT_FALSE(sample(500000));
	EXPECT_FALSE(sample(600000, 0.6f));
	EXPECT_FALSE(sample(700000));
	EXPECT_FALSE(sample(900000));
	EXPECT_FALSE(sample(1100000));
	local.timestamp_sample = 1200000;
	EXPECT_EQ(gate.update(1200000, global, local, 0.f), Result::Waiting);
	global.timestamp_sample = 1200000;
	EXPECT_EQ(gate.update(1200000, global, local, 0.f), Result::Settled);
	global.alt_valid = false;
	EXPECT_FALSE(sample(1300000));
}

TEST_F(VtolLandSettlingTest, LateQualifyingSpeedCannotCreditOlderPosition)
{
	global.timestamp_sample = 800000;
	local.timestamp_sample = 950000;
	local.vx = 0.7f;
	EXPECT_EQ(gate.update(950000, global, local, 0.f), Result::Waiting);
	local.timestamp_sample = 1000000;
	local.vx = 0.5f;
	EXPECT_EQ(gate.update(1000000, global, local, 0.f), Result::Waiting);
	EXPECT_FALSE(sample(1050000));
	EXPECT_FALSE(sample(1250000));
	EXPECT_FALSE(sample(1300000));
	EXPECT_FALSE(sample(1499999));
	EXPECT_TRUE(sample(1500000));
}

TEST_F(VtolLandSettlingTest, LateQualifyingPositionCannotCreditOlderVelocity)
{
	global.timestamp_sample = 950000;
	local.timestamp_sample = 800000;
	EXPECT_EQ(gate.update(950000, global, local, 1.1f), Result::Waiting);
	global.timestamp_sample = 1000000;
	EXPECT_EQ(gate.update(1000000, global, local, 1.f), Result::Waiting);
	EXPECT_FALSE(sample(1050000));
	EXPECT_FALSE(sample(1250000));
	EXPECT_FALSE(sample(1300000));
	EXPECT_FALSE(sample(1499999));
	EXPECT_TRUE(sample(1500000));
}

TEST_F(VtolLandSettlingTest, ReversalOfEitherClockInvalidatesOverlap)
{
	EXPECT_FALSE(sample(100000));
	EXPECT_FALSE(sample(300000));
	global.timestamp_sample = 500000;
	EXPECT_EQ(gate.update(500000, global, local, 0.f), Result::Waiting);
	global.timestamp_sample = 450000; // The older stream's timestamp hasn't moved backward.
	EXPECT_EQ(gate.update(500000, global, local, 0.f), Result::Waiting);
	EXPECT_FALSE(sample(550000));
	EXPECT_FALSE(sample(600000));
	EXPECT_FALSE(sample(800000));
	EXPECT_TRUE(sample(950000));
}

TEST_F(VtolLandSettlingTest, TimeoutContinuesLevelUntilInsideRadius)
{
	gate.start({1.f, 0.5f, 500000, 1000000});
	EXPECT_FALSE(sample(100000, 2.f));
	EXPECT_FALSE(sample(300000, 2.f));
	EXPECT_FALSE(sample(500000, 2.f));
	EXPECT_FALSE(sample(700000, 2.f));
	EXPECT_FALSE(sample(900000, 2.f));
	global.timestamp_sample = local.timestamp_sample = 1100000;
	EXPECT_EQ(gate.update(1100000, global, local, 100.f), Result::LevelApproach);
	EXPECT_TRUE(gate.timedOut());
	global.timestamp_sample = 1400000;
	EXPECT_EQ(gate.update(1400000, global, local, 1.01f), Result::LevelApproach);
	EXPECT_EQ(gate.update(1700000, global, local, 0.5f), Result::LevelApproach);
	global.timestamp_sample = 1700000;
	global.lat_lon_valid = false;
	EXPECT_EQ(gate.update(1700000, global, local, 0.5f), Result::LevelApproach);
	global.lat_lon_valid = true;
	local.v_xy_valid = false;
	local.vx = 2.f;
	EXPECT_EQ(gate.update(1700000, global, local, 1.f), Result::PadReachedAfterTimeout);
}

TEST_F(VtolLandSettlingTest, TimeoutOverPadDoesNotWaitForVelocityOrDwell)
{
	gate.start({1.f, 0.5f, 500000, 1000000});
	local.vx = 0.7f;
	EXPECT_FALSE(sample(2000000, 0.f));
	local.vx = 0.4f;
	EXPECT_FALSE(sample(2200000, 0.f));
	local.vx = 0.7f;
	EXPECT_FALSE(sample(2400000, 0.f));
	local.vx = 0.4f;
	EXPECT_FALSE(sample(2600000, 0.f));
	EXPECT_FALSE(sample(2800000, 0.f));
	local.vx = 0.7f;
	global.timestamp_sample = local.timestamp_sample = 3000000;
	EXPECT_EQ(gate.update(3000000, global, local, 0.f), Result::PadReachedAfterTimeout);
}

TEST_F(VtolLandSettlingTest, LevelApproachCapturesCurrentAltitudeOnce)
{
	gate.start({1.f, 0.5f, 500000, 1000000});
	EXPECT_FALSE(sample(100000, 100.f));
	global.timestamp_sample = local.timestamp_sample = 1100000;
	EXPECT_EQ(gate.update(1100000, global, local, 100.f), Result::LevelApproach);
	global.alt = 35.f;
	local.z_valid = local.z_global = true;
	local.ref_alt = 500.f;
	local.z = -25.f;
	EXPECT_FLOAT_EQ(gate.levelApproachAltitudeAmslM(1100000, global, local), 525.f);
	local.z = -20.f;
	local.timestamp_sample = 1200000;
	EXPECT_FLOAT_EQ(gate.levelApproachAltitudeAmslM(1200000, global, local), 525.f);

	gate.start({1.f, 0.5f, 500000, 1000000});
	EXPECT_FALSE(gate.timedOut());
	EXPECT_TRUE(std::isnan(gate.levelApproachAltitudeAmslM(1200000, global, local)));
	EXPECT_FALSE(sample(1500000, 100.f));
	EXPECT_EQ(gate.update(2500000, global, local, 100.f), Result::LevelApproach);
	EXPECT_TRUE(std::isnan(gate.levelApproachAltitudeAmslM(2500000, global, local)));
	global.timestamp_sample = 2500000;
	global.alt = 521.f;
	EXPECT_FLOAT_EQ(gate.levelApproachAltitudeAmslM(2500000, global, local), 521.f);
}

TEST_F(VtolLandSettlingTest, ResumingRequiresNewEvidenceAndUsesConfiguredLimits)
{
	gate.start({0.15f, 0.25f, 200000, 1000000});
	local.vx = 0.3f;
	EXPECT_FALSE(sample(100000, 0.14f));
	local.vx = 0.24f;
	EXPECT_FALSE(sample(300000, 0.16f));
	EXPECT_FALSE(sample(400000, 0.14f));
	EXPECT_TRUE(sample(600000, 0.14f));

	gate.start({0.15f, 0.25f, 200000, 1000000});
	EXPECT_EQ(gate.update(700000, global, local, 0.14f), Result::Waiting);
	EXPECT_FALSE(sample(800000, 0.14f));
	EXPECT_TRUE(sample(900000, 0.14f));
}

TEST_F(VtolLandSettlingTest, DiagonalApproachUsesTouchdownAltitudeAndNeverCommandsAClimb)
{
	global.timestamp_sample = 1000000;
	const auto target = [&](float entry, float touchdown, float height, float distance) {
		return gate.diagonalTargetAltitude(1000000, global, entry, touchdown, height, distance, 1.f);
	};

	EXPECT_FLOAT_EQ(target(535.f, 490.f, 10.f, 114.f), 500.f);
	EXPECT_FLOAT_EQ(target(535.f, 494.f, 15.f, 12.f), 509.f);
	EXPECT_FLOAT_EQ(target(535.f, 490.f, 10.f, 1.f), 535.f); // already over target
	EXPECT_FLOAT_EQ(target(500.f, 490.f, 10.f, 20.f), 500.f);
	EXPECT_FLOAT_EQ(target(497.f, 490.f, 10.f, 20.f), 497.f); // below the floor
	EXPECT_FLOAT_EQ(target(12.f, -5.f, 8.f, 20.f), 3.f); // below sea level
}

TEST_F(VtolLandSettlingTest, RestartsOnTimeReversalOrSpeedExcursion)
{
	local.vy = -0.5f;
	EXPECT_FALSE(sample(100000));
	EXPECT_FALSE(sample(300000));
	EXPECT_FALSE(sample(500000));
	EXPECT_FALSE(sample(400000));
	EXPECT_FALSE(sample(600000));
	EXPECT_FALSE(sample(800000));
	local.vy = -0.51f;
	EXPECT_FALSE(sample(900000));
	local.vy = -0.5f;
	EXPECT_FALSE(sample(1000000));
	EXPECT_FALSE(sample(1250000));
	EXPECT_TRUE(sample(1500000));
	local.timestamp_sample = 1500001;
	EXPECT_EQ(gate.update(1500000, global, local, 0.f), Result::Waiting);
	EXPECT_FALSE(sample(1600000));
}

TEST_F(VtolLandSettlingTest, InvalidDiagonalApproachFallsBackToLevelCorrection)
{
	global.timestamp_sample = 1000000;
	const auto target = [&](float touchdown, float height, float distance) {
		return gate.diagonalTargetAltitude(1000000, global, 535.f, touchdown, height, distance, 1.f);
	};

	EXPECT_FLOAT_EQ(target(NAN, 10.f, 20.f), 535.f);
	EXPECT_FLOAT_EQ(target(490.f, NAN, 20.f), 535.f);
	EXPECT_FLOAT_EQ(target(490.f, 0.f, 20.f), 535.f);
	EXPECT_FLOAT_EQ(target(490.f, 0.99f, 20.f), 535.f);
	EXPECT_FLOAT_EQ(target(490.f, 1.f, 20.f), 491.f);
	EXPECT_FLOAT_EQ(target(490.f, 10.f, NAN), 535.f);
	EXPECT_FLOAT_EQ(target(490.f, 10.f, INFINITY), 535.f);
	global.alt_valid = false;
	EXPECT_FLOAT_EQ(target(490.f, 10.f, 20.f), 535.f);
	global.alt_valid = true;
	global.lat_lon_valid = false;
	EXPECT_FLOAT_EQ(target(490.f, 10.f, 20.f), 535.f);
	global.lat_lon_valid = true;
	global.timestamp_sample = 600000;
	EXPECT_FLOAT_EQ(target(490.f, 10.f, 20.f), 535.f);
	global.timestamp_sample = 1000001;
	EXPECT_FLOAT_EQ(target(490.f, 10.f, 20.f), 535.f);
}
