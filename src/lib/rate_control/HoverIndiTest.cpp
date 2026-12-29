#include <gtest/gtest.h>
#include "HoverIndi.hpp"

class HoverIndiTest : public ::testing::Test
{
protected:
	HoverIndi controller;
	HoverIndi::Settings settings{HoverIndi::Active, 10.f, 100.f, 20.f, 5.f};
	HoverIndi::Sample sample{1000000, .1f, 0.f, 0.f, .2f};

	HoverIndi::Result step(bool eligible = true)
	{
		sample.time_us += 5000;
		return controller.update(settings, sample, eligible);
	}
};

TEST_F(HoverIndiTest, DisabledAndIneligiblePassThrough)
{
	settings.mode = HoverIndi::Disabled;

	for (int i = 0; i < 100; ++i) {
		sample.native_command = sinf(static_cast<float>(i));
		EXPECT_FLOAT_EQ(step().command, sample.native_command);
	}

	settings.mode = HoverIndi::Active;
	EXPECT_FALSE(step(false).valid);
	EXPECT_FALSE(step().valid);
	EXPECT_TRUE(step().valid);
	EXPECT_FLOAT_EQ(step(false).command, sample.native_command);
	EXPECT_FALSE(step().valid);
}

TEST_F(HoverIndiTest, ShadowUsesOnlyNativeHistory)
{
	settings.mode = HoverIndi::Shadow;
	step();

	for (int i = 0; i < 100; ++i) {
		const auto result = step();
		EXPECT_TRUE(result.valid);
		EXPECT_FLOAT_EQ(result.command, sample.native_command);
		EXPECT_FLOAT_EQ(result.aligned_command, sample.native_command);
		EXPECT_FLOAT_EQ(result.candidate, .21f);
		EXPECT_FLOAT_EQ(result.blend, 0.f);
	}

	settings.mode = HoverIndi::Active;
	EXPECT_FALSE(step().valid);
	EXPECT_NEAR(step().blend, .02f, 1e-6f);
}

TEST_F(HoverIndiTest, AccelerationErrorDrivesSignedIncrement)
{
	settings.mode = HoverIndi::Shadow;
	step();
	sample.acceleration_rad_s2 = 1.f;
	EXPECT_FLOAT_EQ(step().candidate, sample.native_command);
	sample.acceleration_rad_s2 = 3.f;
	EXPECT_FLOAT_EQ(step().candidate, .18f);
	sample.rate_error_rad_s = -.1f;
	EXPECT_FLOAT_EQ(step().candidate, .16f);
}

TEST_F(HoverIndiTest, BoundedOutputAndSlewAfterBlend)
{
	sample.rate_error_rad_s = 0.f;

	for (int i = 0; i < 60; ++i) {
		step();
	}

	float previous = sample.native_command;

	for (const float direction : {1.f, -1.f}) {
		sample.rate_error_rad_s = 100.f * direction;

		for (int i = 0; i < 70; ++i) {
			const auto result = step();
			EXPECT_FLOAT_EQ(result.blend, 1.f);
			EXPECT_LE(fabsf(result.command), 1.f);
			EXPECT_LE(fabsf(result.command - previous), .060001f);
			previous = result.command;
		}

		EXPECT_NEAR(previous, direction, 1e-6f);
	}
}

TEST_F(HoverIndiTest, AllocationFailureAndInvalidDataReset)
{
	step();
	EXPECT_TRUE(step().valid);

	for (float residual : {.02f, -.02f, NAN}) {
		sample.unallocated = residual;
		EXPECT_FALSE(step().valid);
		sample.unallocated = 0.f;
		EXPECT_FALSE(step().valid);
		EXPECT_TRUE(step().valid);
	}

	sample.acceleration_rad_s2 = NAN;
	EXPECT_FALSE(step().valid);
	sample.acceleration_rad_s2 = 0.f;
	sample.rate_error_rad_s = INFINITY;
	EXPECT_FALSE(step().valid);
	sample.rate_error_rad_s = .1f;
	settings.effectiveness_rad_s2 = 0.f;
	EXPECT_FALSE(step().valid);
	settings.effectiveness_rad_s2 = 100.f;
	settings.lag_ms = NAN;
	EXPECT_FALSE(step().valid);
}

TEST_F(HoverIndiTest, ReversedRepeatedAndStaleSamplesReseed)
{
	step();
	EXPECT_TRUE(step().valid);
	EXPECT_FALSE(controller.update(settings, sample, true).valid);
	sample.time_us -= 10000;
	EXPECT_FALSE(controller.update(settings, sample, true).valid);
	EXPECT_TRUE(step().valid);
	sample.time_us += 30000;
	sample.native_command = -.2f;
	EXPECT_FALSE(step().valid);
	EXPECT_FLOAT_EQ(step().aligned_command, -.2f);
}

TEST_F(HoverIndiTest, DelayedEstimateUsesPreviousOutput)
{
	settings.mode = HoverIndi::Shadow;
	sample.native_command = 0.f;
	step();
	sample.native_command = .5f;
	EXPECT_FLOAT_EQ(step().aligned_command, 0.f);
	EXPECT_NEAR(step().aligned_command, .5f * .5f * .2f * 5.f / 10.3f, 1e-6f);
}
