#include <gtest/gtest.h>
#include "InwardDockYaw.hpp"

namespace
{
class InwardDockYawTest : public ::testing::Test
{
protected:
	static constexpr float pi_rad = static_cast<float>(M_PI);
	static constexpr float rad_per_deg = pi_rad / 180.f;
	static constexpr float dt_s = 0.02f;
	InwardDockYaw yaw;
	InwardDockYaw::Config config{0.f, 0.f, 0.f, 0.25f, 180, 45.f, 60.f};
	vehicle_attitude_s attitude{};
	vehicle_local_position_s local{};
	uint64_t now_us{1000000};
	float north_m{0.5f};
	float east_m{0.f};
	float height_m{8.f};
	float weather_rate_rad_s{0.f};

	void SetUp() override
	{
		local.xy_valid = local.z_valid = local.v_xy_valid = local.v_z_valid = local.heading_good_for_control = true;
		local.heading = 40.f * rad_per_deg;
		local.vz = 0.7f;
		attitude.q[0] = 1.f;
	}

	float commandRad()
	{
		now_us += 20000;
		local.timestamp_sample = attitude.timestamp_sample = now_us;
		return yaw.update(now_us, dt_s, config, local, attitude, north_m, east_m, height_m, weather_rate_rad_s);
	}

	float sample()
	{
		const float command_rad = commandRad();

		if (!std::isfinite(command_rad)) {
			return 0.f;
		}

		const float rate_rad_s = matrix::wrap_pi(command_rad - local.heading) / dt_s;
		local.heading = command_rad;
		return rate_rad_s;
	}

	float settle()
	{
		for (int i = 0; i < 20; ++i) {
			EXPECT_TRUE(std::isnan(commandRad()));
		}

		return sample();
	}
};

TEST_F(InwardDockYawTest, OnlyArmedMissionTailsitters)
{
	vehicle_status_s status{};
	status.is_vtol_tailsitter = true;
	status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	status.arming_state = vehicle_status_s::ARMING_STATE_ARMED;
	status.nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;
	EXPECT_TRUE(InwardDockYaw::permitted(status));
	status.failsafe = true;
	EXPECT_FALSE(InwardDockYaw::permitted(status));
	status.failsafe = false;
	status.nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_RTL;
	EXPECT_FALSE(InwardDockYaw::permitted(status));
	status.nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;
	status.in_transition_mode = true;
	EXPECT_FALSE(InwardDockYaw::permitted(status));
	status.in_transition_mode = false;
	status.is_vtol_tailsitter = false;
	EXPECT_FALSE(InwardDockYaw::permitted(status));
	status.is_vtol_tailsitter = true;
	status.arming_state = vehicle_status_s::ARMING_STATE_DISARMED;
	EXPECT_FALSE(InwardDockYaw::permitted(status));
}

TEST_F(InwardDockYawTest, WindAlwaysTakesPriorityAndRequiresFreshQuietDwell)
{
	ASSERT_LT(settle(), 0.f);

	for (float wind_rad_s : {0.01f, -0.001f, 0.4f, -0.45f}) {
		weather_rate_rad_s = wind_rad_s;
		EXPECT_TRUE(std::isnan(commandRad()));
	}

	weather_rate_rad_s = 0.f;
	EXPECT_LT(settle(), 0.f);
}

TEST_F(InwardDockYawTest, DriftsOutsideThenBackInsideDuringDescent)
{
	north_m = 0.1f;
	EXPECT_FLOAT_EQ(settle(), 0.f);
	north_m = 0.25f;
	EXPECT_FLOAT_EQ(sample(), 0.f);
	north_m = 0.3f;
	height_m = 6.f;
	EXPECT_LT(settle(), 0.f);
	north_m = 0.24f;
	EXPECT_FLOAT_EQ(sample(), 0.f);
	north_m = 0.4f;
	EXPECT_LT(settle(), 0.f);
}

TEST_F(InwardDockYawTest, LateralDriftChangesDesiredHeading)
{
	local.heading = 0.f;
	east_m = 0.1f;
	EXPECT_GT(settle(), 0.f);

	for (int i = 0; i < 20; ++i) {
		east_m -= 0.01f;
		sample();
	}

	EXPECT_LT(sample(), 0.f);
}

TEST_F(InwardDockYawTest, RadiusUsesSurveyCenterAndHorizontalDistance)
{
	config.center_north_m = 0.4f;
	config.center_east_m = -0.15f;
	config.pad_bearing_deg = 60.f;
	EXPECT_FLOAT_EQ(settle(), 0.f);
	north_m = 0.61f;
	EXPECT_LT(settle(), 0.f);
}

TEST_F(InwardDockYawTest, ExactRadiusAndZero)
{
	for (float radius_m : {0.f, 0.25f, 0.6096f, 1.2192f}) {
		yaw.reset();
		config.radius_m = radius_m;
		north_m = radius_m;
		EXPECT_FLOAT_EQ(settle(), 0.f);

		if (radius_m < 1.f) {
			north_m += 0.001f;
			EXPECT_LT(settle(), 0.f);
		}
	}
}

TEST_F(InwardDockYawTest, NoNewTurnBelowFloorEvenWithAltitudeBounce)
{
	ASSERT_LT(settle(), 0.f);
	height_m = 3.f;
	const float achieved_rad = local.heading;
	EXPECT_FLOAT_EQ(commandRad(), achieved_rad);
	height_m = 5.f;
	local.heading += rad_per_deg;
	EXPECT_FLOAT_EQ(commandRad(), achieved_rad);
	weather_rate_rad_s = 0.3f;
	EXPECT_TRUE(std::isnan(commandRad()));
	weather_rate_rad_s = 0.f;
	EXPECT_FLOAT_EQ(settle(), 0.f);
}

TEST_F(InwardDockYawTest, NoLateCaptureOrLargeCorrectionAtLowAltitude)
{
	height_m = 2.f;
	EXPECT_TRUE(std::isnan(commandRad()));
	height_m = 5.f;
	EXPECT_FLOAT_EQ(settle(), 0.f);
	yaw.reset();
	ASSERT_LT(settle(), 0.f);
	height_m = 2.9f;
	EXPECT_FLOAT_EQ(commandRad(), local.heading);
	local.heading -= 5.f * rad_per_deg;
	EXPECT_TRUE(std::isnan(commandRad()));
	local.heading += 5.f * rad_per_deg;
	EXPECT_TRUE(std::isnan(commandRad()));
}

TEST_F(InwardDockYawTest, VelocityAndTiltDemandFreshDwell)
{
	ASSERT_LT(settle(), 0.f);
	local.vx = 0.26f;
	EXPECT_FLOAT_EQ(sample(), 0.f);
	local.vx = 0.f;
	EXPECT_LT(settle(), 0.f);
	attitude.q[0] = cosf(6.f * rad_per_deg);
	attitude.q[1] = sinf(6.f * rad_per_deg);
	EXPECT_FLOAT_EQ(sample(), 0.f);
	attitude.q[0] = 1.f;
	attitude.q[1] = 0.f;
	EXPECT_LT(settle(), 0.f);
	local.vz = 1.51f;
	EXPECT_FLOAT_EQ(sample(), 0.f);
}

TEST_F(InwardDockYawTest, CannotSpendTurnBudgetTwice)
{
	config.turn_limit_deg = 15;
	float travel_rad = 0.f;
	float previous_rad_s = 0.f;

	for (int i = 0; i < 700; ++i) {
		if (i == 40) {
			north_m = 0.f;

		} else if (i == 60) {
			north_m = 0.5f;
			local.heading *= -1.f;
		}

		const float rate_rad_s = sample();
		EXPECT_LE(fabsf(rate_rad_s), 24.f * rad_per_deg + 1e-5f);
		EXPECT_LE(fabsf(rate_rad_s) - fabsf(previous_rad_s), 60.f * rad_per_deg * dt_s + 2e-5f);
		travel_rad += fabsf(rate_rad_s) * dt_s;
		previous_rad_s = rate_rad_s;
	}

	EXPECT_GT(travel_rad, 11.f * rad_per_deg);
	EXPECT_LE(travel_rad, 15.f * rad_per_deg + 1e-5f);
	EXPECT_FLOAT_EQ(sample(), 0.f);
}

TEST_F(InwardDockYawTest, TrackingErrorReleasesHeading)
{
	ASSERT_LT(settle(), 0.f);
	local.heading += 13.f * rad_per_deg;
	EXPECT_TRUE(std::isnan(commandRad()));
	EXPECT_LT(settle(), 0.f);
}

TEST_F(InwardDockYawTest, BadSettingsCannotCommandYaw)
{
	for (float radius_m : {-0.1f, 1.2193f, INFINITY, NAN}) {
		yaw.reset();
		config.radius_m = radius_m;
		EXPECT_FLOAT_EQ(settle(), 0.f);
	}

	config.radius_m = 0.f;

	for (int limit_deg : {0, -1, 181}) {
		yaw.reset();
		config.turn_limit_deg = limit_deg;
		EXPECT_FLOAT_EQ(settle(), 0.f);
	}
}

TEST_F(InwardDockYawTest, ResetOrStaleEstimateCannotReuseTarget)
{
	ASSERT_LT(settle(), 0.f);

	for (int i = 0; i < 12; ++i) {
		auto control = yaw;
		auto l = local;
		auto a = attitude;

		switch (i) {
		case 0: l.xy_reset_counter++; break;

		case 1: l.heading_reset_counter++; break;

		case 2: l.z_reset_counter++; break;

		case 3: a.quat_reset_counter++; break;

		case 4: l.timestamp_sample -= 250001; break;

		case 5: a.timestamp_sample -= 250001; break;

		case 6: l.xy_valid = false; break;

		case 7: l.heading_good_for_control = false; break;

		case 8: l.vz = NAN; break;

		case 9: l.vxy_reset_counter++; break;

		case 10: l.vz_reset_counter++; break;

		case 11: l.dist_bottom_reset_counter++; break;
		}

		EXPECT_TRUE(std::isnan(control.update(now_us, dt_s, config, l, a, north_m, east_m, height_m, 0.f)));
		EXPECT_TRUE(std::isnan(control.update(now_us, dt_s, config, local, attitude, north_m, east_m, height_m, 0.f)));
	}
}

TEST_F(InwardDockYawTest, ExactInwardHeadingOrCappedCorrection)
{
	const DockClearance pad(0.8f, 0.f, 0.f);
	const float heading_rad = 40.f * rad_per_deg;
	EXPECT_FALSE(pad.fits(heading_rad));
	EXPECT_NEAR(pad.correctionRad(heading_rad, 90), 0.f, 1e-5f);
	EXPECT_NEAR(pad.correctionRad(-heading_rad, 90), 0.f, 1e-5f);
	EXPECT_TRUE(std::isnan(pad.correctionRad(heading_rad, 10)));
	EXPECT_NEAR(pad.correctionRad(heading_rad, 13), 27.f * rad_per_deg, 1e-5f);
	const DockClearance clear_pad(0.4f, 0.f, 0.f);
	EXPECT_NEAR(clear_pad.correctionRad(-heading_rad, 13), -27.f * rad_per_deg, 1e-5f);
	EXPECT_TRUE(std::isnan(DockClearance(0.f, 0.f, 0.f).correctionRad(heading_rad, 180)));
}

TEST_F(InwardDockYawTest, HalfTurnRequiresPermissionAndSpace)
{
	const DockClearance pad(0.96f, 0.f, 0.f);

	for (int cap : {-1, 0, 90, 179, 181}) {
		EXPECT_TRUE(std::isnan(pad.correctionRad(pi_rad, cap)));
	}

	EXPECT_NEAR(pad.correctionRad(pi_rad, 180), 0.f, 1e-5f);
	EXPECT_TRUE(std::isnan(DockClearance(1.22f, 0.f, 0.f).correctionRad(pi_rad, 180)));
}

TEST_F(InwardDockYawTest, SurveyRotationAndWrappedBearings)
{
	const float diagonal_m = 0.8f * sqrtf(0.5f);
	const DockClearance rotated(diagonal_m, diagonal_m, 45.f * rad_per_deg);
	EXPECT_NEAR(rotated.correctionRad(85.f * rad_per_deg, 90), 45.f * rad_per_deg, 1e-5f);
	const DockClearance south(-0.8f, 0.f, 0.f);
	EXPECT_NEAR(fabsf(south.correctionRad(-140.f * rad_per_deg, 90)), pi_rad, 1e-5f);
}

TEST_F(InwardDockYawTest, SelectedHeadingsFitAcrossToleranceAndRespectTheLimit)
{
	int selected = 0;

	for (int bearing_deg = 0; bearing_deg < 360; bearing_deg += 15) {
		const float bearing_rad = bearing_deg * rad_per_deg;

		for (float radius_m : {0.5f, 0.8f, 0.9f, 0.96f, 1.f, 1.15f}) {
			const DockClearance pad(radius_m * cosf(bearing_rad), radius_m * sinf(bearing_rad), 0.f);

			for (int heading_deg = -180; heading_deg < 180; heading_deg += 10) {
				const float heading_rad = heading_deg * rad_per_deg;

				for (int cap_deg : {30, 67, 90, 180}) {
					const float target_rad = pad.correctionRad(heading_rad, cap_deg);

					if (!std::isfinite(target_rad)) {
						continue;
					}

					++selected;
					ASSERT_LE(fabsf(matrix::wrap_pi(target_rad - heading_rad)), cap_deg * rad_per_deg + 1e-5f);
					ASSERT_GT(cosf(target_rad - bearing_rad), cosf(heading_rad - bearing_rad) - 1e-5f);

					for (int error_deg = -10; error_deg <= 10; ++error_deg) {
						ASSERT_TRUE(pad.fits(target_rad + error_deg * rad_per_deg));
					}
				}
			}
		}
	}

	EXPECT_GT(selected, 0);
}
}
