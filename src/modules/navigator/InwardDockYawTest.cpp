#include <gtest/gtest.h>
#include "InwardDockYaw.hpp"

namespace
{
class InwardDockYawTest : public ::testing::Test
{
protected:
	InwardDockYaw yaw;
	vehicle_global_position_s global{};
	vehicle_local_position_s local{};
	uint64_t now_us{1000000};

	void SetUp() override
	{
		global.lat_lon_valid = global.alt_valid = true;
		global.alt = 508.f;
		local.xy_valid = local.v_xy_valid = local.heading_good_for_control = true;
		yaw.start(100, 2, 0.f, 0.f, 500.f);
	}

	void sample(uint64_t elapsed_us = 0, bool settled = true, float north_m = 0.5f, float east_m = 0.f)
	{
		now_us += elapsed_us;
		global.timestamp_sample = local.timestamp_sample = now_us;
		yaw.update(now_us, global, local, north_m, east_m, settled);
	}
};

TEST_F(InwardDockYawTest, OnlyArmedMissionTailsittersWithoutOverrides)
{
	vehicle_status_s status{};
	status.is_vtol_tailsitter = true;
	status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	status.arming_state = vehicle_status_s::ARMING_STATE_ARMED;
	status.nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;
	EXPECT_TRUE(InwardDockYaw::permitted(1, status, false, false));

	for (int mode : {-1, 0, 2, 3}) {
		EXPECT_FALSE(InwardDockYaw::permitted(mode, status, false, false));
	}

	EXPECT_FALSE(InwardDockYaw::permitted(1, status, true, false));
	EXPECT_FALSE(InwardDockYaw::permitted(1, status, false, true));
	status.failsafe = true;
	EXPECT_FALSE(InwardDockYaw::permitted(1, status, false, false));
	status.failsafe = false;
	status.nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_RTL;
	EXPECT_FALSE(InwardDockYaw::permitted(1, status, false, false));
	status.nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;
	status.in_transition_mode = true;
	EXPECT_FALSE(InwardDockYaw::permitted(1, status, false, false));
	status.in_transition_mode = false;
	status.is_vtol_tailsitter = false;
	EXPECT_FALSE(InwardDockYaw::permitted(1, status, false, false));
	status.is_vtol_tailsitter = true;
	status.arming_state = vehicle_status_s::ARMING_STATE_DISARMED;
	EXPECT_FALSE(InwardDockYaw::permitted(1, status, false, false));
}

TEST_F(InwardDockYawTest, UprightHeadingPointsAwayFromSurveyedCenter)
{
	EXPECT_FLOAT_EQ(InwardDockYaw::targetRad(1, 0, 0, 0), 0.f);
	EXPECT_NEAR(InwardDockYaw::targetRad(0, 1, 0, 0), M_PI_2, 1e-6);
	EXPECT_NEAR(InwardDockYaw::targetRad(-1, 0, 0, 0), M_PI, 1e-6);
	EXPECT_NEAR(InwardDockYaw::targetRad(0, -1, 0, 0), -M_PI_2, 1e-6);
	EXPECT_NEAR(InwardDockYaw::targetRad(0, 0, 0.33528f, -0.89916f), atan2f(2.95f, -1.1f), 1e-6);
	EXPECT_TRUE(std::isnan(InwardDockYaw::targetRad(0, 0, 1.23f, 0)));
	EXPECT_TRUE(std::isfinite(InwardDockYaw::targetRad(0, 0.25f, 0, 0)));
}

TEST_F(InwardDockYawTest, SlowDownThenSkipNearCenter)
{
	local.vx = 0.4f;
	sample();
	EXPECT_TRUE(yaw.active());
	EXPECT_TRUE(std::isnan(yaw.targetRad()));
	local.vx = 0.14f;
	sample(1500000, true, 0.24f);
	EXPECT_FALSE(yaw.active());
	EXPECT_TRUE(std::isnan(yaw.targetRad()));
	sample();
	EXPECT_FALSE(yaw.active());
}

TEST_F(InwardDockYawTest, OneHeadingAndFreshDwellAfterDrift)
{
	sample(0, false);
	EXPECT_TRUE(std::isnan(yaw.targetRad()));
	sample(200000);
	const auto deadline_us = yaw.turnDeadlineUs();
	EXPECT_FLOAT_EQ(yaw.targetRad(), 0.f);
	sample(200000);
	sample(200000, false, 0.1f, 0.7f);
	sample(200000);
	sample(200000);
	EXPECT_TRUE(std::isnan(yaw.landingHeadingRad()));
	sample(200000);
	EXPECT_FLOAT_EQ(yaw.landingHeadingRad(), 0.f);
	EXPECT_EQ(deadline_us, yaw.turnDeadlineUs());
}

TEST_F(InwardDockYawTest, NoNewMissionOrResumeInheritsHeading)
{
	sample();
	EXPECT_TRUE(yaw.matches(100, 2));
	EXPECT_FALSE(yaw.matches(101, 2));
	EXPECT_FALSE(yaw.matches(100, 3));
	yaw.cancel();
	EXPECT_FALSE(yaw.matches(100, 2));
	yaw.start(101, 3, 0.f, 0.f, 500.f);
	EXPECT_TRUE(std::isnan(yaw.landingHeadingRad()));
	EXPECT_TRUE(std::isnan(yaw.targetRad()));
	EXPECT_EQ(yaw.turnDeadlineUs(), 0u);
}

TEST_F(InwardDockYawTest, WaitForSpeedExpiresEvenWhenDwellIsLost)
{
	local.vx = 0.3f;
	sample();
	sample(InwardDockYaw::position_wait_us, false);
	EXPECT_FALSE(yaw.active());
	EXPECT_TRUE(std::isnan(yaw.targetRad()));
}

TEST_F(InwardDockYawTest, StalledTurnExpiresWithoutResettingTimer)
{
	local.vx = 0.3f;
	sample();
	local.vx = 0.f;
	local.heading = 1.f;
	sample(InwardDockYaw::position_wait_us - 1);
	EXPECT_TRUE(std::isfinite(yaw.targetRad()));
	sample(InwardDockYaw::heading_wait_us - 1, false);
	EXPECT_TRUE(yaw.active());
	sample(1);
	EXPECT_FALSE(yaw.active());
	EXPECT_TRUE(std::isnan(yaw.targetRad()));
	EXPECT_TRUE(std::isnan(yaw.landingHeadingRad()));
}

TEST_F(InwardDockYawTest, InvalidOrResetEstimatesCancelInsteadOfStartingANewTurn)
{
	sample();

	for (int condition = 0; condition < 13; ++condition) {
		auto g = global;
		auto l = local;
		auto turn = yaw;

		switch (condition) {
		case 0: l.heading_reset_counter++; break;

		case 1: g.lat_lon_reset_counter++; break;

		case 2: g.alt_reset_counter++; break;

		case 3: l.xy_reset_counter++; break;

		case 4: l.vxy_reset_counter++; break;

		case 5: l.heading_good_for_control = false; break;

		case 6: g.alt = 503.f; break;

		case 7: l.heading = NAN; break;

		case 8: l.vx = NAN; break;

		case 9: g.timestamp_sample = now_us - 250001; break;

		case 10: l.timestamp_sample = now_us + 1; break;

		case 11: g.alt_valid = false; break;

		case 12: l.xy_valid = false; break;
		}

		turn.update(now_us, g, l, 0.5f, 0.f, false);
		EXPECT_FALSE(turn.active()) << condition;
		EXPECT_TRUE(std::isnan(turn.targetRad()));
	}
}
}
