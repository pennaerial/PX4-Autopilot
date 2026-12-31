#include <gtest/gtest.h>
#include "InwardDockYaw.hpp"

namespace
{
class InwardDockYawTest : public ::testing::Test
{
protected:
	static constexpr float pi_rad = static_cast<float>(M_PI);
	static constexpr float rad_per_deg = pi_rad / 180.f;
	InwardDockYaw yaw;
	vehicle_attitude_s attitude{};
	vehicle_global_position_s global{};
	vehicle_local_position_s local{};
	uint64_t now_us{1000000};

	void SetUp() override
	{
		global.lat_lon_valid = global.alt_valid = true;
		global.alt = 508.f;
		local.xy_valid = local.v_xy_valid = local.heading_good_for_control = true;
		local.v_z_valid = true;
		local.heading = 40.f * rad_per_deg;
		attitude.q[0] = 1.f;
		yaw.start(100, 2, 0.f, 0.f, 500.f, 0.f, 90, 0.25f);
	}

	void sample(uint64_t elapsed_us = 0, bool settled = true, float north_m = 0.8f, float east_m = 0.f)
	{
		now_us += elapsed_us;
		global.timestamp_sample = local.timestamp_sample = attitude.timestamp_sample = now_us;
		yaw.update(now_us, global, local, attitude, north_m, east_m, settled);
	}

	void tilt(float degrees)
	{
		attitude.q[0] = cosf(degrees * rad_per_deg / 2.f);
		attitude.q[1] = sinf(degrees * rad_per_deg / 2.f);
	}

	void beginTurn()
	{
		sample();
		sample(250000);
		sample(250000);
		ASSERT_TRUE(std::isfinite(yaw.targetRad()));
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

TEST_F(InwardDockYawTest, RadiusCanTriggerWithBothFootprintsClear)
{
	local.heading = 90.f * rad_per_deg;

	for (float radius_m : {0.f, 0.25f, 0.6096f}) {
		for (float north_m : {0.f, 0.001f, 0.25f, 0.251f, 0.6096f, 0.6106f}) {
			ASSERT_TRUE(DockClearance(north_m, 0.f, 0.f).fits(local.heading));
			yaw.start(100, 2, 0.f, 0.f, 500.f, 0.f, 90, radius_m);
			sample(0, true, north_m);
			sample(250000, true, north_m);
			sample(250000, true, north_m);

			if (north_m > radius_m) {
				EXPECT_NEAR(yaw.targetRad(), 0.f, 1e-5f);

			} else {
				EXPECT_FALSE(yaw.active());
				EXPECT_TRUE(std::isnan(yaw.targetRad()));
			}
		}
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

	yaw.start(100, 2, 0.f, -0.8f, 500.f, 0.f, 90, 0.f);
	local.heading = 130.f * rad_per_deg;
	sample(0, true, 0.f);
	sample(250000, true, 0.f);
	sample(250000, true, 0.f);
	EXPECT_NEAR(yaw.targetRad(), 90.f * rad_per_deg, 1e-5f);
}

TEST_F(InwardDockYawTest, ReturnedPositionAndNaturalHeadingNeedNoCommand)
{
	local.vx = 0.4f;
	sample();
	EXPECT_TRUE(yaw.active());
	local.vx = 0.1f;
	sample(200000, true, 0.2f);
	EXPECT_FALSE(yaw.active());

	yaw.start(100, 2, 0.f, 0.f, 500.f, 0.f, 90, 0.f);
	sample();
	local.heading = 0.f;
	sample(100000);
	sample(250000);
	sample(250000);
	sample(250000);
	EXPECT_FALSE(yaw.active());
	EXPECT_TRUE(std::isnan(yaw.targetRad()));
}

TEST_F(InwardDockYawTest, RadiusSkipsBlockedPosesUpToAndIncludingBoundary)
{
	for (float radius_m : {0.8f, 0.81f, 1.2192f}) {
		yaw.start(100, 2, 0.f, 0.f, 500.f, 0.f, 90, radius_m);
		ASSERT_TRUE(yaw.active());
		sample();
		EXPECT_FALSE(yaw.active());
		EXPECT_TRUE(std::isnan(yaw.targetRad()));
	}

	yaw.start(100, 2, 0.f, 0.f, 500.f, 0.f, 90, 0.799f);
	beginTurn();
}

TEST_F(InwardDockYawTest, RadiusUsesSurveyCenterAndHorizontalDistance)
{
	const float diagonal_m = 0.8f * sqrtf(0.5f);
	local.heading = 85.f * rad_per_deg;

	for (float radius_m : {0.79f, 0.81f}) {
		yaw.start(100, 2, -diagonal_m, -diagonal_m, 500.f, 45.f, 90, radius_m);
		sample(0, true, 0.f);
		sample(250000, true, 0.f);
		sample(250000, true, 0.f);
		EXPECT_EQ(std::isfinite(yaw.targetRad()), radius_m < 0.8f);
	}
}

TEST_F(InwardDockYawTest, RadiusGatesSelectionOnly)
{
	yaw.start(100, 2, 0.f, 0.f, 500.f, 0.f, 90, 0.799f);
	sample();
	sample(250000);
	sample(250000, true, 0.799f);
	EXPECT_FALSE(yaw.active());
	EXPECT_TRUE(std::isnan(yaw.targetRad()));

	yaw.start(100, 2, 0.f, 0.f, 500.f, 0.f, 90, 0.799f);
	beginTurn();
	const float target_rad = yaw.targetRad();
	sample(100000, true, 0.799f);
	EXPECT_FLOAT_EQ(target_rad, yaw.targetRad());
}

TEST_F(InwardDockYawTest, InvalidRadiusSkipsCorrection)
{
	for (float radius_m : {-0.001f, 1.2193f, NAN, INFINITY}) {
		yaw.start(100, 2, 0.f, 0.f, 500.f, 0.f, 90, radius_m);
		EXPECT_FALSE(yaw.active());
	}
}

TEST_F(InwardDockYawTest, WaitForGustToEaseBeforeHalfTurn)
{
	yaw.start(100, 2, 0.f, 0.f, 500.f, 0.f, 180, 0.f);
	local.heading = pi_rad;
	tilt(16.f);
	sample(0, true, 0.96f);
	sample(250000, true, 0.96f);
	sample(250000, true, 0.96f);
	EXPECT_TRUE(std::isnan(yaw.targetRad()));
	tilt(4.f);
	sample(200000, true, 0.96f);
	sample(250000, true, 0.96f);
	EXPECT_TRUE(std::isnan(yaw.targetRad()));
	sample(250000, true, 0.96f);
	EXPECT_NEAR(yaw.targetRad(), 0.f, 1e-5f);
}

TEST_F(InwardDockYawTest, OneHeadingAndFreshDwellBeforeLanding)
{
	sample(0, false);
	EXPECT_FALSE(yaw.started());
	beginTurn();
	const auto deadline_us = yaw.turnDeadlineUs();
	local.heading = yaw.targetRad();
	sample(100000);
	sample(250000);
	sample(249999);
	EXPECT_TRUE(std::isnan(yaw.landingHeadingRad()));
	sample(1);
	EXPECT_NEAR(yaw.landingHeadingRad(), 0.f, 1e-5f);
	EXPECT_EQ(deadline_us, yaw.turnDeadlineUs());
}

TEST_F(InwardDockYawTest, ActiveTurnAbortsWithoutRetry)
{
	beginTurn();
	auto started = yaw;

	for (int fault = 0; fault < 6; ++fault) {
		yaw = started;
		tilt(fault == 0 ? 16.f : 0.f);
		local.vx = fault == 1 ? 0.51f : 0.f;
		local.vz = fault == 2 ? -0.51f : 0.f;
		sample(100000, fault != 3, fault == 4 ? 1.1f : 0.8f, fault == 5 ? 1.2f : 0.f);
		EXPECT_FALSE(yaw.active()) << fault;
		sample(200000);
		EXPECT_TRUE(std::isnan(yaw.targetRad()));
		EXPECT_TRUE(std::isnan(yaw.landingHeadingRad()));
	}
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

TEST_F(InwardDockYawTest, InvalidSettingsDisableTheRequest)
{
	yaw.start(100, 2, 0.f, 0.f, 500.f, 0.f, 0, 0.f);
	EXPECT_FALSE(yaw.active());
	yaw.start(100, 2, 0.f, 0.f, 500.f, 0.f, 181, 0.f);
	EXPECT_FALSE(yaw.active());
	yaw.start(100, 2, 0.f, 0.f, 500.f, NAN, 180, 0.f);
	EXPECT_FALSE(yaw.active());
	yaw.start(100, 2, 1.23f, 0.f, 500.f, 0.f, 180, 0.f);
	EXPECT_FALSE(yaw.active());
}

TEST_F(InwardDockYawTest, BreachesResetPreTurnDwell)
{
	sample();
	sample(250000);
	local.vz = 0.25f;
	sample(250000);
	local.vz = 0.f;
	sample(250000);
	local.heading += 5.f * rad_per_deg;
	sample(250000);
	sample(250000);
	EXPECT_TRUE(std::isnan(yaw.targetRad()));
	sample(250000);
	EXPECT_TRUE(std::isfinite(yaw.targetRad()));
}

TEST_F(InwardDockYawTest, NoNewMissionOrResumeInheritsHeading)
{
	sample();
	EXPECT_TRUE(yaw.matches(100, 2));
	EXPECT_FALSE(yaw.matches(101, 2));
	EXPECT_FALSE(yaw.matches(100, 3));
	yaw.cancel();
	EXPECT_FALSE(yaw.matches(100, 2));
	yaw.start(101, 3, 0.f, 0.f, 500.f, 0.f, 90, 0.f);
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
	beginTurn();
	const uint64_t end_us = yaw.turnDeadlineUs();

	while (now_us + 250000 < end_us) {
		sample(250000);
	}

	sample(end_us - now_us - 1);
	EXPECT_TRUE(yaw.active());
	sample(1);
	EXPECT_FALSE(yaw.active());
	EXPECT_TRUE(std::isnan(yaw.targetRad()));
	EXPECT_TRUE(std::isnan(yaw.landingHeadingRad()));
}

TEST_F(InwardDockYawTest, InvalidOrResetEstimatesCancelInsteadOfStartingANewTurn)
{
	beginTurn();

	for (int condition = 0; condition < 19; ++condition) {
		auto a = attitude;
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

		case 13: a.timestamp_sample = now_us - 250001; break;

		case 14: a.quat_reset_counter++; break;

		case 15: a.q[1] = NAN; break;

		case 16: a.q[0] = 0; break;

		case 17: l.vz_reset_counter++; break;

		case 18: l.v_z_valid = false; break;
		}

		turn.update(now_us, g, l, a, 0.8f, 0.f, true);
		EXPECT_FALSE(turn.active()) << condition;
		EXPECT_TRUE(std::isnan(turn.targetRad()));
	}
}
}
