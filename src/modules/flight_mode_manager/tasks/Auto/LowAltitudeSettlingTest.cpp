#include <gtest/gtest.h>
#include "LowAltitudeSettling.hpp"

namespace
{
class LowAltitudeSettlingTest : public ::testing::Test
{
protected:
	LowAltitudeSettling settle;
	LowAltitudeSettling::Config config{1.17f, 0.25f, 0.12f, 25.f, 0.7f, 6.f};
	vehicle_attitude_s attitude{};
	vehicle_local_position_s local{};
	sensor_gps_s gps{};
	estimator_status_flags_s flags{};
	estimator_aid_source2d_s gnss_pos{};
	uint64_t now_us{3000000};
	float error_m{0.5f};
	float height_m{1.f};

	void SetUp() override
	{
		local.xy_valid = local.z_valid = local.v_xy_valid = local.v_z_valid = true;
		local.xy_global = local.z_global = true;
		attitude.q[0] = 1.f;
		gps.device_id = 123;
		gps.fix_type = sensor_gps_s::FIX_TYPE_RTK_FIXED;
		gps.vel_ned_valid = true;
		flags.cs_gnss_pos = true;
		gnss_pos.fused = true;
		approach();
	}

	void approach()
	{
		settle.reset();
		height_m = 6.f;
		EXPECT_FALSE(step());
		height_m = 1.f;
	}

	bool step(uint64_t elapsed_us = 20000)
	{
		now_us += elapsed_us;
		local.timestamp_sample = attitude.timestamp_sample = gps.timestamp = flags.timestamp = now_us;
		gnss_pos.timestamp = gnss_pos.timestamp_sample = now_us;

		if (gnss_pos.fused) {
			gnss_pos.time_last_fuse = now_us;
		}

		return update();
	}

	bool fixedRtk() const
	{
		return LowAltitudeSettling::fixedRtk(now_us, gps, flags, gnss_pos, 0);
	}

	bool update()
	{
		return settle.shouldPause(now_us, config, local, attitude, error_m, height_m,
					  fixedRtk());
	}

	void tilt(float angle_deg)
	{
		const float half_angle_rad = angle_deg * static_cast<float>(M_PI) / 360.f;
		attitude.q[0] = cosf(half_angle_rad);
		attitude.q[1] = sinf(half_angle_rad);
	}
};

TEST_F(LowAltitudeSettlingTest, OnlyArmedAutomaticTailsitterLandings)
{
	vehicle_status_s status{};
	status.nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;
	status.arming_state = vehicle_status_s::ARMING_STATE_ARMED;
	status.is_vtol_tailsitter = true;
	status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	EXPECT_TRUE(settle.permitted(status));
	status.failsafe = true;
	EXPECT_FALSE(settle.permitted(status));
	status.failsafe = false;
	status.in_transition_mode = true;
	EXPECT_FALSE(settle.permitted(status));
	status.in_transition_mode = false;
	status.nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_RTL;
	EXPECT_FALSE(settle.permitted(status));
	status.nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;
	status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
	EXPECT_FALSE(settle.permitted(status));
	status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	status.arming_state = vehicle_status_s::ARMING_STATE_DISARMED;
	EXPECT_FALSE(settle.permitted(status));
}

TEST_F(LowAltitudeSettlingTest, OnlyFixedSolutionCanPause)
{
	for (uint8_t fix = 0; fix <= 9; ++fix) {
		gps.fix_type = fix;
		approach();
		EXPECT_EQ(step(), fix == sensor_gps_s::FIX_TYPE_RTK_FIXED);
	}
}

TEST_F(LowAltitudeSettlingTest, MissingUnidentifiedOrFaultedReceiver)
{
	EXPECT_TRUE(fixedRtk());
	EXPECT_FALSE(settle.fixedRtk(now_us, {}, flags, gnss_pos, 0));
	gps.device_id = 0;
	EXPECT_FALSE(fixedRtk());
	gps.device_id = 123;
	gps.vel_ned_valid = false;
	EXPECT_FALSE(fixedRtk());
	gps.vel_ned_valid = true;
	gps.system_error = sensor_gps_s::SYSTEM_ERROR_INCOMING_CORRECTIONS;
	EXPECT_FALSE(fixedRtk());
	gps.system_error = 0;
	gps.jamming_state = sensor_gps_s::JAMMING_STATE_DETECTED;
	EXPECT_FALSE(fixedRtk());
	gps.jamming_state = sensor_gps_s::JAMMING_STATE_OK;
	gps.spoofing_state = sensor_gps_s::SPOOFING_STATE_DETECTED;
	EXPECT_FALSE(fixedRtk());
}

TEST_F(LowAltitudeSettlingTest, RequiresFreshFixAndPositionAiding)
{
	const auto fresh_gps = gps;
	gps.timestamp = now_us - 500001;
	EXPECT_FALSE(fixedRtk());
	gps.timestamp = now_us + 1;
	EXPECT_FALSE(fixedRtk());
	gps.timestamp = now_us;
	gps.timestamp_sample = now_us - 500001;
	EXPECT_FALSE(fixedRtk());
	gps = fresh_gps;
	flags.timestamp = now_us - 2000001;
	EXPECT_FALSE(fixedRtk());
	flags.timestamp = now_us;
	flags.cs_gnss_pos = false;
	EXPECT_FALSE(fixedRtk());
	flags.cs_gnss_pos = true;
	flags.cs_gnss_fault = true;
	EXPECT_FALSE(fixedRtk());
	flags.cs_gnss_fault = false;
	flags.cs_inertial_dead_reckoning = true;
	EXPECT_FALSE(fixedRtk());
}

TEST_F(LowAltitudeSettlingTest, IsolatedGnssRejectionDoesNotInterruptSettling)
{
	ASSERT_TRUE(step());
	gnss_pos.fused = false;
	gnss_pos.innovation_rejected = true;
	flags.reject_hor_pos = true;
	ASSERT_TRUE(step(200000));
	flags.reject_hor_pos = false;
	gnss_pos.innovation_rejected = false;
	gnss_pos.fused = true;

	for (int i = 0; i < 5; ++i) {
		EXPECT_TRUE(step(200000));
	}
}

TEST_F(LowAltitudeSettlingTest, FreshReportsCannotHideStalledPositionFusion)
{
	ASSERT_TRUE(step());
	gnss_pos.fused = false;
	gnss_pos.innovation_rejected = true;

	for (int i = 0; i < 3; ++i) {
		EXPECT_TRUE(step(250000));
	}

	EXPECT_FALSE(step(1));
	EXPECT_TRUE(settle.finished());
	gnss_pos.fused = true;
	gnss_pos.innovation_rejected = false;
	EXPECT_FALSE(step());
}

TEST_F(LowAltitudeSettlingTest, UnfusedPositionBeforeBrakeHeightPreventsPause)
{
	height_m = 2.f;
	gnss_pos.fused = false;

	for (int i = 0; i < 4; ++i) {
		EXPECT_FALSE(step(200000));
	}

	EXPECT_TRUE(settle.finished());
	height_m = 1.f;
	gnss_pos.fused = true;
	EXPECT_FALSE(step());
}

TEST_F(LowAltitudeSettlingTest, RequireRecentFusionOnMatchingEstimator)
{
	EXPECT_FALSE(settle.fixedRtk(now_us, gps, flags, {}, 0));
	gnss_pos.estimator_instance = 1;
	EXPECT_FALSE(fixedRtk());
	EXPECT_TRUE(settle.fixedRtk(now_us, gps, flags, gnss_pos, 1));
	gnss_pos.estimator_instance = 0;
	gnss_pos.time_last_fuse = 0;
	EXPECT_FALSE(fixedRtk());
	gnss_pos.time_last_fuse = now_us + 1;
	EXPECT_FALSE(fixedRtk());
	gnss_pos.time_last_fuse = now_us;
	gnss_pos.timestamp = now_us - 1;
	EXPECT_FALSE(fixedRtk());
	gnss_pos.timestamp = now_us + 1;
	EXPECT_FALSE(fixedRtk());
	gnss_pos.timestamp = gnss_pos.time_last_fuse = now_us - 750001;
	EXPECT_FALSE(fixedRtk());
}

TEST_F(LowAltitudeSettlingTest, OnlyHealthySelectedEstimator)
{
	estimator_selector_status_s selector{};
	selector.timestamp = now_us;
	selector.instances_available = 2;
	selector.primary_instance = 1;
	selector.healthy[0] = true;
	EXPECT_FALSE(settle.validSelector(now_us, selector));
	selector.healthy[1] = true;
	EXPECT_TRUE(settle.validSelector(now_us, selector));
	selector.primary_instance = 2;
	EXPECT_FALSE(settle.validSelector(now_us, selector));
	selector.primary_instance = 0;
	selector.timestamp = now_us - 2000001;
	EXPECT_FALSE(settle.validSelector(now_us, selector));
}

TEST_F(LowAltitudeSettlingTest, LossOfFixEndsPausePermanently)
{
	ASSERT_TRUE(step());
	gps.fix_type = sensor_gps_s::FIX_TYPE_RTK_FLOAT;
	EXPECT_FALSE(step());
	gps.fix_type = sensor_gps_s::FIX_TYPE_RTK_FIXED;
	EXPECT_FALSE(step());
	height_m = 2.f;
	EXPECT_FALSE(step());
	height_m = 1.f;
	EXPECT_FALSE(step());
	approach();
	EXPECT_TRUE(step());
}

TEST_F(LowAltitudeSettlingTest, NoLateEntryAfterOrdinaryGps)
{
	gps.fix_type = sensor_gps_s::FIX_TYPE_3D;
	approach();
	gps.fix_type = sensor_gps_s::FIX_TYPE_RTK_FIXED;
	EXPECT_FALSE(step());
	EXPECT_TRUE(settle.finished());
}

TEST_F(LowAltitudeSettlingTest, SettledApproachSkipsPause)
{
	error_m = config.radius_m;
	local.vx = config.speed_m_s;
	local.vz = 0.5f;
	height_m = 2.f;

	for (int i = 0; i < 8; ++i) {
		EXPECT_FALSE(step(100000));
	}

	height_m = config.brake_height_m;
	EXPECT_FALSE(step());
	error_m = 1.f;
	EXPECT_FALSE(step());
	EXPECT_TRUE(settle.finished());
}

TEST_F(LowAltitudeSettlingTest, BrakingHeightAndOneShotTimeout)
{
	config.brake_height_m = 2.f;
	height_m = 2.01f;
	EXPECT_FALSE(step());
	height_m = 2.f;
	ASSERT_TRUE(step());
	height_m = 2.05f;

	for (int i = 1; i < 60; ++i) {
		ASSERT_TRUE(step(100000));
	}

	EXPECT_FALSE(step(100000));
	EXPECT_TRUE(settle.finished());
	height_m = 1.95f;
	EXPECT_FALSE(step());
}

TEST_F(LowAltitudeSettlingTest, CustomTimeoutCannotBeExtended)
{
	config.timeout_s = 0.4f;
	ASSERT_TRUE(step());
	config.timeout_s = 20.f;
	EXPECT_TRUE(step(200000));
	EXPECT_FALSE(step(200000));
	EXPECT_TRUE(settle.finished());
}

TEST_F(LowAltitudeSettlingTest, UninterruptedStabilityRequired)
{
	ASSERT_TRUE(step());
	error_m = 0.20f;

	for (int i = 0; i < 7; ++i) {
		EXPECT_TRUE(step(100000));
	}

	local.vx = 0.10f;
	local.vy = 0.10f;
	EXPECT_TRUE(step());
	local.vy = 0.f;

	for (int i = 0; i < 7; ++i) {
		EXPECT_TRUE(step(100000));
	}

	tilt(26.f);
	EXPECT_TRUE(step());
	tilt(24.f);

	for (int i = 0; i < 7; ++i) {
		EXPECT_TRUE(step(100000));
	}

	EXPECT_FALSE(step(100000));
	EXPECT_TRUE(settle.finished());
}

TEST_F(LowAltitudeSettlingTest, CustomThresholdsAndDwell)
{
	config.radius_m = 0.04f;
	config.speed_m_s = 0.05f;
	config.tilt_deg = 5.f;
	config.stable_s = 0.20f;
	error_m = 0.05f;
	ASSERT_TRUE(step());
	EXPECT_TRUE(step(200000));
	error_m = 0.03f;
	local.vx = 0.06f;
	EXPECT_TRUE(step(200000));
	local.vx = 0.04f;
	tilt(6.f);
	EXPECT_TRUE(step(200000));
	tilt(4.f);
	EXPECT_TRUE(step(200000));
	EXPECT_FALSE(step(200000));
}

TEST_F(LowAltitudeSettlingTest, ExcursionsNeverRestartTimeout)
{
	config.timeout_s = 0.8f;
	ASSERT_TRUE(step());

	for (int i = 1; i < 8; ++i) {
		error_m = i % 2 ? 0.f : 0.8f;
		EXPECT_TRUE(step(100000));
	}

	EXPECT_FALSE(step(100000));
}

TEST_F(LowAltitudeSettlingTest, NoPauseBelowCutoffOrOnLateActivation)
{
	settle.reset();
	EXPECT_FALSE(step());
	EXPECT_TRUE(settle.finished());
	approach();
	ASSERT_TRUE(step());
	height_m = 0.59f;
	EXPECT_FALSE(step());
	EXPECT_TRUE(settle.finished());
}

TEST_F(LowAltitudeSettlingTest, InterventionOrEstimatorResetCancels)
{
	ASSERT_TRUE(step());
	settle.inhibit();
	EXPECT_FALSE(step());
	approach();
	ASSERT_TRUE(step());
	++local.xy_reset_counter;
	EXPECT_FALSE(step());
	approach();
	ASSERT_TRUE(step());
	++attitude.quat_reset_counter;
	EXPECT_FALSE(step());
	approach();
	ASSERT_TRUE(step());
	local.dead_reckoning = true;
	EXPECT_FALSE(step());
}

TEST_F(LowAltitudeSettlingTest, InvalidInputsReleaseDescent)
{
	ASSERT_TRUE(step());
	EXPECT_FALSE(step(250001));
	approach();
	ASSERT_TRUE(step());
	attitude.timestamp_sample = now_us - 300000;
	++now_us;
	EXPECT_FALSE(update());
	approach();
	ASSERT_TRUE(step());
	local.vx = NAN;
	EXPECT_FALSE(step());
	local.vx = 0.f;
	approach();
	attitude.q[0] = 0.f;
	EXPECT_FALSE(step());
}

TEST_F(LowAltitudeSettlingTest, InvalidSettingsAndZeroTimeoutCannotHold)
{
	config.timeout_s = 0.f;
	EXPECT_FALSE(step());
	config.timeout_s = 31.f;
	approach();
	EXPECT_FALSE(step());
	config.timeout_s = 6.f;
	config.stable_s = NAN;
	approach();
	EXPECT_FALSE(step());
}
}
