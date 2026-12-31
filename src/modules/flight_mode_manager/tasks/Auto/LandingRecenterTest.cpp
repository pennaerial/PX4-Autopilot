#include <gtest/gtest.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/vehicle_attitude_setpoint.h>
#include "FlightTaskAuto.hpp"

namespace
{
class LandingTask : public FlightTaskAuto
{
public:
	float requestedDownSpeedMps() const { return _unsmoothed_velocity_setpoint(2); }
	float requestedNorthSpeedMps() const { return _unsmoothed_velocity_setpoint(0); }
};

class LandingRecenterTest : public ::testing::Test
{
protected:
	static void SetUpTestSuite()
	{
		hrt_init();
		param_control_autosave(false);
	}

	void configure(int32_t enabled, int32_t weather_vane)
	{
		const int32_t single_imu = 1;
		ASSERT_EQ(param_set(param_find("SENS_IMU_MODE"), &single_imu), 0);
		ASSERT_EQ(param_set(param_find("WV_EN"), &weather_vane), 0);
		ASSERT_EQ(param_set(param_find("MIS_LSET_EN"), &enabled), 0);
	}

	void publish(float height_m, uint8_t fix_type, bool authorized = true)
	{
		const uint64_t now_us = hrt_absolute_time();
		vehicle_status_s status{};
		status.timestamp = now_us;
		status.nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;
		status.arming_state = vehicle_status_s::ARMING_STATE_ARMED;
		status.is_vtol_tailsitter = true;
		status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
		ASSERT_TRUE(status_pub.publish(status));

		vehicle_local_position_s local{};
		local.timestamp = local.timestamp_sample = now_us;
		local.xy_valid = local.z_valid = local.v_xy_valid = local.v_z_valid = true;
		local.xy_global = local.z_global = local.heading_good_for_control = true;
		local.ref_timestamp = 1;
		local.ref_lat = 34.;
		local.ref_lon = -118.;
		local.ref_alt = 100.f;
		local.x = 0.5f;
		local.z = -height_m;
		ASSERT_TRUE(position_pub.publish(local));

		vehicle_attitude_s attitude{};
		attitude.timestamp = attitude.timestamp_sample = now_us;
		attitude.q[0] = 1.f;
		ASSERT_TRUE(attitude_pub.publish(attitude));

		vehicle_attitude_setpoint_s roll_request{};
		roll_request.timestamp = now_us;
		roll_request.q_d[0] = cosf(0.15f);
		roll_request.q_d[1] = sinf(0.15f);
		ASSERT_TRUE(attitude_sp_pub.publish(roll_request));

		sensor_gps_s gps{};
		gps.timestamp = now_us;
		gps.device_id = 123;
		gps.fix_type = fix_type;
		gps.vel_ned_valid = true;
		ASSERT_TRUE(gps_pub.publish(gps));

		estimator_status_flags_s flags{};
		flags.timestamp = now_us;
		flags.cs_gnss_pos = true;
		ASSERT_TRUE(flags_pub.publish(flags));

		position_setpoint_triplet_s triplet{};
		triplet.timestamp = now_us;
		triplet.current.timestamp = 1;
		triplet.current.valid = true;
		triplet.current.type = position_setpoint_s::SETPOINT_TYPE_LAND;
		triplet.current.yaw = NAN;
		triplet.current.alt = local.ref_alt;
		triplet.current.lat = local.ref_lat;
		triplet.current.lon = local.ref_lon;
		triplet.current.acceptance_radius = 1.f;
		navigator_mission_item_s mission{};
		mission.timestamp = now_us;
		mission.low_settle_setpoint_timestamp = authorized ? triplet.current.timestamp : 0;
		ASSERT_TRUE(mission_pub.publish(mission));
		ASSERT_TRUE(triplet_pub.publish(triplet));
	}

	void start(LandingTask &task, uint8_t fix_type, bool authorized = true)
	{
		publish(2.f, fix_type, authorized);
		ASSERT_TRUE(task.updateInitialize());
		ASSERT_TRUE(task.activate(FlightTask::empty_trajectory_setpoint));
		ASSERT_TRUE(task.updateInitialize());
		ASSERT_TRUE(task.update());
		EXPECT_GT(task.requestedDownSpeedMps(), 0.f);
	}

	void descend(LandingTask &task, uint8_t fix_type, bool authorized = true)
	{
		publish(1.f, fix_type, authorized);
		ASSERT_TRUE(task.updateInitialize());
		ASSERT_TRUE(task.update());
	}

	uORB::Publication<vehicle_status_s> status_pub{ORB_ID(vehicle_status)};
	uORB::Publication<vehicle_attitude_setpoint_s> attitude_sp_pub{ORB_ID(vehicle_attitude_setpoint)};
	uORB::Publication<vehicle_attitude_s> attitude_pub{ORB_ID(vehicle_attitude)};
	uORB::Publication<vehicle_local_position_s> position_pub{ORB_ID(vehicle_local_position)};
	uORB::Publication<sensor_gps_s> gps_pub{ORB_ID(vehicle_gps_position)};
	uORB::Publication<estimator_status_flags_s> flags_pub{ORB_ID(estimator_status_flags)};
	uORB::Publication<navigator_mission_item_s> mission_pub{ORB_ID(navigator_mission_item)};
	uORB::Publication<position_setpoint_triplet_s> triplet_pub{ORB_ID(position_setpoint_triplet)};
};

TEST_F(LandingRecenterTest, FixedRtkPausesVerticalMotionOnlyAndFloatReleases)
{
	configure(1, 1);
	LandingTask task;
	start(task, sensor_gps_s::FIX_TYPE_RTK_FIXED);
	descend(task, sensor_gps_s::FIX_TYPE_RTK_FIXED);
	EXPECT_FLOAT_EQ(task.requestedDownSpeedMps(), 0.f);
	EXPECT_LT(task.requestedNorthSpeedMps(), 0.f);
	EXPECT_TRUE(std::isnan(task.getTrajectorySetpoint().yaw));
	EXPECT_GT(task.getTrajectorySetpoint().yawspeed, 0.f);
	descend(task, sensor_gps_s::FIX_TYPE_RTK_FLOAT);
	EXPECT_GT(task.requestedDownSpeedMps(), 0.f);
	descend(task, sensor_gps_s::FIX_TYPE_RTK_FIXED);
	EXPECT_GT(task.requestedDownSpeedMps(), 0.f);
}

TEST_F(LandingRecenterTest, OrdinaryGpsMatchesDisabledLanding)
{
	configure(0, 0);
	LandingTask disabled;
	start(disabled, sensor_gps_s::FIX_TYPE_RTK_FIXED);
	descend(disabled, sensor_gps_s::FIX_TYPE_RTK_FIXED);
	ASSERT_GT(disabled.requestedDownSpeedMps(), 0.f);
	configure(1, 0);
	LandingTask ordinary;
	start(ordinary, sensor_gps_s::FIX_TYPE_3D);
	descend(ordinary, sensor_gps_s::FIX_TYPE_3D);
	EXPECT_FLOAT_EQ(ordinary.requestedDownSpeedMps(), disabled.requestedDownSpeedMps());
	EXPECT_FLOAT_EQ(ordinary.getTrajectorySetpoint().yaw, disabled.getTrajectorySetpoint().yaw);
}

TEST_F(LandingRecenterTest, RequiresMatchingNavigatorPermission)
{
	configure(1, 1);
	LandingTask task;
	start(task, sensor_gps_s::FIX_TYPE_RTK_FIXED, false);
	descend(task, sensor_gps_s::FIX_TYPE_RTK_FIXED, false);
	EXPECT_GT(task.requestedDownSpeedMps(), 0.f);
}
}
