#include <gtest/gtest.h>
#include <hrt_work.h>
#include <px4_platform_common/px4_work_queue/WorkItemSingleShot.hpp>
#include <modules/fw_att_control/FixedwingAttitudeControl.hpp>
#include <modules/fw_rate_control/FixedwingRateControl.hpp>

namespace
{
using matrix::Dcmf;
using matrix::Vector3f;

constexpr float tolerance = 1e-5f;
constexpr float half_sqrt_two = 0.70710678f;
const Quatf level_north{half_sqrt_two, 0.f, -half_sqrt_two, 0.f};
const Quatf level_east{0.5f, 0.5f, -0.5f, 0.5f};

class TailsitterFrame : public ::testing::Test
{
protected:
	static void SetUpTestSuite()
	{
		hrt_init();
		hrt_work_queue_init();
		ASSERT_EQ(px4::WorkQueueManagerStart(), PX4_OK);
		static px4::WorkItemSingleShot keep_queue_alive(px4::wq_configurations::nav_and_controllers, [](void *) {}, nullptr);
		param_control_autosave(false);
	}

	void SetUp() override
	{
		status.is_vtol = true;
		status.is_vtol_tailsitter = true;
		status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
		mode.flag_control_rates_enabled = true;
		mode.flag_control_attitude_enabled = true;
		mode.flag_control_auto_enabled = true;
	}

	void publishState()
	{
		status.timestamp = hrt_absolute_time();
		mode.timestamp = status.timestamp;
		ASSERT_TRUE(status_pub.publish(status));
		ASSERT_TRUE(mode_pub.publish(mode));
	}

	void stepAttitude(FixedwingAttitudeControl &controller, const Quatf &body_to_ned,
			  const Quatf &fw_setpoint = Quatf{1.f, 0.f, 0.f, 0.f})
	{
		vehicle_attitude_s attitude{};
		vehicle_attitude_setpoint_s setpoint{};
		attitude.timestamp = attitude.timestamp_sample = hrt_absolute_time();
		setpoint.timestamp = attitude.timestamp;
		body_to_ned.copyTo(attitude.q);
		fw_setpoint.copyTo(setpoint.q_d);
		ASSERT_TRUE(attitude_sp_pub.publish(setpoint));
		ASSERT_TRUE(attitude_pub.publish(attitude));
		controller.Run();
		controller.ScheduleClear();
	}

	void primeAttitude(FixedwingAttitudeControl &controller)
	{
		publishState();
		stepAttitude(controller, level_north);
	}

	void expectAxes(const Dcmf &fw_to_ned, const Vector3f &forward, const Vector3f &right, const Vector3f &down)
	{
		for (int axis = 0; axis < 3; ++axis) {
			EXPECT_NEAR(fw_to_ned(axis, 0), forward(axis), tolerance);
			EXPECT_NEAR(fw_to_ned(axis, 1), right(axis), tolerance);
			EXPECT_NEAR(fw_to_ned(axis, 2), down(axis), tolerance);
		}
	}

	vehicle_status_s status{};
	vehicle_control_mode_s mode{};
	uORB::Publication<vehicle_status_s> status_pub{ORB_ID(vehicle_status)};
	uORB::Publication<vehicle_control_mode_s> mode_pub{ORB_ID(vehicle_control_mode)};
	uORB::Publication<vehicle_attitude_s> attitude_pub{ORB_ID(vehicle_attitude)};
	uORB::Publication<vehicle_attitude_setpoint_s> attitude_sp_pub{ORB_ID(vehicle_attitude_setpoint)};
	uORB::Publication<vehicle_angular_velocity_s> gyro_pub{ORB_ID(vehicle_angular_velocity)};
};

TEST_F(TailsitterFrame, ForwardFlightNorthAndEast)
{
	FixedwingAttitudeControl controller(true);
	primeAttitude(controller);
	stepAttitude(controller, level_north);
	expectAxes(controller._R, {1.f, 0.f, 0.f}, {0.f, 1.f, 0.f}, {0.f, 0.f, 1.f});
	stepAttitude(controller, level_east);
	expectAxes(controller._R, {0.f, 1.f, 0.f}, {-1.f, 0.f, 0.f}, {0.f, 0.f, 1.f});
}

TEST_F(TailsitterFrame, RightBankWhileHeadingEast)
{
	FixedwingAttitudeControl controller(true);
	primeAttitude(controller);
	const Quatf body_to_ned{Eulerf{M_PI_2_F, math::radians(-60.f), 0.f}};
	const float cos_bank = cosf(math::radians(30.f));
	stepAttitude(controller, body_to_ned);
	expectAxes(controller._R, {0.f, 1.f, 0.f}, {-cos_bank, 0.f, 0.5f}, {0.5f, 0.f, cos_bank});
}

TEST_F(TailsitterFrame, HoverAndMidTransition)
{
	FixedwingAttitudeControl controller(true);
	status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	primeAttitude(controller);
	stepAttitude(controller, Quatf{1.f, 0.f, 0.f, 0.f});
	expectAxes(controller._R, {0.f, 0.f, -1.f}, {0.f, 1.f, 0.f}, {1.f, 0.f, 0.f});

	status.in_transition_mode = true;
	publishState();
	stepAttitude(controller, Quatf{Eulerf{0.f, -M_PI_4_F, 0.f}});
	expectAxes(controller._R, {half_sqrt_two, 0.f, -half_sqrt_two}, {0.f, 1.f, 0.f},
	{half_sqrt_two, 0.f, half_sqrt_two});
}

TEST_F(TailsitterFrame, AirplaneCommandsUseSignedBodyAxes)
{
	FixedwingAttitudeControl controller(true);
	uORB::Subscription rates_sub{ORB_ID(vehicle_rates_setpoint)};
	vehicle_rates_setpoint_s rates{};
	primeAttitude(controller);

	const float angle_rad = 0.1f;
	stepAttitude(controller, level_north, Quatf{Eulerf{angle_rad, 0.f, 0.f}});
	ASSERT_TRUE(rates_sub.update(&rates));
	EXPECT_LT(rates.yaw, -tolerance);
	EXPECT_NEAR(rates.pitch, 0.f, tolerance);
	EXPECT_NEAR(rates.roll, 0.f, tolerance);

	stepAttitude(controller, level_north, Quatf{Eulerf{0.f, angle_rad, 0.f}});
	ASSERT_TRUE(rates_sub.update(&rates));
	EXPECT_GT(rates.pitch, tolerance);
	EXPECT_NEAR(rates.roll, 0.f, tolerance);
	EXPECT_NEAR(rates.yaw, 0.f, tolerance);

	uORB::Publication<fixed_wing_runway_control_s> runway_pub{ORB_ID(fixed_wing_runway_control)};
	fixed_wing_runway_control_s runway{};
	runway.timestamp = hrt_absolute_time();
	runway.takeoff_ground_roll = true;
	runway.runway_heading = angle_rad;
	controller._param_fw_w_hdg_p.set(1.f);
	ASSERT_TRUE(runway_pub.publish(runway));
	stepAttitude(controller, level_north);
	ASSERT_TRUE(rates_sub.update(&rates));
	EXPECT_GT(rates.roll, tolerance);
	EXPECT_NEAR(rates.pitch, 0.f, tolerance);
	EXPECT_NEAR(rates.yaw, 0.f, tolerance);
}

TEST_F(TailsitterFrame, ConventionalFixedWingKeepsBodyAxes)
{
	FixedwingAttitudeControl controller;
	status.is_vtol = false;
	status.is_vtol_tailsitter = false;
	primeAttitude(controller);
	stepAttitude(controller, Quatf{1.f, 0.f, 0.f, 0.f});
	expectAxes(controller._R, {1.f, 0.f, 0.f}, {0.f, 1.f, 0.f}, {0.f, 0.f, 1.f});
}

TEST_F(TailsitterFrame, BothTrimsKeepTheSameAttitudeUntilTheNextRateCycle)
{
	FixedwingRateControl controller(true);
	uORB::Publication<vtol_vehicle_status_s> vtol_pub{ORB_ID(vtol_vehicle_status)};
	uORB::Publication<vehicle_rates_setpoint_s> rates_sp_pub{ORB_ID(vehicle_rates_setpoint)};
	uORB::Subscription torque_sub{ORB_ID(vehicle_torque_setpoint_virtual_fw)};
	status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	status.in_transition_mode = true;
	status.arming_state = vehicle_status_s::ARMING_STATE_ARMED;
	mode.flag_armed = true;
	publishState();

	vtol_vehicle_status_s vtol{};
	vtol.vehicle_vtol_state = vtol_vehicle_status_s::VEHICLE_VTOL_STATE_TRANSITION_TO_MC;
	vehicle_rates_setpoint_s rates_sp{};
	vehicle_attitude_s attitude{};
	vtol.timestamp = rates_sp.timestamp = attitude.timestamp = attitude.timestamp_sample = hrt_absolute_time();
	level_north.copyTo(attitude.q);
	ASSERT_TRUE(vtol_pub.publish(vtol));
	ASSERT_TRUE(rates_sp_pub.publish(rates_sp));
	ASSERT_TRUE(attitude_pub.publish(attitude));

	const auto step_rate_control = [&]() {
		vehicle_angular_velocity_s gyro{};
		gyro.timestamp = gyro.timestamp_sample = hrt_absolute_time();
		ASSERT_TRUE(gyro_pub.publish(gyro));
		controller.Run();
		controller.ScheduleClear();
	};

	step_rate_control();
	controller._landed = false;
	controller._param_vt_b_add_trim.set(0.2f);
	controller._param_vt_b_add_fade.set(45.f);
	step_rate_control();
	vehicle_torque_setpoint_s torque{};
	ASSERT_TRUE(torque_sub.update(&torque));
	EXPECT_NEAR(controller._tailsitter_trim_scale, 1.f, tolerance);
	ASSERT_NEAR(torque.xyz[1], 0.2f, tolerance);

	const float hover_pitch_rad = math::radians(-22.5f);
	attitude.timestamp = attitude.timestamp_sample = hrt_absolute_time();
	Quatf{Eulerf{0.f, hover_pitch_rad, 0.f}}.copyTo(attitude.q);
	ASSERT_TRUE(attitude_pub.publish(attitude));
	EXPECT_NEAR(controller.backTransitionPitchTrim(), 0.2f, tolerance);
	EXPECT_TRUE(controller._vehicle_attitude_sub.updated());

	step_rate_control();
	ASSERT_TRUE(torque_sub.update(&torque));
	EXPECT_NEAR(controller._tailsitter_trim_scale, sinf(-hover_pitch_rad), tolerance);
	EXPECT_NEAR(torque.xyz[1], 0.1f, tolerance);
}

TEST_F(TailsitterFrame, GyroAndRateCommandsFollowAirplaneGainsInBodyCoordinates)
{
	FixedwingRateControl controller(true);
	uORB::Publication<vehicle_rates_setpoint_s> setpoint_pub{ORB_ID(vehicle_rates_setpoint)};
	uORB::Subscription torque_sub{ORB_ID(vehicle_torque_setpoint_virtual_fw)};
	publishState();

	vehicle_angular_velocity_s gyro{};
	gyro.timestamp = gyro.timestamp_sample = hrt_absolute_time();
	ASSERT_TRUE(gyro_pub.publish(gyro));
	controller.Run();
	controller.ScheduleClear();

	controller._param_fw_arsp_scale_en.set(0);
	controller._param_fw_rr_p.set(0.2f);
	controller._param_fw_pr_p.set(0.3f);
	controller._param_fw_yr_p.set(0.4f);
	controller._param_fw_rr_ff.set(0.f);
	controller._param_fw_pr_ff.set(0.f);
	controller._param_fw_yr_ff.set(0.f);
	controller._param_fw_rll_to_yaw_ff.set(0.f);

	const Vector3f body_rate_rad_s{0.1f, -0.2f, 0.4f};
	const Vector3f expected_body_torque{0.04f, -0.06f, 0.08f};

	for (bool measured : {false, true}) {
		vehicle_rates_setpoint_s command{};
		gyro.timestamp = gyro.timestamp_sample = command.timestamp = hrt_absolute_time();

		if (measured) {
			body_rate_rad_s.copyTo(gyro.xyz);

		} else {
			command.roll = body_rate_rad_s(0);
			command.pitch = body_rate_rad_s(1);
			command.yaw = body_rate_rad_s(2);
		}

		ASSERT_TRUE(setpoint_pub.publish(command));
		ASSERT_TRUE(gyro_pub.publish(gyro));
		controller.Run();
		controller.ScheduleClear();
		vehicle_torque_setpoint_s torque{};
		ASSERT_TRUE(torque_sub.update(&torque));

		for (int axis = 0; axis < 3; ++axis) {
			EXPECT_NEAR(torque.xyz[axis], (measured ? -1.f : 1.f) * expected_body_torque(axis), tolerance);
		}
	}

	status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	publishState();
	controller._param_fw_hov_p_p.set(0.6f);
	controller._param_fw_hov_y_p.set(0.7f);
	gyro.timestamp = gyro.timestamp_sample = hrt_absolute_time();
	ASSERT_TRUE(gyro_pub.publish(gyro));
	controller.Run();
	controller.ScheduleClear();
	vehicle_torque_setpoint_s hover_torque{};
	ASSERT_TRUE(torque_sub.update(&hover_torque));
	EXPECT_NEAR(hover_torque.xyz[1], 0.12f, tolerance);
	EXPECT_NEAR(hover_torque.xyz[2], -0.28f, tolerance);
}

}
