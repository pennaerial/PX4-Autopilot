#include <gtest/gtest.h>

#include "BackTransitionPitchTrim.hpp"

using namespace time_literals;

class BackTransitionPitchTrim : public ::testing::Test
{
protected:
	static constexpr hrt_abstime now = 3_s;
	vehicle_attitude_s attitude{};
	vehicle_rates_setpoint_s rates{};
	vtol_vehicle_status_s vtol{};
	vehicle_status_s status{};
	vehicle_control_mode_s mode{};

	void SetUp() override
	{
		attitude.timestamp_sample = rates.timestamp = vtol.timestamp = now;
		status.timestamp = mode.timestamp = now;
		status.arming_state = vehicle_status_s::ARMING_STATE_ARMED;
		status.is_vtol_tailsitter = status.in_transition_mode = true;
		mode.flag_armed = mode.flag_control_attitude_enabled = mode.flag_control_rates_enabled = true;
		vtol.vehicle_vtol_state = vtol_vehicle_status_s::VEHICLE_VTOL_STATE_TRANSITION_TO_MC;
		setPitch(-60.f);
	}

	void setPitch(float pitch_deg)
	{
		matrix::Quatf(matrix::Eulerf(0.f, math::radians(pitch_deg), 0.f)).copyTo(attitude.q);
	}

	float output(float trim = 0.2f, float fade_deg = 45.f) const
	{
		return back_transition::additivePitchTrim(trim, fade_deg, attitude, rates, vtol, status, mode, now);
	}
};

TEST_F(BackTransitionPitchTrim, RoundedQuaternionAtPitchLimits)
{
	for (float component : {0.70710683f, 0.708f, 0.706f}) {
		matrix::Quatf(component, 0.f, -component, 0.f).copyTo(attitude.q);
		EXPECT_FLOAT_EQ(output(), 0.2f);
		attitude.q[2] = component;
		EXPECT_FLOAT_EQ(output(), 0.f);
	}
}

TEST_F(BackTransitionPitchTrim, AcceptsExpandedRange)
{
	for (float trim : {0.30f, 0.50f, 0.80f}) {
		EXPECT_FLOAT_EQ(output(trim), trim);
	}
}

TEST_F(BackTransitionPitchTrim, BoundedFade)
{
	for (float fade_deg : {15.f, 45.f, 85.f}) {
		float previous = 0.f;

		for (int step = 0; step <= 900; ++step) {
			setPitch(-step * 0.1f);
			const float trim = output(0.8f, fade_deg);
			EXPECT_GE(trim, previous - 1e-6f);
			EXPECT_LE(trim, 0.8f);
			previous = trim;
		}

		setPitch(-fade_deg / 2.f);
		EXPECT_NEAR(output(0.2f, fade_deg), 0.1f, 1e-6f);
		setPitch(0.f);
		EXPECT_FLOAT_EQ(output(0.2f, fade_deg), 0.f);
	}
}

TEST_F(BackTransitionPitchTrim, RejectsInvalidSettingsAndAttitudes)
{
	for (float trim : {0.f, -0.1f, 0.8001f, NAN, INFINITY}) {
		EXPECT_FLOAT_EQ(output(trim), 0.f);
	}

	for (float fade_deg : {0.f, 14.f, 86.f, NAN}) {
		EXPECT_FLOAT_EQ(output(0.2f, fade_deg), 0.f);
	}

	for (float component : {0.f, 2.f, NAN, INFINITY}) {
		matrix::Quatf(component, 0.f, -component, 0.f).copyTo(attitude.q);
		EXPECT_FLOAT_EQ(output(), 0.f);
	}
}

TEST_F(BackTransitionPitchTrim, RequiresFreshAttitudeAndRateTarget)
{
	for (hrt_abstime stamp : {hrt_abstime{0}, now - 101_ms, now + 1_ms}) {
		rates.timestamp = stamp;
		EXPECT_FLOAT_EQ(output(), 0.f);
		rates.timestamp = now;
		attitude.timestamp_sample = stamp;
		EXPECT_FLOAT_EQ(output(), 0.f);
		attitude.timestamp_sample = now;
	}

	rates.reset_integral = true;
	EXPECT_FLOAT_EQ(output(), 0.f);
}

TEST_F(BackTransitionPitchTrim, RequiresFreshCommanderMessagesIndependently)
{
	for (auto timestamp : {&status.timestamp, &mode.timestamp}) {
		*timestamp = now - 1_s;
		EXPECT_FLOAT_EQ(output(), 0.2f);

		for (hrt_abstime invalid : {hrt_abstime{0}, now - 1_s - 1_us, now + 1_us}) {
			*timestamp = invalid;
			EXPECT_FLOAT_EQ(output(), 0.f);
			*timestamp = now;
			EXPECT_FLOAT_EQ(output(), 0.2f);
		}
	}
}

TEST_F(BackTransitionPitchTrim, RequiresBothCommanderMessagesToReportArmed)
{
	status.arming_state = vehicle_status_s::ARMING_STATE_DISARMED;
	EXPECT_FLOAT_EQ(output(), 0.f);
	mode.flag_armed = false;
	status.arming_state = vehicle_status_s::ARMING_STATE_ARMED;
	EXPECT_FLOAT_EQ(output(), 0.f);
	mode.flag_armed = true;
	EXPECT_FLOAT_EQ(output(), 0.2f);
}

TEST_F(BackTransitionPitchTrim, DisengagesOnAbortBeforeCommanderUpdate)
{
	ASSERT_FLOAT_EQ(output(), 0.2f);
	vtol.fixed_wing_system_failure = true;
	EXPECT_FLOAT_EQ(output(), 0.f);
	vtol.fixed_wing_system_failure = false;
	vtol.timestamp = now - 1_s;
	EXPECT_FLOAT_EQ(output(), 0.2f);
	vtol.timestamp = now - 2_s;
	EXPECT_FLOAT_EQ(output(), 0.f);
	vtol.timestamp = now;

	for (auto state : {
		     vtol.VEHICLE_VTOL_STATE_MC, vtol.VEHICLE_VTOL_STATE_FW,
		     vtol.VEHICLE_VTOL_STATE_TRANSITION_TO_FW, vtol.VEHICLE_VTOL_STATE_UNDEFINED
	     }) {
		vtol.vehicle_vtol_state = state;
		EXPECT_FLOAT_EQ(output(), 0.f);
	}
}

TEST_F(BackTransitionPitchTrim, RequiresActiveTailsitterAttitudeControl)
{
	for (bool *flag : {
		     &status.is_vtol_tailsitter, &status.in_transition_mode, &mode.flag_armed,
		     &mode.flag_control_attitude_enabled, &mode.flag_control_rates_enabled
	     }) {
		*flag = false;
		EXPECT_FLOAT_EQ(output(), 0.f);
		*flag = true;
	}

	status.in_transition_to_fw = true;
	EXPECT_FLOAT_EQ(output(), 0.f);
	status.in_transition_to_fw = false;
	status.failsafe = true;
	EXPECT_FLOAT_EQ(output(), 0.f);
}

TEST_F(BackTransitionPitchTrim, FadeUsesHoverPitchAcrossBankAndHeading)
{
	for (float roll_deg : {-45.f, 8.f, 45.f}) {
		for (float yaw_deg : {-170.f, 0.f, 135.f}) {
			const matrix::Eulerf angles(math::radians(roll_deg), math::radians(-22.5f), math::radians(yaw_deg));
			matrix::Quatf(angles).copyTo(attitude.q);
			EXPECT_NEAR(output(), 0.1f, 1e-6f);
		}
	}
}
