#include <gtest/gtest.h>
#include "BackTransitionTurn.hpp"

using namespace matrix;

namespace
{
constexpr float dt_s = 0.01f;
constexpr float nominal_rate_deg_s = 10.f;
const Vector2f origin_ne_m(0.f, 0.f);
const Vector2f velocity_ne_m_s(20.f, 0.f);
const Vector2f target_ne_m(100.f, 100.f);
const Quatf forward(Eulerf(0.f, -M_PI_2_F, 0.f));

float nose_heading_rad(const Quatf &q)
{
	const Vector3f nose_ned = -q.dcm_z();
	return atan2f(nose_ned(1), nose_ned(0));
}

float bank_rad(const Quatf &q)
{
	return Eulerf(q * Quatf(Eulerf(0.f, M_PI_2_F, 0.f))).phi();
}

TEST(BackTransitionTurn, RequiresOptInAndYieldsToPath)
{
	EXPECT_FALSE(BackTransitionTurn::selected(false, false));
	EXPECT_FALSE(BackTransitionTurn::selected(false, true));
	EXPECT_FALSE(BackTransitionTurn::selected(true, true));
	EXPECT_TRUE(BackTransitionTurn::selected(true, false));
}

TEST(BackTransitionTurn, NominalWhenInactiveOrAligned)
{
	BackTransitionTurn turn;
	EXPECT_TRUE(turn.update(forward, origin_ne_m, velocity_ne_m_s, dt_s, 0) == forward);
	ASSERT_TRUE(turn.start(Vector2f(100.f, 0.f), origin_ne_m, velocity_ne_m_s, forward, 0, nominal_rate_deg_s));
	EXPECT_TRUE(turn.update(forward, origin_ne_m, velocity_ne_m_s, dt_s, 0) == forward);
}

TEST(BackTransitionTurn, RejectsInvalidEntry)
{
	BackTransitionTurn turn;
	EXPECT_FALSE(turn.start(origin_ne_m, origin_ne_m, velocity_ne_m_s, forward, 0, nominal_rate_deg_s));
	EXPECT_FALSE(turn.start(-target_ne_m, origin_ne_m, velocity_ne_m_s, forward, 0, nominal_rate_deg_s));
	EXPECT_FALSE(turn.start(target_ne_m, origin_ne_m, Vector2f(4.f, 0.f), forward, 0, nominal_rate_deg_s));
	EXPECT_FALSE(turn.start(Vector2f(NAN, 0.f), origin_ne_m, velocity_ne_m_s, forward, 0, nominal_rate_deg_s));
	EXPECT_FALSE(turn.start(target_ne_m, origin_ne_m, velocity_ne_m_s, Quatf(), 0, nominal_rate_deg_s));
	const Quatf scaled_forward(1.f, 0.f, -1.f, 0.f);
	EXPECT_FALSE(turn.start(target_ne_m, origin_ne_m, velocity_ne_m_s, scaled_forward, 0, nominal_rate_deg_s));
	EXPECT_FALSE(turn.active());
}

TEST(BackTransitionTurn, InvalidRateRejectsEntryAndClearsPreviousCommand)
{
	BackTransitionTurn turn;

	for (float rate_deg_s : {0.f, -1.f, 0.9f, 20.1f, NAN, INFINITY}) {
		ASSERT_TRUE(turn.start(target_ne_m, origin_ne_m, velocity_ne_m_s, forward, 0, nominal_rate_deg_s));
		turn.update(forward, origin_ne_m, velocity_ne_m_s, dt_s, 0);
		EXPECT_FALSE(turn.start(target_ne_m, origin_ne_m, velocity_ne_m_s, forward, 0, rate_deg_s));
		EXPECT_FALSE(turn.active());
		EXPECT_TRUE(turn.update(forward, origin_ne_m, velocity_ne_m_s, dt_s, 0) == forward);
	}
}

TEST(BackTransitionTurn, BankSlewAppliesToRollInReversalAndReleaseOnly)
{
	BackTransitionTurn turn;
	const Vector2f beyond_target_ne_m(0.f, 200.f);
	const Vector2f slow_ne_m_s(4.f, 0.f);

	for (float rate_deg_s : {1.f, 5.f, 10.f, 20.f}) {
		ASSERT_TRUE(turn.start(target_ne_m, origin_ne_m, velocity_ne_m_s, forward, 0, rate_deg_s));
		const float step_rad = math::radians(rate_deg_s) * dt_s;
		Quatf command = turn.update(forward, origin_ne_m, velocity_ne_m_s, dt_s, 0);
		EXPECT_NEAR(bank_rad(command), step_rad, 1e-5f);
		EXPECT_NEAR(nose_heading_rad(command), math::radians(5.f) * dt_s, 1e-5f);

		const int steps_to_limit = static_cast<int>(ceilf(6.f / (rate_deg_s * dt_s)));

		for (int i = 0; i < steps_to_limit; i++) {
			command = turn.update(forward, origin_ne_m, velocity_ne_m_s, dt_s, 0);
		}

		EXPECT_NEAR(bank_rad(command), math::radians(6.f), 1e-5f);
		command = turn.update(forward, beyond_target_ne_m, velocity_ne_m_s, dt_s, 0);
		EXPECT_NEAR(bank_rad(command), math::radians(6.f) - step_rad, 1e-5f);
		const float heading_rad = nose_heading_rad(command);
		command = turn.update(forward, origin_ne_m, slow_ne_m_s, dt_s, 0);
		EXPECT_NEAR(bank_rad(command), math::radians(6.f) - 2.f * step_rad, 1e-5f);
		EXPECT_NEAR(nose_heading_rad(command), heading_rad, 1e-5f);
	}
}

TEST(BackTransitionTurn, BothDirectionsRateAndAngleLimits)
{
	for (int sign : {-1, 1}) {
		BackTransitionTurn turn;
		ASSERT_TRUE(turn.start(Vector2f(100.f, sign * 100.f), origin_ne_m, velocity_ne_m_s, forward, 0, nominal_rate_deg_s));
		Quatf command = forward;

		for (int i = 0; i < 1000; i++) {
			const Quatf next = turn.update(forward, origin_ne_m, velocity_ne_m_s, dt_s, 0);
			EXPECT_LE(fabsf(nose_heading_rad(next) - nose_heading_rad(command)), math::radians(5.f) * dt_s + 1e-5f);
			EXPECT_LE(fabsf(bank_rad(next) - bank_rad(command)), math::radians(10.f) * dt_s + 1e-5f);
			EXPECT_LE(fabsf(bank_rad(next)), math::radians(6.f) + 1e-5f);
			EXPECT_LE(fabsf(nose_heading_rad(next)), math::radians(35.f) + 1e-5f);
			command = next;
		}

		EXPECT_NEAR(nose_heading_rad(command), sign * math::radians(35.f), 1e-5f);
		EXPECT_NEAR(bank_rad(command), sign * math::radians(6.f), 1e-5f);
	}
}

TEST(BackTransitionTurn, PreservesThrustTiltThroughoutPitchUp)
{
	BackTransitionTurn turn;
	ASSERT_TRUE(turn.start(target_ne_m, origin_ne_m, velocity_ne_m_s, forward, 0, nominal_rate_deg_s));

	for (int i = 0; i <= 1000; i++) {
		const Quatf nominal(Eulerf(0.f, -M_PI_2_F * (1.f - i / 1000.f), 0.f));
		const Quatf command = turn.update(nominal, origin_ne_m, velocity_ne_m_s, dt_s, 0);
		EXPECT_NEAR(command.norm(), 1.f, 1e-5f);
		EXPECT_NEAR(command.dcm_z()(2), nominal.dcm_z()(2), 1e-5f);
	}
}

TEST(BackTransitionTurn, BankBoundsChangeInPitchTrimProjection)
{
	BackTransitionTurn turn;
	ASSERT_TRUE(turn.start(target_ne_m, origin_ne_m, velocity_ne_m_s, forward, 0, nominal_rate_deg_s));
	const Quatf nominal(Eulerf(0.f, math::radians(-45.f), 0.f));
	Quatf command;

	for (int i = 0; i < 100; i++) {
		command = turn.update(nominal, origin_ne_m, velocity_ne_m_s, dt_s, 0);
	}

	EXPECT_NEAR(bank_rad(command), math::radians(6.f), 1e-5f);
	EXPECT_NEAR(Dcmf(command)(2, 0), Dcmf(nominal)(2, 0) * cosf(math::radians(6.f)), 1e-5f);
	EXPECT_NEAR(Dcmf(command)(2, 2), Dcmf(nominal)(2, 2), 1e-5f);
}

TEST(BackTransitionTurn, ReleasesBankWithoutRestartAtLowSpeedOrPastTarget)
{
	for (int scenario : {0, 1, 2}) {
		BackTransitionTurn turn;
		ASSERT_TRUE(turn.start(target_ne_m, origin_ne_m, velocity_ne_m_s, forward, 0, nominal_rate_deg_s));
		Quatf command = forward;

		for (int i = 0; i < 100; i++) {
			command = turn.update(forward, origin_ne_m, velocity_ne_m_s, dt_s, 0);
		}

		const float heading = nose_heading_rad(command);
		const Vector2f remaining_m = scenario == 1 ? Vector2f(5.f, 5.f) : Vector2f(-30.f, 0.f);
		const Vector2f position_m = scenario == 0 ? origin_ne_m : target_ne_m - remaining_m;
		const Vector2f speed_m_s = scenario == 0 ? Vector2f(5.f, 0.f) : velocity_ne_m_s;
		command = turn.update(forward, position_m, speed_m_s, dt_s, 0);

		for (int i = 0; i < 100; i++) {
			command = turn.update(forward, origin_ne_m, velocity_ne_m_s, dt_s, 0);
		}

		EXPECT_NEAR(nose_heading_rad(command), heading, 1e-5f);
		EXPECT_NEAR(bank_rad(command), 0.f, 1e-5f);
	}
}

TEST(BackTransitionTurn, ResetOrBadDataCancelsUntilNextEntry)
{
	for (int scenario : {0, 1, 2}) {
		BackTransitionTurn turn;
		ASSERT_TRUE(turn.start(target_ne_m, origin_ne_m, velocity_ne_m_s, forward, 0, nominal_rate_deg_s));
		turn.update(forward, origin_ne_m, velocity_ne_m_s, dt_s, 0);
		const Vector2f velocity = scenario == 0 ? Vector2f(NAN, 0.f) : velocity_ne_m_s;
		const Quatf command = turn.update(forward, origin_ne_m, velocity, scenario == 1 ? NAN : dt_s, scenario == 2);
		EXPECT_FALSE(turn.active());
		EXPECT_TRUE(command == forward);
		EXPECT_TRUE(turn.update(forward, origin_ne_m, velocity_ne_m_s, dt_s, 0) == forward);
		ASSERT_TRUE(turn.start(target_ne_m, origin_ne_m, velocity_ne_m_s, forward, 0, nominal_rate_deg_s));
		EXPECT_NEAR(nose_heading_rad(turn.update(forward, origin_ne_m, velocity_ne_m_s, dt_s, 0)), math::radians(0.05f), 1e-5f);
	}
}

TEST(BackTransitionTurn, CrossesSouthInShortDirection)
{
	BackTransitionTurn turn;
	const Quatf south(Eulerf(0.f, -M_PI_2_F, math::radians(179.f)));
	const Vector2f velocity(-20.f, 0.35f);
	ASSERT_TRUE(turn.start(Vector2f(-100.f, -2.f), origin_ne_m, velocity, south, 0, nominal_rate_deg_s));
	const Quatf q = turn.update(south, origin_ne_m, velocity, dt_s, 0);
	EXPECT_GT(nose_heading_rad(q), nose_heading_rad(south));
	EXPECT_GT(bank_rad(q), 0.f);
}
}
