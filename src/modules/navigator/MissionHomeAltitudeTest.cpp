#include <gtest/gtest.h>

#include "navigator.h"

extern "C" int dataman_main(int argc, char *argv[]);

class MissionHomeAltitudeTest : public ::testing::Test
{
protected:
	static void SetUpTestSuite()
	{
		char module[] = "dataman";
		char start[] = "start";
		char ram[] = "-r";
		char *args[] = {module, start, ram, nullptr};
		ASSERT_EQ(dataman_main(3, args), PX4_OK);
	}

	static void TearDownTestSuite()
	{
		char module[] = "dataman";
		char stop[] = "stop";
		char *args[] = {module, stop, nullptr};
		EXPECT_EQ(dataman_main(2, args), PX4_OK);
	}

	Navigator navigator;
	Mission &mission{navigator._mission};
	home_position_s &home{*navigator.get_home_position()};
	position_setpoint_triplet_s &triplet{*navigator.get_position_setpoint_triplet()};

	void SetUp() override
	{
		home.alt = 36.53f;
		home.valid_alt = true;
		triplet.previous.valid = true;
		triplet.previous.alt = 61.53f;
		triplet.current.valid = true;
		triplet.current.type = position_setpoint_s::SETPOINT_TYPE_POSITION;
		triplet.current.alt = 66.53f;
		triplet.next.valid = true;
		triplet.next.alt = 36.53f;
		navigator._pos_sp_triplet_updated = false;
	}

	void correctHomeAltitude()
	{
		home.alt = 35.20f;
		++home.update_count;
		mission.updateMissionAltAfterHomeChanged();
	}
};

TEST_F(MissionHomeAltitudeTest, BackTransitionPreservesApproachAndConsumesHomeUpdate)
{
	auto &item = mission._mission_item;
	item.nav_cmd = NAV_CMD_VTOL_LAND;
	item.altitude_is_relative = true;
	item.altitude = 0.f;
	mission.set_vtol_transition_item(&item, vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC);

	correctHomeAltitude();

	EXPECT_FLOAT_EQ(triplet.previous.alt, 61.53f);
	EXPECT_FLOAT_EQ(triplet.current.alt, 66.53f);
	EXPECT_FLOAT_EQ(triplet.next.alt, 36.53f);
	EXPECT_FALSE(navigator._pos_sp_triplet_updated);

	item.nav_cmd = NAV_CMD_WAYPOINT;
	item.altitude = 30.f;
	mission.updateMissionAltAfterHomeChanged();
	EXPECT_FLOAT_EQ(triplet.current.alt, 66.53f);
	EXPECT_FALSE(navigator._pos_sp_triplet_updated);
}

TEST_F(MissionHomeAltitudeTest, RelativeWaypointStillShiftsValidSetpoints)
{
	auto &item = mission._mission_item;
	item.nav_cmd = NAV_CMD_WAYPOINT;
	item.altitude_is_relative = true;
	item.altitude = 30.f;

	correctHomeAltitude();

	EXPECT_FLOAT_EQ(triplet.previous.alt, 60.20f);
	EXPECT_FLOAT_EQ(triplet.current.alt, 65.20f);
	EXPECT_FLOAT_EQ(triplet.next.alt, 35.20f);
	EXPECT_TRUE(navigator._pos_sp_triplet_updated);
}
