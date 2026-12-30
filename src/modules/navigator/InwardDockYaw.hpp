#pragma once

#include "TransitionHeadingSettling.hpp"
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>

class InwardDockYaw
{
public:
	static constexpr uint64_t position_wait_us = 4000000;
	static constexpr uint64_t heading_wait_us = 11000000;

	static bool permitted(int32_t mode, const vehicle_status_s &status, bool landed, bool roi_active)
	{
		return mode == 1 && status.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION
		       && status.arming_state == vehicle_status_s::ARMING_STATE_ARMED && !status.failsafe
		       && status.is_vtol_tailsitter && !status.in_transition_mode
		       && status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING && !landed && !roi_active;
	}

	static float targetRad(float aircraft_north_m, float aircraft_east_m, float center_north_m, float center_east_m)
	{
		constexpr float minimum_offset_m = 0.25f;
		constexpr float maximum_center_component_m = 1.22f;
		const float north_m = aircraft_north_m - center_north_m;
		const float east_m = aircraft_east_m - center_east_m;

		if (!std::isfinite(north_m) || !std::isfinite(east_m)
		    || fabsf(center_north_m) > maximum_center_component_m || fabsf(center_east_m) > maximum_center_component_m
		    || hypotf(north_m, east_m) < minimum_offset_m) {
			return NAN;
		}

		return atan2f(east_m, north_m);
	}

	void start(uint32_t mission_id, int32_t sequence, float center_north_m, float center_east_m,
		   float touchdown_altitude_amsl_m)
	{
		*this = InwardDockYaw{};
		_mission_id = mission_id;
		_sequence = sequence;
		_center_north_m = center_north_m;
		_center_east_m = center_east_m;
		_touchdown_altitude_amsl_m = touchdown_altitude_amsl_m;
		_active = std::isfinite(touchdown_altitude_amsl_m);
	}

	bool matches(uint32_t mission_id, int32_t sequence) const
	{
		return _active && _mission_id == mission_id && _sequence == sequence;
	}

	void cancel() { *this = InwardDockYaw{}; }
	bool active() const { return _active; }
	bool started() const { return _started_us != 0; }
	float targetRad() const { return _target_rad; }
	uint64_t turnDeadlineUs() const { return _turn_deadline_us; }
	float landingHeadingRad() const { return _aligned ? _target_rad : NAN; }

	void update(uint64_t now_us, const vehicle_global_position_s &global, const vehicle_local_position_s &local,
		    float aircraft_north_m, float aircraft_east_m, bool position_settled)
	{
		if (!_active || (!_started_us && !position_settled)) {
			return;
		}

		if (!_started_us) {
			_started_us = now_us;
			_heading_reset = local.heading_reset_counter;
			_position_reset = global.lat_lon_reset_counter;
			_altitude_reset = global.alt_reset_counter;
			_xy_reset = local.xy_reset_counter;
			_velocity_reset = local.vxy_reset_counter;
		}

		constexpr float minimum_height_m = 4.f;
		const float speed_m_s = hypotf(local.vx, local.vy);

		if (now_us < _started_us || !fresh(now_us, global.timestamp_sample) || !fresh(now_us, local.timestamp_sample)
		    || !global.lat_lon_valid || !global.alt_valid || !local.xy_valid || !local.v_xy_valid
		    || !local.heading_good_for_control || !std::isfinite(local.heading) || !std::isfinite(speed_m_s)
		    || !std::isfinite(aircraft_north_m) || !std::isfinite(aircraft_east_m) || !std::isfinite(global.alt)
		    || global.alt - _touchdown_altitude_amsl_m < minimum_height_m
		    || global.lat_lon_reset_counter != _position_reset || global.alt_reset_counter != _altitude_reset
		    || local.heading_reset_counter != _heading_reset || local.xy_reset_counter != _xy_reset
		    || local.vxy_reset_counter != _velocity_reset) {
			cancel();
			return;
		}

		if (!_turn_deadline_us) {
			if (now_us - _started_us >= position_wait_us) {
				cancel();
				return;
			}

			constexpr float stable_speed_m_s = 0.15f;

			if (!position_settled || speed_m_s > stable_speed_m_s) {
				return;
			}

			_target_rad = targetRad(aircraft_north_m, aircraft_east_m, _center_north_m, _center_east_m);

			if (!std::isfinite(_target_rad)) {
				cancel();
				return;
			}

			_turn_deadline_us = now_us + heading_wait_us;
		}

		if (now_us >= _turn_deadline_us) {
			cancel();
			return;
		}

		constexpr float tolerance_rad = 0.174533f;
		constexpr float maximum_rate_rad_s = 0.174533f;
		constexpr float dwell_s = 0.4f;
		_aligned = _alignment.update(now_us, local.timestamp_sample, local.heading_reset_counter, local.heading,
					     _target_rad, position_settled, tolerance_rad, maximum_rate_rad_s, dwell_s);
	}

private:
	static bool fresh(uint64_t now_us, uint64_t sample_us)
	{
		constexpr uint64_t maximum_age_us = 250000;
		return sample_us && sample_us <= now_us && now_us - sample_us <= maximum_age_us;
	}

	TransitionHeadingSettling _alignment;
	uint64_t _started_us{0};
	uint64_t _turn_deadline_us{0};
	uint32_t _mission_id{0};
	int32_t _sequence{-1};
	float _center_north_m{0.f};
	float _center_east_m{0.f};
	float _touchdown_altitude_amsl_m{NAN};
	float _target_rad{NAN};
	uint8_t _heading_reset{0};
	uint8_t _position_reset{0};
	uint8_t _altitude_reset{0};
	uint8_t _xy_reset{0};
	uint8_t _velocity_reset{0};
	bool _active{false};
	bool _aligned{false};
};
