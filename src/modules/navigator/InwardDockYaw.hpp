#pragma once

#include "DockClearance.hpp"
#include "TransitionHeadingSettling.hpp"
#include <uORB/topics/vehicle_attitude.h>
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

	void start(uint32_t mission_id, int32_t sequence, float center_north_m, float center_east_m,
		   float touchdown_altitude_amsl_m, float pad_bearing_deg, int32_t maximum_turn_deg, float no_turn_radius_m)
	{
		*this = InwardDockYaw{};
		_mission_id = mission_id;
		_sequence = sequence;
		_center_north_m = center_north_m;
		_center_east_m = center_east_m;
		_touchdown_altitude_amsl_m = touchdown_altitude_amsl_m;
		constexpr float maximum_center_component_m = 1.22f;
		constexpr float radians_per_degree = 0.01745329252f;
		_pad_bearing_rad = pad_bearing_deg * radians_per_degree;
		_maximum_turn_deg = maximum_turn_deg;
		_no_turn_radius_m = no_turn_radius_m;
		_active = maximum_turn_deg > 0 && maximum_turn_deg <= 180
			  && no_turn_radius_m >= 0.f && no_turn_radius_m <= DockClearance::pad_half_side_m
			  && std::isfinite(touchdown_altitude_amsl_m) && fabsf(pad_bearing_deg) <= 180.f
			  && fabsf(center_north_m) <= maximum_center_component_m && fabsf(center_east_m) <= maximum_center_component_m;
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
		    const vehicle_attitude_s &attitude, float aircraft_north_m, float aircraft_east_m, bool position_settled)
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
			_vertical_velocity_reset = local.vz_reset_counter;
			_attitude_reset = attitude.quat_reset_counter;
		}

		constexpr float minimum_height_m = 4.f;
		const float speed_m_s = hypotf(local.vx, local.vy);

		if (now_us < _started_us || !fresh(now_us, global.timestamp_sample) || !fresh(now_us, local.timestamp_sample)
		    || !fresh(now_us, attitude.timestamp_sample) || attitude.quat_reset_counter != _attitude_reset
		    || !local.v_z_valid || !std::isfinite(local.vz) || local.vz_reset_counter != _vertical_velocity_reset
		    || !global.lat_lon_valid || !global.alt_valid || !local.xy_valid || !local.v_xy_valid
		    || !local.heading_good_for_control || !(fabsf(local.heading) <= M_PI_F) || !std::isfinite(speed_m_s)
		    || !std::isfinite(aircraft_north_m) || !std::isfinite(aircraft_east_m) || !std::isfinite(global.alt)
		    || global.alt - _touchdown_altitude_amsl_m < minimum_height_m
		    || global.lat_lon_reset_counter != _position_reset || global.alt_reset_counter != _altitude_reset
		    || local.heading_reset_counter != _heading_reset || local.xy_reset_counter != _xy_reset
		    || local.vxy_reset_counter != _velocity_reset) {
			cancel();
			return;
		}

		const float *q = attitude.q;
		const float norm_squared = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
		constexpr float norm_tolerance = 0.01f;

		if (!(fabsf(norm_squared - 1.f) <= norm_tolerance)) {
			cancel();
			return;
		}

		const float tilt_cosine = 1.f - 2.f * (q[1] * q[1] + q[2] * q[2]) / norm_squared;
		constexpr float start_tilt_cosine = 0.984808f;
		constexpr float cancel_tilt_cosine = 0.965926f;
		constexpr float stable_horizontal_m_s = 0.15f;
		constexpr float stable_vertical_m_s = 0.20f;
		constexpr float cancel_speed_m_s = 0.5f;
		constexpr float maximum_rate_rad_s = 0.174533f;
		constexpr float dwell_s = 0.5f;
		const bool stable = position_settled && speed_m_s <= stable_horizontal_m_s
				    && fabsf(local.vz) <= stable_vertical_m_s && tilt_cosine >= start_tilt_cosine;
		const float north_from_center_m = aircraft_north_m - _center_north_m;
		const float east_from_center_m = aircraft_east_m - _center_east_m;
		const DockClearance pad(north_from_center_m, east_from_center_m, _pad_bearing_rad);

		if (!_turn_deadline_us) {
			if (now_us - _started_us >= position_wait_us
			    || hypotf(north_from_center_m, east_from_center_m) <= _no_turn_radius_m) {
				cancel();
				return;
			}

			if (!_alignment.update(now_us, local.timestamp_sample, local.heading_reset_counter, local.heading,
					       local.heading, stable, DockClearance::heading_tolerance_rad, maximum_rate_rad_s, dwell_s)) {
				return;
			}

			_alignment.reset();
			_target_rad = pad.correctionRad(local.heading, _maximum_turn_deg);

			if (!std::isfinite(_target_rad)) {
				cancel();
				return;
			}

			_turn_deadline_us = now_us + heading_wait_us;
		}

		if (now_us >= _turn_deadline_us || !position_settled || tilt_cosine < cancel_tilt_cosine
		    || speed_m_s > cancel_speed_m_s || fabsf(local.vz) > cancel_speed_m_s || !pad.fits(_target_rad)) {
			cancel();
			return;
		}

		_aligned = _alignment.update(now_us, local.timestamp_sample, local.heading_reset_counter, local.heading,
					     _target_rad, stable && pad.fits(local.heading), DockClearance::heading_tolerance_rad,
					     maximum_rate_rad_s, dwell_s);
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
	int32_t _maximum_turn_deg{0};
	float _center_north_m{0.f};
	float _center_east_m{0.f};
	float _touchdown_altitude_amsl_m{NAN};
	float _target_rad{NAN};
	float _pad_bearing_rad{0.f};
	float _no_turn_radius_m{0.f};
	uint8_t _heading_reset{0};
	uint8_t _position_reset{0};
	uint8_t _altitude_reset{0};
	uint8_t _xy_reset{0};
	uint8_t _velocity_reset{0};
	uint8_t _vertical_velocity_reset{0};
	uint8_t _attitude_reset{0};
	bool _active{false};
	bool _aligned{false};
};
