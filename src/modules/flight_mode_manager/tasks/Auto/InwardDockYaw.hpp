#pragma once

#include "DockClearance.hpp"
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>

class InwardDockYaw
{
public:
	struct Config {
		float center_north_m;
		float center_east_m;
		float pad_bearing_deg;
		float radius_m;
		int32_t turn_limit_deg;
		float auto_rate_deg_s;
		float auto_accel_deg_s2;
	};

	static bool permitted(const vehicle_status_s &status)
	{
		return status.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION
		       && status.arming_state == vehicle_status_s::ARMING_STATE_ARMED && !status.failsafe
		       && status.is_vtol_tailsitter && !status.in_transition_mode
		       && status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	}

	void reset() { *this = InwardDockYaw{}; }

	void inhibit()
	{
		_inhibited = true;
		pause();
	}

	float update(uint64_t now_us, float dt_s, const Config &config, const vehicle_local_position_s &local,
		     const vehicle_attitude_s &attitude, float north_from_waypoint_m, float east_from_waypoint_m,
		     float height_m, float weather_rate_rad_s)
	{
		constexpr float cutoff_m = 3.f;
		constexpr float max_dt_s = 0.1f;
		constexpr uint64_t max_gap_us = 250000;
		const float north_m = north_from_waypoint_m - config.center_north_m;
		const float east_m = east_from_waypoint_m - config.center_east_m;

		if (_inhibited || !valid(config) || !fresh(now_us, local.timestamp_sample) || !fresh(now_us, attitude.timestamp_sample)
		    || !local.xy_valid || !local.z_valid || !local.v_xy_valid || !local.v_z_valid || !local.heading_good_for_control
		    || !(fabsf(local.heading) <= M_PI_F) || !std::isfinite(north_m) || !std::isfinite(east_m)
		    || !std::isfinite(height_m) || !std::isfinite(weather_rate_rad_s)
		    || !(dt_s > 0.f && dt_s <= max_dt_s) || (_last_us && (now_us < _last_us || now_us - _last_us > max_gap_us))
		    || estimatorReset(local, attitude)) {
			inhibit();
			return NAN;
		}

		_last_us = now_us;
		const float remaining_deg = config.turn_limit_deg - _requested_travel_rad / rad_per_deg;

		if (!_turning_complete && (height_m <= cutoff_m || remaining_deg < 1.f)) {
			_turning_complete = true;
			_command_rad = std::isfinite(_command_rad) ? local.heading : NAN;
		}

		constexpr float max_horizontal_m_s = 0.25f;
		constexpr float max_descent_m_s = 1.5f;
		constexpr float max_climb_m_s = 0.1f;

		if (fabsf(weather_rate_rad_s) > 0.f || !(hypotf(local.vx, local.vy) <= max_horizontal_m_s)
		    || !(local.vz >= -max_climb_m_s && local.vz <= max_descent_m_s) || !upright(attitude)
		    || hypotf(north_m, east_m) <= config.radius_m) {
			pause();
			return NAN;
		}

		if (_turning_complete) {
			constexpr float release_error_rad = 4.f * rad_per_deg;

			if (!(fabsf(matrix::wrap_pi(_command_rad - local.heading)) <= release_error_rad)) {
				inhibit();
			}

			return _command_rad;
		}

		constexpr uint64_t quiet_time_us = 400000;

		if (!_quiet_since_us) {
			_quiet_since_us = now_us;
		}

		if (now_us - _quiet_since_us < quiet_time_us) {
			return NAN;
		}

		const float reference_rad = std::isfinite(_command_rad) ? _command_rad : local.heading;
		constexpr float tracking_limit_rad = 12.f * rad_per_deg;

		if (fabsf(matrix::wrap_pi(reference_rad - local.heading)) > tracking_limit_rad) {
			pause();
			return NAN;
		}

		constexpr float tolerance_rad = 3.f * rad_per_deg;
		constexpr uint64_t refresh_us = 100000;
		constexpr float recheck_distance_m = 0.025f;
		const DockClearance pad(north_m, east_m, config.pad_bearing_deg * rad_per_deg);

		if (!_selection_us || now_us - _selection_us >= refresh_us
		    || hypotf(north_m - _last_north_m, east_m - _last_east_m) >= recheck_distance_m) {
			_target_rad = pad.correctionRad(reference_rad, static_cast<int32_t>(remaining_deg));
			_last_north_m = north_m;
			_last_east_m = east_m;
			_selection_us = now_us;
		}

		if (!std::isfinite(_target_rad) || !pad.fits(_target_rad)) {
			pause();
			return NAN;
		}

		const float error_rad = matrix::wrap_pi(_target_rad - reference_rad);
		constexpr float max_assist_deg_s = 24.f;
		constexpr float auto_rate_fraction = 0.8f;
		constexpr float gain_per_s = 2.f;
		constexpr float taper_height_m = 1.f;
		const float max_rate_rad_s = fminf(max_assist_deg_s, auto_rate_fraction * config.auto_rate_deg_s) * rad_per_deg;
		const float max_step_rad_s = config.auto_accel_deg_s2 * rad_per_deg * dt_s;
		const float rate_limit_rad_s = max_rate_rad_s * fminf(1.f, (height_m - cutoff_m) / taper_height_m);
		const float desired_rad_s = copysignf(fminf(rate_limit_rad_s,
						      gain_per_s * fmaxf(0.f, fabsf(error_rad) - tolerance_rad)), error_rad);

		if (fabsf(error_rad) <= tolerance_rad || error_rad * _rate_rad_s < 0.f) {
			_rate_rad_s = 0.f;
			return _command_rad;
		}

		const float rate_rad_s = fmaxf(_rate_rad_s - max_step_rad_s, fminf(_rate_rad_s + max_step_rad_s, desired_rad_s));
		const float limit_rad_s = fminf(rate_limit_rad_s, remaining_deg * rad_per_deg / dt_s);
		_rate_rad_s = fmaxf(-limit_rad_s, fminf(limit_rad_s, rate_rad_s));
		_requested_travel_rad += fabsf(_rate_rad_s) * dt_s;
		_command_rad = matrix::wrap_pi(reference_rad + _rate_rad_s * dt_s);
		return _command_rad;
	}

private:
	static constexpr float rad_per_deg = 0.01745329252f;

	static bool valid(const Config &config)
	{
		constexpr float max_offset_m = 1.22f;
		return config.turn_limit_deg > 0 && config.turn_limit_deg <= 180
		       && config.radius_m >= 0.f && config.radius_m <= DockClearance::pad_half_side_m
		       && fabsf(config.pad_bearing_deg) <= 180.f && fabsf(config.center_north_m) <= max_offset_m
		       && fabsf(config.center_east_m) <= max_offset_m && std::isfinite(config.auto_rate_deg_s)
		       && config.auto_rate_deg_s > 0.f && std::isfinite(config.auto_accel_deg_s2) && config.auto_accel_deg_s2 > 0.f;
	}

	static bool fresh(uint64_t now_us, uint64_t sample_us)
	{
		constexpr uint64_t max_age_us = 250000;
		return sample_us && sample_us <= now_us && now_us - sample_us <= max_age_us;
	}

	static bool upright(const vehicle_attitude_s &attitude)
	{
		const float *q = attitude.q;
		const float norm_squared = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
		constexpr float norm_tolerance = 0.01f;
		constexpr float cos_max_tilt = 0.984808f;
		return fabsf(norm_squared - 1.f) <= norm_tolerance
		       && 1.f - 2.f * (q[1] * q[1] + q[2] * q[2]) / norm_squared >= cos_max_tilt;
	}

	bool estimatorReset(const vehicle_local_position_s &local, const vehicle_attitude_s &attitude)
	{
		const uint8_t current[] = {local.xy_reset_counter, local.z_reset_counter, local.vxy_reset_counter,
					   local.vz_reset_counter, local.heading_reset_counter, attitude.quat_reset_counter, local.dist_bottom_reset_counter
					  };

		for (unsigned i = 0; i < sizeof(current); ++i) {
			if (_last_us && _resets[i] != current[i]) {
				return true;
			}

			_resets[i] = current[i];
		}

		return false;
	}

	void pause()
	{
		_quiet_since_us = 0;
		_selection_us = 0;
		_command_rad = NAN;
		_rate_rad_s = 0.f;
	}

	uint64_t _last_us{0};
	uint64_t _quiet_since_us{0};
	uint64_t _selection_us{0};
	float _last_north_m{0.f};
	float _last_east_m{0.f};
	float _target_rad{NAN};
	float _command_rad{NAN};
	float _rate_rad_s{0.f};
	float _requested_travel_rad{0.f};
	uint8_t _resets[7] {};
	bool _turning_complete{false};
	bool _inhibited{false};
};
