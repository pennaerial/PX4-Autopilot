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

	bool holding() const { return _phase == Phase::Hold; }

	void inhibit()
	{
		_phase = Phase::Final;
		releaseHeading();
	}

	float update(uint64_t now_us, float dt_s, const Config &config, const vehicle_local_position_s &local,
		     const vehicle_attitude_s &attitude, float north_from_waypoint_m, float east_from_waypoint_m,
		     float height_m, float weather_rate_rad_s)
	{
		if (_phase == Phase::Final && !std::isfinite(_command_rad)) {
			return NAN;
		}

		constexpr float max_dt_s = 0.1f;
		constexpr uint64_t max_gap_us = 250000;
		const float north_m = north_from_waypoint_m - config.center_north_m;
		const float east_m = east_from_waypoint_m - config.center_east_m;
		const float speed_m_s = hypotf(local.vx, local.vy);
		const float tilt_cos = tiltCosine(attitude);

		if (!valid(config) || !fresh(now_us, local.timestamp_sample) || !fresh(now_us, attitude.timestamp_sample)
		    || !local.xy_valid || !local.z_valid || !local.v_xy_valid || !local.v_z_valid || !local.heading_good_for_control
		    || !(fabsf(local.heading) <= M_PI_F) || !std::isfinite(north_m) || !std::isfinite(east_m)
		    || !std::isfinite(height_m) || !std::isfinite(weather_rate_rad_s) || !std::isfinite(tilt_cos)
		    || !std::isfinite(speed_m_s) || !std::isfinite(local.vz)
		    || !(dt_s > 0.f && dt_s <= max_dt_s) || (_last_us && (now_us <= _last_us || now_us - _last_us > max_gap_us))
		    || estimatorReset(local, attitude)) {
			inhibit();
			return NAN;
		}

		const bool first_sample = !_last_us;
		_last_us = now_us;
		const bool outside = hypotf(north_m, east_m) > config.radius_m;

		if (_phase == Phase::Final) {
			return retainHeading(local, weather_rate_rad_s, speed_m_s, tilt_cos, outside);
		}

		constexpr float minimum_height_m = 0.60f;
		constexpr float brake_height_m = 1.17f;

		if (height_m < minimum_height_m || (first_sample && height_m <= brake_height_m)) {
			inhibit();
			return NAN;
		}

		if (_phase == Phase::Approach) {
			constexpr float drift_m_s = 0.10f;
			constexpr uint64_t recent_motion_us = 1000000;
			constexpr float cos_15_deg = 0.965926f;

			if (speed_m_s > drift_m_s) {
				_last_drift_us = now_us;
			}

			if (height_m > brake_height_m) {
				return NAN;
			}

			const bool drifting = _last_drift_us && now_us - _last_drift_us <= recent_motion_us;

			if (!outside && !drifting && tilt_cos >= cos_15_deg) {
				inhibit();
				return NAN;
			}

			_phase = Phase::Hold;
			_hold_start_us = now_us;
		}

		constexpr uint64_t wait_limit_us = 6000000;
		constexpr uint64_t total_limit_us = 11000000;
		const uint64_t limit_us = _requested_travel_rad > 0.f ? total_limit_us : wait_limit_us;

		if (now_us - _hold_start_us >= limit_us) {
			_phase = Phase::Final;

			if (std::isfinite(retainHeading(local, weather_rate_rad_s, speed_m_s, tilt_cos, outside))) {
				_command_rad = local.heading;
			}

			return _command_rad;
		}

		constexpr float cos_8_deg = 0.990268f;
		constexpr float settled_speed_m_s = 0.12f;
		const float horizontal_limit_m_s = std::isfinite(_command_rad) ? max_guided_speed_m_s : settled_speed_m_s;

		if (fabsf(weather_rate_rad_s) > 0.f || tilt_cos < cos_8_deg || speed_m_s >= horizontal_limit_m_s
		    || fabsf(local.vz) >= settled_speed_m_s) {
			releaseHeading();
			return NAN;
		}

		if (!_quiet_since_us) {
			_quiet_since_us = now_us;
		}

		constexpr uint64_t centered_dwell_us = 700000;
		const uint64_t quiet_us = now_us - _quiet_since_us;

		if (!outside) {
			if (std::isfinite(_command_rad) || _selection_us) {
				releaseHeading();

			} else if (quiet_us >= centered_dwell_us) {
				inhibit();
			}

			return NAN;
		}

		constexpr float near_waypoint_m = 0.16f;
		constexpr uint64_t turn_dwell_us = 850000;
		constexpr uint64_t recenter_dwell_us = 1500000;
		const bool near_waypoint = hypotf(north_from_waypoint_m, east_from_waypoint_m) < near_waypoint_m;

		if (!std::isfinite(_command_rad) && quiet_us < (near_waypoint ? turn_dwell_us : recenter_dwell_us)) {
			return NAN;
		}

		return guide(now_us, dt_s, config, local.heading, north_m, east_m);
	}

private:
	enum class Phase { Approach, Hold, Final };
	static constexpr float rad_per_deg = 0.01745329252f;
	static constexpr float max_guided_speed_m_s = 0.25f;

	float retainHeading(const vehicle_local_position_s &local, float weather_rate_rad_s, float speed_m_s,
			    float tilt_cos, bool outside)
	{
		constexpr float release_error_rad = 4.f * rad_per_deg;
		constexpr float cos_10_deg = 0.984808f;
		constexpr float max_descent_m_s = 1.5f;
		constexpr float max_climb_m_s = 0.1f;

		if (!outside || fabsf(weather_rate_rad_s) > 0.f || speed_m_s >= max_guided_speed_m_s || tilt_cos < cos_10_deg
		    || local.vz < -max_climb_m_s || local.vz > max_descent_m_s
		    || fabsf(matrix::wrap_pi(_command_rad - local.heading)) > release_error_rad) {
			inhibit();
		}

		return _command_rad;
	}

	float guide(uint64_t now_us, float dt_s, const Config &config, float heading_rad, float north_m, float east_m)
	{
		const float remaining_deg = config.turn_limit_deg - _requested_travel_rad / rad_per_deg;
		const float reference_rad = std::isfinite(_command_rad) ? _command_rad : heading_rad;
		constexpr float tracking_limit_rad = 12.f * rad_per_deg;
		const float tracking_error_rad = fabsf(matrix::wrap_pi(reference_rad - heading_rad));

		if (tracking_error_rad > tracking_limit_rad) {
			releaseHeading();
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

		const float error_rad = matrix::wrap_pi(_target_rad - reference_rad);

		if (remaining_deg < 1.f || !std::isfinite(_target_rad) || !pad.fits(_target_rad)
		    || fabsf(error_rad) <= tolerance_rad) {
			constexpr uint64_t final_dwell_us = 700000;
			_rate_rad_s = 0.f;

			if (tracking_error_rad > tolerance_rad) {
				_aligned_since_us = 0;

			} else if (!_aligned_since_us) {
				_aligned_since_us = now_us;

			} else if (now_us - _aligned_since_us >= final_dwell_us) {
				_phase = Phase::Final;
				_command_rad = std::isfinite(_command_rad) ? heading_rad : NAN;
			}

			return _command_rad;
		}

		_aligned_since_us = 0;
		constexpr float max_assist_deg_s = 24.f;
		constexpr float auto_rate_fraction = 0.8f;
		constexpr float gain_per_s = 2.f;
		const float max_rate_rad_s = fminf(max_assist_deg_s, auto_rate_fraction * config.auto_rate_deg_s) * rad_per_deg;
		const float max_step_rad_s = config.auto_accel_deg_s2 * rad_per_deg * dt_s;
		constexpr float taper_offset_rad = 2.f * rad_per_deg;
		const float desired_rad_s = copysignf(fminf(max_rate_rad_s,
						      gain_per_s * (fabsf(error_rad) - taper_offset_rad)), error_rad);

		if (error_rad * _rate_rad_s < 0.f) {
			_rate_rad_s = 0.f;
			return _command_rad;
		}

		const float rate_rad_s = fmaxf(_rate_rad_s - max_step_rad_s, fminf(_rate_rad_s + max_step_rad_s, desired_rad_s));
		const float limit_rad_s = fminf(max_rate_rad_s, remaining_deg * rad_per_deg / dt_s);
		_rate_rad_s = fmaxf(-limit_rad_s, fminf(limit_rad_s, rate_rad_s));
		_requested_travel_rad += fabsf(_rate_rad_s) * dt_s;
		_command_rad = matrix::wrap_pi(reference_rad + _rate_rad_s * dt_s);
		return _command_rad;
	}

	static bool valid(const Config &config)
	{
		constexpr float max_offset_m = 1.22f;
		return config.turn_limit_deg >= 0 && config.turn_limit_deg <= 180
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

	static float tiltCosine(const vehicle_attitude_s &attitude)
	{
		const float *q = attitude.q;
		const float norm_squared = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
		constexpr float norm_tolerance = 0.01f;
		return fabsf(norm_squared - 1.f) <= norm_tolerance ?
		       1.f - 2.f * (q[1] * q[1] + q[2] * q[2]) / norm_squared : NAN;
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

	void releaseHeading()
	{
		_quiet_since_us = 0;
		_aligned_since_us = 0;
		_selection_us = 0;
		_command_rad = NAN;
		_rate_rad_s = 0.f;
	}

	uint64_t _last_us{0};
	uint64_t _last_drift_us{0};
	uint64_t _hold_start_us{0};
	uint64_t _aligned_since_us{0};
	uint64_t _quiet_since_us{0};
	uint64_t _selection_us{0};
	float _last_north_m{0.f};
	float _last_east_m{0.f};
	float _target_rad{NAN};
	float _command_rad{NAN};
	float _rate_rad_s{0.f};
	float _requested_travel_rad{0.f};
	uint8_t _resets[7] {};
	Phase _phase{Phase::Approach};
};
