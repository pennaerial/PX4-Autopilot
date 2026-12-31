#pragma once

#include <cmath>
#include <cstdint>
#include <uORB/topics/estimator_aid_source2d.h>
#include <uORB/topics/estimator_selector_status.h>
#include <uORB/topics/estimator_status_flags.h>
#include <uORB/topics/sensor_gps.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>

class LowAltitudeSettling
{
public:
	struct Config {
		float brake_height_m;
		float radius_m;
		float speed_m_s;
		float tilt_deg;
		float stable_s;
		float timeout_s;
	};

	static bool permitted(const vehicle_status_s &status)
	{
		return status.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION
		       && status.arming_state == vehicle_status_s::ARMING_STATE_ARMED && !status.failsafe
		       && status.is_vtol_tailsitter && !status.in_transition_mode
		       && status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	}

	static bool validSelector(uint64_t now_us, const estimator_selector_status_s &selector)
	{
		return fresh(now_us, selector.timestamp, estimator_max_age_us)
		       && selector.primary_instance < selector.instances_available
		       && selector.primary_instance < sizeof(selector.healthy) / sizeof(selector.healthy[0])
		       && selector.healthy[selector.primary_instance];
	}

	static bool fixedRtk(uint64_t now_us, const sensor_gps_s &gps, const estimator_status_flags_s &flags,
			     const estimator_aid_source2d_s &gnss_pos, uint8_t primary_instance)
	{
		constexpr uint64_t gps_max_age_us = 500000;
		constexpr uint64_t fusion_max_age_us = 750000;
		return fresh(now_us, gps.timestamp, gps_max_age_us)
		       && (!gps.timestamp_sample || fresh(now_us, gps.timestamp_sample, gps_max_age_us))
		       && gps.device_id != 0 && gps.fix_type == sensor_gps_s::FIX_TYPE_RTK_FIXED && gps.vel_ned_valid
		       && !gps.system_error && gps.jamming_state != sensor_gps_s::JAMMING_STATE_DETECTED
		       && gps.spoofing_state != sensor_gps_s::SPOOFING_STATE_DETECTED
		       && fresh(now_us, flags.timestamp, estimator_max_age_us) && flags.cs_gnss_pos
		       && !flags.cs_gnss_fault && !flags.cs_inertial_dead_reckoning
		       && !flags.cs_wind_dead_reckoning && !flags.cs_constant_pos && !flags.cs_valid_fake_pos
		       && gnss_pos.estimator_instance == primary_instance
		       && fresh(now_us, gnss_pos.timestamp, fusion_max_age_us)
		       && fresh(now_us, gnss_pos.time_last_fuse, fusion_max_age_us)
		       && gnss_pos.time_last_fuse <= gnss_pos.timestamp;
	}

	void reset() { *this = LowAltitudeSettling{}; }
	void inhibit()
	{
		_phase = Phase::Final;
		_stable_since_us = 0;
	}

	bool finished() const { return _phase == Phase::Final; }

	bool shouldPause(uint64_t now_us, const Config &config, const vehicle_local_position_s &local,
			 const vehicle_attitude_s &attitude, float error_m, float height_m, bool rtk_available)
	{
		constexpr uint64_t max_gap_us = 250000;
		constexpr float minimum_height_m = 0.60f;
		const float tilt_cos = tiltCosine(attitude);
		const float speed_m_s = hypotf(local.vx, local.vy);

		if (finished() || !rtk_available || !valid(config) || !fresh(now_us, local.timestamp_sample, max_gap_us)
		    || !fresh(now_us, attitude.timestamp_sample, max_gap_us) || !local.xy_valid || !local.z_valid
		    || !local.v_xy_valid || !local.v_z_valid || !local.xy_global || !local.z_global || local.dead_reckoning
		    || !std::isfinite(tilt_cos) || !std::isfinite(speed_m_s) || !std::isfinite(local.vz)
		    || !std::isfinite(error_m) || error_m < 0.f || !std::isfinite(height_m) || height_m < minimum_height_m
		    || (!_last_us && height_m <= config.brake_height_m)
		    || (_last_us && (now_us <= _last_us || now_us - _last_us > max_gap_us))
		    || estimatorReset(local, attitude)) {
			inhibit();
			return false;
		}

		_last_us = now_us;
		constexpr float rad_per_deg = 0.01745329252f;
		const bool stable = error_m <= config.radius_m && speed_m_s <= config.speed_m_s
				    && tilt_cos >= cosf(config.tilt_deg * rad_per_deg);

		if (!stable) {
			_stable_since_us = 0;

		} else if (!_stable_since_us) {
			_stable_since_us = now_us;
		}

		if (_phase == Phase::Approach) {
			if (height_m > config.brake_height_m) {
				return false;
			}

			_phase = Phase::Pause;
			_pause_start_us = now_us;
			_pause_limit_us = durationUs(config.timeout_s);
		}

		if (now_us - _pause_start_us >= _pause_limit_us
		    || (_stable_since_us && now_us - _stable_since_us >= durationUs(config.stable_s))) {
			inhibit();
			return false;
		}

		return true;
	}

private:
	enum class Phase { Approach, Pause, Final };
	static constexpr uint64_t estimator_max_age_us = 2000000;

	static bool fresh(uint64_t now_us, uint64_t sample_us, uint64_t max_age_us)
	{
		return sample_us && sample_us <= now_us && now_us - sample_us <= max_age_us;
	}

	static uint64_t durationUs(float seconds)
	{
		constexpr float us_per_second = 1e6f;
		return static_cast<uint64_t>(roundf(seconds * us_per_second));
	}

	static bool valid(const Config &config)
	{
		return config.brake_height_m >= 0.8f && config.brake_height_m <= 5.f
		       && config.radius_m >= 0.f && config.radius_m <= 1.2192f
		       && config.speed_m_s >= 0.01f && config.speed_m_s <= 2.f
		       && config.tilt_deg >= 0.f && config.tilt_deg <= 45.f
		       && config.stable_s >= 0.f && config.stable_s <= 10.f
		       && config.timeout_s > 0.f && config.timeout_s <= 30.f;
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
		const uint8_t current[] {local.xy_reset_counter, local.z_reset_counter, local.vxy_reset_counter,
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

	Phase _phase{Phase::Approach};
	uint64_t _last_us{0};
	uint64_t _stable_since_us{0};
	uint64_t _pause_start_us{0};
	uint64_t _pause_limit_us{0};
	uint8_t _resets[7] {};
};
