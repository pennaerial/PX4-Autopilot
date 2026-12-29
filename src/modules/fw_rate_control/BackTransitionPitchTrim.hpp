#pragma once

#include <drivers/drv_hrt.h>
#include <lib/mathlib/mathlib.h>
#include <matrix/math.hpp>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_rates_setpoint.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vtol_vehicle_status.h>

namespace back_transition
{

inline float additivePitchTrim(float trim, float fade_deg, const vehicle_attitude_s &attitude,
			       const vehicle_rates_setpoint_s &rates_sp, const vtol_vehicle_status_s &vtol_status,
			       const vehicle_status_s &status, const vehicle_control_mode_s &mode, hrt_abstime now)
{
	using namespace time_literals;
	constexpr float max_trim = 0.80f;
	constexpr float min_fade_deg = 15.f;
	constexpr float max_fade_deg = 85.f;
	constexpr float max_norm_error = 0.01f;
	constexpr hrt_abstime max_sample_age = 100_ms;
	constexpr hrt_abstime max_commander_age = 1_s;
	constexpr hrt_abstime max_vtol_status_age = 1500_ms;

	const auto is_fresh = [now](hrt_abstime timestamp, hrt_abstime max_age) {
		return timestamp != 0 && timestamp <= now && now - timestamp <= max_age;
	};

	if (!(trim > 0.f && trim <= max_trim && fade_deg >= min_fade_deg && fade_deg <= max_fade_deg)
	    || !is_fresh(status.timestamp, max_commander_age) || !is_fresh(mode.timestamp, max_commander_age)
	    || status.arming_state != vehicle_status_s::ARMING_STATE_ARMED
	    || !mode.flag_armed || !mode.flag_control_attitude_enabled || !mode.flag_control_rates_enabled
	    || status.failsafe || !status.is_vtol_tailsitter || !status.in_transition_mode || status.in_transition_to_fw
	    || vtol_status.vehicle_vtol_state != vtol_vehicle_status_s::VEHICLE_VTOL_STATE_TRANSITION_TO_MC
	    || vtol_status.fixed_wing_system_failure || !is_fresh(vtol_status.timestamp, max_vtol_status_age)
	    || rates_sp.reset_integral || !is_fresh(rates_sp.timestamp, max_sample_age)
	    || !is_fresh(attitude.timestamp_sample, max_sample_age)) {
		return 0.f;
	}

	const matrix::Quatf hover_attitude{attitude.q};
	const float norm_squared = hover_attitude.norm_squared();

	if (!PX4_ISFINITE(norm_squared) || fabsf(sqrtf(norm_squared) - 1.f) > max_norm_error) {
		return 0.f;
	}

	const float sin_remaining = matrix::Dcmf(hover_attitude)(2, 0) / norm_squared;
	const float remaining_rad = asinf(math::constrain(sin_remaining, 0.f, 1.f));
	const float fraction = math::constrain(remaining_rad / math::radians(fade_deg), 0.f, 1.f);
	return trim * fraction * fraction * (3.f - 2.f * fraction);
}

}
