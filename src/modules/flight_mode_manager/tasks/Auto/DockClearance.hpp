#pragma once

#include <cmath>
#include <cstdint>
#include <matrix/matrix/helper_functions.hpp>

class DockClearance
{
public:
	static constexpr float pad_half_side_m = 1.2192f;
	static constexpr float heading_tolerance_rad = 0.174533f;

	DockClearance(float north_m, float east_m, float pad_bearing_rad) :
		_pad_bearing_rad(pad_bearing_rad)
	{
		const float c = cosf(pad_bearing_rad);
		const float s = sinf(pad_bearing_rad);
		_forward_m = north_m * c + east_m * s;
		_right_m = east_m * c - north_m * s;
	}

	bool fits(float heading_rad) const
	{
		return clearanceM(heading_rad) >= reserve_m;
	}

	float correctionRad(float heading_rad, int32_t maximum_turn_deg) const
	{
		if (maximum_turn_deg <= 0 || maximum_turn_deg > 180 || !(fabsf(heading_rad) <= M_PI_F)
		    || !(hypotf(_forward_m, _right_m) > 0.f)) {
			return NAN;
		}

		constexpr int step_deg = 5;
		constexpr float radians_per_degree = 0.01745329252f;
		const float maximum_turn_rad = maximum_turn_deg * radians_per_degree;
		const float inward_dock_body_heading_rad = atan2f(_right_m, _forward_m) + _pad_bearing_rad;
		const float turn_rad = matrix::wrap_pi(inward_dock_body_heading_rad - heading_rad);
		const float preferred_rad = matrix::wrap_pi(heading_rad + fmaxf(-maximum_turn_rad, fminf(maximum_turn_rad, turn_rad)));
		const float initial_projection_m = outwardProjectionM(heading_rad);

		if (usable(preferred_rad, initial_projection_m)) {
			return preferred_rad;
		}

		if (fits(heading_rad)) {
			return NAN;
		}

		for (int previous_deg = 0; previous_deg < maximum_turn_deg; previous_deg += step_deg) {
			const int next_deg = previous_deg + step_deg;
			const float offset_rad = (next_deg < maximum_turn_deg ? next_deg : maximum_turn_deg) * radians_per_degree;
			const float right_rad = matrix::wrap_pi(heading_rad + offset_rad);
			const float left_rad = matrix::wrap_pi(heading_rad - offset_rad);
			const bool right_first = outwardProjectionM(right_rad) >= outwardProjectionM(left_rad);
			const float first_rad = right_first ? right_rad : left_rad;
			const float second_rad = right_first ? left_rad : right_rad;

			if (usable(first_rad, initial_projection_m)) {
				return first_rad;
			}

			if (usable(second_rad, initial_projection_m)) {
				return second_rad;
			}
		}

		return NAN;
	}

private:
	static constexpr float reserve_m = 0.035f;
	float _pad_bearing_rad;
	float _forward_m;
	float _right_m;

	float outwardProjectionM(float heading_rad) const
	{
		const float relative_rad = heading_rad - _pad_bearing_rad;
		return _forward_m * cosf(relative_rad) + _right_m * sinf(relative_rad);
	}

	float clearanceM(float heading_rad) const
	{
		constexpr float half_chord_m = 0.145f;
		constexpr float half_span_m = 0.425f;
		constexpr float dock_distance_m = 0.28f;
		constexpr float rover_radius_m = 0.10f;
		const float relative_rad = heading_rad - _pad_bearing_rad;
		const float c = cosf(relative_rad);
		const float s = sinf(relative_rad);
		const float aircraft_forward_m = fabsf(_forward_m) + half_chord_m * fabsf(c) + half_span_m * fabsf(s);
		const float aircraft_right_m = fabsf(_right_m) + half_chord_m * fabsf(s) + half_span_m * fabsf(c);
		const float rover_forward_m = fabsf(_forward_m - dock_distance_m * c) + rover_radius_m;
		const float rover_right_m = fabsf(_right_m - dock_distance_m * s) + rover_radius_m;
		return pad_half_side_m - fmaxf(fmaxf(aircraft_forward_m, aircraft_right_m), fmaxf(rover_forward_m, rover_right_m));
	}

	bool usable(float heading_rad, float initial_projection_m) const
	{
		constexpr float angular_sampling_margin_m = 0.002f;
		constexpr float required_m = reserve_m + angular_sampling_margin_m;
		return outwardProjectionM(heading_rad) > initial_projection_m
		       && clearanceM(heading_rad) >= required_m
		       && clearanceM(heading_rad - heading_tolerance_rad) >= required_m
		       && clearanceM(heading_rad + heading_tolerance_rad) >= required_m;
	}
};
