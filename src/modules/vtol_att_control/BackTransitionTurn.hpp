#pragma once

#include <float.h>
#include <stdint.h>

#include <matrix/matrix/math.hpp>
#include <mathlib/mathlib.h>

class BackTransitionTurn
{
public:
	using Vector2f = matrix::Vector2f;
	using Vector3f = matrix::Vector3f;
	using Quatf = matrix::Quatf;

	static bool selected(bool turn_enabled, bool path_enabled) { return turn_enabled && !path_enabled; }

	bool active() const { return _active; }

	bool start(const Vector2f &target_ne_m, const Vector2f &position_ne_m, const Vector2f &velocity_ne_m_s,
		   const Quatf &body_to_ned, uint8_t heading_reset, float bank_rate_deg_s)
	{
		*this = {};
		const Vector3f nose_ned = -body_to_ned.dcm_z();
		const Vector2f forward_ne(nose_ned(0), nose_ned(1));
		const Vector2f to_pad_ne_m = target_ne_m - position_ne_m;

		if (!PX4_ISFINITE(bank_rate_deg_s) || bank_rate_deg_s < min_bank_rate_deg_s || bank_rate_deg_s > max_bank_rate_deg_s
		    || !validAttitude(body_to_ned) || !to_pad_ne_m.isAllFinite() || !velocity_ne_m_s.isAllFinite()
		    || forward_ne.norm() < min_entry_horizontal_nose || to_pad_ne_m.norm() < min_range_m
		    || velocity_ne_m_s.norm() < min_speed_m_s
		    || fabsf(angle(forward_ne, to_pad_ne_m)) > max_entry_error_rad
		    || fabsf(angle(velocity_ne_m_s, to_pad_ne_m)) > max_entry_error_rad) {
			return false;
		}

		_target_ne_m = target_ne_m;
		_entry_forward_ne = forward_ne.normalized();
		_heading_reset = heading_reset;
		_bank_rate_rad_s = math::radians(bank_rate_deg_s);
		_active = true;
		return true;
	}

	Quatf update(const Quatf &nominal, const Vector2f &position_ne_m, const Vector2f &velocity_ne_m_s,
		     float dt_s, uint8_t heading_reset)
	{
		if (!_active || heading_reset != _heading_reset || !position_ne_m.isAllFinite() || !velocity_ne_m_s.isAllFinite()
		    || !PX4_ISFINITE(dt_s) || dt_s <= 0.f || dt_s > max_dt_s || !validAttitude(nominal)) {
			_active = false;
			return nominal;
		}

		const Vector2f to_pad_ne_m = _target_ne_m - position_ne_m;
		const float speed_m_s = velocity_ne_m_s.norm();
		const float range_m = to_pad_ne_m.norm();
		const float horizontal_nose = nominal.dcm_z().xy().norm();

		if (range_m < min_range_m || speed_m_s < min_speed_m_s || horizontal_nose < min_horizontal_nose
		    || to_pad_ne_m.dot(velocity_ne_m_s) <= 0.f) {
			_steering_finished = true;
		}

		float bank_target_rad = 0.f;

		if (!_steering_finished) {
			const float speed_weight = (speed_m_s - min_speed_m_s) / speed_fade_m_s;
			const float tilt_weight = (horizontal_nose - min_horizontal_nose) / horizontal_nose_fade;
			const float weight = math::constrain(math::min(speed_weight, tilt_weight), 0.f, 1.f);
			const float bearing_rad = math::constrain(angle(_entry_forward_ne, to_pad_ne_m),
						  -max_heading_rad, max_heading_rad);
			const float course_error_rad = angle(velocity_ne_m_s, to_pad_ne_m);
			bank_target_rad = weight * math::constrain(bank_gain * course_error_rad, -max_bank_rad, max_bank_rad);
			_heading_rad = slew(_heading_rad, bearing_rad, weight * heading_rate_rad_s * dt_s);
		}

		_bank_rad = slew(_bank_rad, bank_target_rad, _bank_rate_rad_s * dt_s);

		if (fabsf(_heading_rad) < FLT_EPSILON && fabsf(_bank_rad) < FLT_EPSILON) {
			return nominal;
		}

		const Quatf turn_ned(matrix::AxisAnglef(Vector3f(0.f, 0.f, 1.f), _heading_rad));
		const Quatf bank_body(matrix::AxisAnglef(Vector3f(0.f, 0.f, -1.f), _bank_rad));
		return (turn_ned * nominal * bank_body).normalized();
	}

private:
	static constexpr float min_bank_rate_deg_s = 1.f;
	static constexpr float max_bank_rate_deg_s = 20.f;
	static constexpr float max_dt_s = 0.05f;
	static constexpr float min_entry_horizontal_nose = 0.5f;
	static constexpr float min_horizontal_nose = 0.35f;
	static constexpr float horizontal_nose_fade = 0.35f;
	static constexpr float speed_fade_m_s = 4.f;
	static constexpr float bank_gain = 0.5f;
	static constexpr float min_range_m = 15.f;
	static constexpr float min_speed_m_s = 6.f;
	static constexpr float max_entry_error_rad = math::radians(60.f);
	static constexpr float max_heading_rad = math::radians(35.f);
	static constexpr float max_bank_rad = math::radians(6.f);
	static constexpr float heading_rate_rad_s = math::radians(5.f);

	static bool validAttitude(const Quatf &body_to_ned)
	{
		constexpr float max_norm_squared_error = 0.02f;
		const float norm_squared = body_to_ned.norm_squared();
		return PX4_ISFINITE(norm_squared) && fabsf(norm_squared - 1.f) <= max_norm_squared_error;
	}

	static float angle(const Vector2f &from, const Vector2f &to)
	{
		return atan2f(from(0) * to(1) - from(1) * to(0), from.dot(to));
	}

	static float slew(float value, float target, float step)
	{
		return value + math::constrain(target - value, -step, step);
	}

	Vector2f _target_ne_m{};
	Vector2f _entry_forward_ne{};
	float _heading_rad{0.f};
	float _bank_rad{0.f};
	float _bank_rate_rad_s{0.f};
	uint8_t _heading_reset{0};
	bool _active{false};
	bool _steering_finished{false};
};
