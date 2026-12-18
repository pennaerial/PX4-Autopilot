#pragma once

#include <cmath>

// MC Euler angles in radians. A positive pitch points thrust behind the
// departure direction. Positive forward tilt is the opposite sign.
namespace front_transition
{
constexpr float rad(float degrees) { return degrees * 0.01745329252f; }

struct Demand {
	float roll;
	float pitch;
	float yaw;
};

class Guidance
{
public:
	void start(float roll, float pitch, float yaw, float duration, float offset)
	{
		_entry_roll = roll;
		_fade_start = fmaxf(rad(15.f), -pitch);
		_target = {roll, pitch, yaw};
		_pitch_rate = rad(90.f) / duration;
		_end_pitch = offset - rad(90.f);
		_progress = 0.f;
		_dwell = -1.f;
	}

	Demand update(float measured_pitch, float dt)
	{
		// Preserve entry compensation through upright, then taper smoothly
		// with actual forward rotation. A rebound must not reapply the lean.
		_progress = fmaxf(_progress, fminf(1.f, (-measured_pitch - _fade_start) / (rad(60.f) - _fade_start)));
		_target.roll = _entry_roll * (1.f - _progress * _progress * (3.f - 2.f * _progress));
		_target.pitch = fmaxf(_end_pitch, _target.pitch - _pitch_rate * dt);
		return _target;
	}

	// Call only with new, validated attitude samples and fresh sensor CAS.
	bool ready(float forward_tilt, float nose_error, float bank, float airspeed, float threshold, float dt)
	{
		if (!(forward_tilt >= 1.05f && forward_tilt <= rad(95.f)
		      && fabsf(nose_error) <= rad(12.f) && fabsf(bank) <= rad(12.f)
		      && std::isfinite(airspeed) && threshold > 0.f && airspeed >= threshold
		      && dt > 0.f && dt <= 0.1f)) {
			_dwell = -1.f;
			return false;
		}

		// The first good sample starts the dwell. The preceding interval
		// did not necessarily meet the handover conditions.
		_dwell = _dwell < 0.f ? 0.f : _dwell + dt;
		return _dwell >= 0.2f;
	}

private:
	Demand _target{};
	float _entry_roll{0.f};
	float _fade_start{rad(15.f)};
	float _pitch_rate{0.f};
	float _end_pitch{0.f};
	float _progress{0.f};
	float _dwell{-1.f};
};
} // namespace front_transition
