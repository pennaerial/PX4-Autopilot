#pragma once

#include <cmath>
#include <cstdint>

class HoverIndi
{
public:
	enum Mode : int32_t { Disabled = 0, Shadow = 1, Active = 2 };

	struct Settings {
		int32_t mode;
		float rate_gain_s_inv;
		float effectiveness_rad_s2;
		float lag_ms;
		float delay_ms;

		bool valid() const
		{
			return (mode == Shadow || mode == Active)
			       && rate_gain_s_inv >= .1f && rate_gain_s_inv <= 40.f
			       && effectiveness_rad_s2 >= 10.f && effectiveness_rad_s2 <= 500.f
			       && lag_ms >= 1.f && lag_ms <= 100.f && delay_ms >= 0.f && delay_ms <= 40.f;
		}
	};

	struct Sample {
		uint64_t time_us;
		float rate_error_rad_s;
		float acceleration_rad_s2;
		float unallocated;
		float native_command;
	};

	struct Result {
		float command;
		float candidate;
		float aligned_command;
		float desired_rad_s2;
		float blend;
		bool valid;
	};

	void reset() { _last_sample_us = 0; }

	Result update(const Settings &settings, const Sample &sample, bool eligible)
	{
		const float native = sample.native_command;
		const Result fallback{native, native, native, 0.f, 0.f, false};

		if (!eligible || !settings.valid() || !sample.time_us || !std::isfinite(native)
		    || fabsf(native) > 1.f || !std::isfinite(sample.unallocated)
		    || fabsf(sample.unallocated) > ResidualThreshold
		    || !std::isfinite(sample.rate_error_rad_s) || !std::isfinite(sample.acceleration_rad_s2)) {
			reset();
			return fallback;
		}

		const uint64_t elapsed_us = sample.time_us - _last_sample_us;

		if (!_last_sample_us || !elapsed_us || elapsed_us > MaxGapUs || _mode != settings.mode) {
			_mode = settings.mode;
			_last_sample_us = sample.time_us;
			_previous_command = _transport = _actuator = _aligned = native;
			_blend = 0.f;
			return fallback;
		}

		_last_sample_us = sample.time_us;
		const float dt_s = static_cast<float>(elapsed_us) * 1e-6f;
		const float dt_ms = dt_s * 1000.f;
		_transport = follow(_transport, _previous_command, dt_ms, settings.delay_ms);
		_actuator = follow(_actuator, _transport, dt_ms, settings.lag_ms);
		_aligned = follow(_aligned, _actuator, dt_ms, DerivativeLagMs);

		const float desired_rad_s2 = settings.rate_gain_s_inv * sample.rate_error_rad_s;
		const float increment = (desired_rad_s2 - sample.acceleration_rad_s2) / settings.effectiveness_rad_s2;

		if (!std::isfinite(increment)) {
			reset();
			return fallback;
		}

		const float step = MaxSlewPerSecond * dt_s;
		const float limited = clamp(_aligned + increment, -1.f, 1.f);
		const float candidate = clamp(limited, _previous_command - step, _previous_command + step);

		if (settings.mode == Active) {
			_blend = fminf(1.f, _blend + dt_s / BlendTimeS);
		}

		const float command = _blend > 0.f ? native + _blend * (candidate - native) : native;
		_previous_command = command;
		return {command, candidate, _aligned, desired_rad_s2, _blend, true};
	}

private:
	static constexpr uint64_t MaxGapUs = 20000;
	static constexpr float DerivativeLagMs = 5.3f;
	static constexpr float MaxSlewPerSecond = 12.f;
	static constexpr float BlendTimeS = .25f;
	static constexpr float ResidualThreshold = .001f;

	static float clamp(float value, float lower, float upper)
	{
		return fminf(upper, fmaxf(lower, value));
	}

	static float follow(float state, float input, float dt_ms, float lag_ms)
	{
		return state + dt_ms / (lag_ms + dt_ms) * (input - state);
	}

	uint64_t _last_sample_us{0};
	int32_t _mode{Disabled};
	float _previous_command{0.f};
	float _transport{0.f};
	float _actuator{0.f};
	float _aligned{0.f};
	float _blend{0.f};
};
