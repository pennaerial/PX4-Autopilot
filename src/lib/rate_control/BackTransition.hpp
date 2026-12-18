#pragma once

#include <cmath>
#include <cstdint>

namespace back_transition
{

// Radians in the vertical plane defined at entry. Remaining is positive before
// upright. A positive body Y rate reduces it. No elapsed-time ramp.
constexpr float rad(float deg) { return deg * 0.01745329252f; }

inline float bound(float x, float lo, float hi) { return fminf(hi, fmaxf(lo, x)); }

inline bool fresh(uint64_t now, uint64_t t, uint64_t max_age)
{
	return t && t <= now && now - t <= max_age;
}

struct Config {
	float trim;   // normalized surface pitch feedforward budget
	float fade;   // remaining angle at start of fade
	float lead;   // maximum pitch-up lead, with additional lag for braking
	float lean;   // maximum deliberate tilt into the braking direction
	float timeout;

	bool valid() const
	{
		return trim >= 0.f && trim <= 0.3f && fade >= rad(15.f) && fade <= rad(85.f)
		       && lead >= rad(1.f) && lead <= rad(12.f) && lean >= 0.f && lean <= rad(12.f)
		       && timeout >= 1.f && timeout <= 40.f;
	}
};

struct Demand {
	float pitch; // hover-frame target, zero upright
	float lean;
	float budget;
	bool captured;
};

class Guidance
{
public:
	Demand update(const Config &cfg, float remaining, float rate, float along_speed, float dt)
	{
		// Only a forward velocity along the entry direction justifies braking lean.
		// Never use unsigned speed: a tail-first drift would accelerate further.
		const float near = bound(1.f - fmaxf(remaining, 0.f) / rad(25.f), 0.f, 1.f);
		const float desired = cfg.lean * near * bound((along_speed - 0.5f) / 4.5f, 0.f, 1.f);
		const float step = rad(10.f) * bound(dt, 0.f, 0.05f);
		_lean = along_speed > 0.f ? _lean + bound(desired - _lean, -step, step) : 0.f;

		// Predict the angular travel before a correction takes effect. When
		// closing too fast the requested lead reverses BEFORE crossing upright.
		const float closing = fmaxf(rate, 0.f);
		const float predicted = remaining - closing * 0.4f;
		// Use extra opposing authority at high closing rates, then blend it out.
		const float brake = bound((closing - rad(15.f)) * 0.4f, 0.f, rad(24.f) - cfg.lead);
		const float lead = bound(0.4f * (remaining + _lean) - rate * 0.15f - brake, -cfg.lead - brake, cfg.lead);
		const float pitch = -remaining + lead;

		// Fade on measured angle, never on the braking lean target. Latch
		// capture so measurement noise or a rebound cannot reapply trim.
		_crossed |= remaining <= 0.f;
		const float envelope = _crossed ? 0.f : cfg.trim * bound((predicted - rad(3.f)) / (cfg.fade - rad(3.f)), 0.f, 1.f);
		// Limit growth, but never delay braking to satisfy a slew limit.
		_budget = fminf(envelope, _budget + 0.5f * bound(dt, 0.f, 0.05f));
		const bool captured = fabsf(remaining + _lean) <= rad(3.f) && fabsf(rate) <= rad(10.f);
		return {pitch, _lean, _budget, captured};
	}

private:
	float _lean{0.f};
	float _budget{0.f};
	bool _crossed{false};
};

// The existing FW rate feedforward already supplies part of the requested
// effort. Add only a shortfall with a nonnegative net residual and rate error.
inline float supplement(float budget, float feedforward, float command, float requested, float rate, float unallocated)
{
	if (!(budget > 0.f && budget <= 0.3f && feedforward >= 0.f && command >= feedforward && command < 1.f
	      && requested > 0.f && rate < requested && unallocated <= 0.f)
	    || !std::isfinite(rate) || !std::isfinite(requested) || !std::isfinite(unallocated)) {
		return 0.f;
	}

	const float margin = bound((requested - rate) / requested, 0.f, 1.f);
	return fminf(1.f - command, fmaxf(budget - feedforward, 0.f) * margin);
}

} // namespace back_transition
