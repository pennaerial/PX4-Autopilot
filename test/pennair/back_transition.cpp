// Standalone host tests and pitch-plane sensitivity screen. No vehicle IO.
// g++ -std=c++17 -O2 -Wall -Wextra -Werror -Isrc test/pennair/back_transition.cpp -o /tmp/bt
#include <lib/rate_control/BackTransition.hpp>
#include <cassert>
#include <cstdio>
#include <deque>

using namespace back_transition;
constexpr Config config{0.2f, rad(45.f), rad(6.f), rad(8.f), 25.f};

void checks()
{
	assert(config.valid());
	Config bad = config;
	bad.timeout = 0.f;
	assert(!bad.valid());
	bad = config;
	bad.trim = NAN;
	assert(!bad.valid());
	assert(!fresh(100, 101, 20) && !fresh(100, 0, 200) && !fresh(100, 79, 20) && fresh(100, 80, 20));
	Guidance g;

	for (int i = 0; i < 100; ++i) {
		auto r = g.update(config, rad(90), 0.f, 5.f, .01f);
		assert(r.budget <= (i + 1) * .005f + 1.e-6f && r.lean == 0.f && !r.captured);
	}

	float last = config.trim;

	for (int i = 90; i >= 0; --i) {
		auto r = g.update(config, rad(i), 0.f, 5.f, .01f);
		assert(r.budget >= 0.f && r.budget <= last && r.lean <= config.lean);

		if (i >= 45) { assert(r.budget == config.trim); }

		if (i <= 3) { assert(r.budget == 0.f); }

		last = r.budget;
	}

	assert(g.update(config, rad(35.f), 0.f, 0.f, .01f).budget == 0.f);
	assert(g.update(config, 0.f, 0.f, -9.f, .01f).lean == 0.f);
	assert(g.update(config, 0.f, 0.f, NAN, .01f).lean == 0.f);
	assert(g.update(config, 0.f, 0.f, 0.f, .01f).captured);

	for (float speed : {0.f, 5.f, 15.f}) {
		for (float q : {65.1f, 87.8f}) {
			Guidance test;
			auto fast = test.update(config, rad(12), rad(q), speed, .01f);
			assert(fast.pitch < -rad(12) && fast.budget == 0.f && !fast.captured);
			assert(!test.update(config, 0.f, rad(q), speed, .01f).captured);
		}
	}

	assert(supplement(.2f,.1f,.15f,.2f,0.f,0.f) > 0.f);
	assert(supplement(.2f,.1f,.15f,.2f,.25f,0.f) == 0.f);
	assert(supplement(.2f,.1f,.15f,.2f,.1f,.05f) == 0.f);
	assert(supplement(.2f,.1f,.15f,-.1f,0.f,0.f) == 0.f);
	assert(supplement(.3f,.2f,.1f,1.f,0.f,0.f) == 0.f);
	assert(supplement(.2f,.1f,.99f,.2f,0.f,0.f) <= .010001f);
	assert(supplement(.2f,.25f,.3f,.2f,0.f,0.f) == 0.f);
	assert(supplement(.2f,.1f,.15f,.2f,0.f,NAN) == 0.f);
}

// Illustrative delayed pitch plant. Gains in rad/s^2 per normalized command.
// Prescribed speed and acceleration are NOT estimates of the actual aircraft.
// Compare on the same plant and observe through the first rebound, without
// switching to a different controller at the handoff threshold.
void screen(bool measured, float authority, float damping, int delay, float speed, float load, bool fast)
{
	constexpr float dt = .005f;
	constexpr float scale = 22.f / 17.f;
	float theta = rad(-85), rate = 0.f, integral = 0.f, dwell = 0.f, peak = theta;
	float error_peak = theta, crossing = NAN, settled = 0.f, capture = NAN;
	int clipped = 0;
	std::deque<float> pending(delay, 0.f);
	Guidance guidance;
	bool pulse = false;

	for (int i = 0; i < 5000; ++i) {
		const float t = i * dt;
		const float v = speed * bound(-theta / rad(85.f), .25f, 1.f);
		const auto demand = guidance.update(config, -theta, rate, v, dt);
		const float target = measured ? demand.pitch : fminf(0.f, rad(-85.f + 9.f * t));
		const float request = 4.f * sinf((target - theta) / 2.f);
		const float ff = .35f * scale * request;
		const float e = request - rate;
		float u = ff + .05f * scale * scale * e;
		if (measured) {
			u += supplement(demand.budget, ff, u, request, rate, 0.f);
		} else {
			dwell = e > 0.f ? fmaxf(0.f,dwell) + dt : e < 0.f ? fminf(0.f,dwell) - dt : 0.f;
			if (fabsf(dwell) >= 1.f || integral != 0.f) {
				integral = bound(integral + .1f * scale * scale * dt * e, -.25f, .25f);
			}
			u += integral;
		}

		clipped += fabsf(u) > 1.f;
		pending.push_back(bound(u,-1.f,1.f));
		rate += dt * (authority * (pending.front() - load * bound(-theta / rad(45.f), 0.f, 1.f)) - damping * rate);
		pending.pop_front();

		if (fast && !pulse && theta >= rad(-15.f)) {
			rate = rad(87.8f);
			pulse = true;
		}
		theta += dt * rate;
		peak = fmaxf(peak, theta);
		error_peak = fmaxf(error_peak, theta - (measured ? demand.lean : 0.f));
		if (theta >= 0.f && !std::isfinite(crossing)) { crossing = rate; }
		settled = demand.captured ? settled + dt : 0.f;
		if (settled >= .2f && !std::isfinite(capture)) { capture = t; }
		if (fabsf(theta) > rad(135.f)) { break; }
	}
	printf("%s,%.1f,%.1f,%.3f,%.1f,%.2f,%d,%d,%.2f,%.2f,%.2f,%.2f,%d\n",
	       measured ? "candidate" : "timed", double(authority), double(damping), double(delay*dt), double(speed),
	       double(load), fast, pulse, double(peak/rad(1)), double(error_peak/rad(1)), double(crossing/rad(1)),
	       double(capture), clipped);
}

int main()
{
	checks();
	puts("law,authority,damping,delay_s,speed,load,fast,pulse,peak_deg,excess_deg,crossing_dps,capture_s,clip_count");
	for (float a : {3.f, 8.f, 16.f})
		for (float d : {0.4f, 2.f})
			for (int lag : {0, 20, 50})
				for (float speed : {0.f, 18.f})
					for (float load : {0.f, .08f})
						for (bool fast : {false, true})
							for (bool measured : {false,true})
								screen(measured,a,d,lag,speed,load,fast);
}
