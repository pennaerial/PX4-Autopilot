// Standalone regression of the production guidance. Compile from the PX4 root.
#include "src/lib/rate_control/FrontTransition.hpp"
#include <cassert>
#include <initializer_list>

using namespace front_transition;

static bool close(float a, float b)
{
	return fabsf(a - b) < 1.e-5f;
}

int main()
{
	for (float side : {-1.f, 1.f}) {
		Guidance g;
		g.start(side * rad(12.f), rad(15.f), rad(177.f), 6.f, rad(10.f));
		auto demand = g.update(rad(15.f), 0.f);
		assert(close(demand.roll, side * rad(12.f)) && close(demand.pitch, rad(15.f)));

		for (int i = 1; i <= 100; ++i) {
			demand = g.update(demand.pitch, 0.01f);
			assert(close(demand.roll, side * rad(12.f)));
			assert(close(demand.yaw, rad(177.f)));
		}

		assert(close(demand.pitch, 0.f));
		assert(close(g.update(rad(-15.f), 0.01f).roll, side * rad(12.f)));
		assert(close(g.update(rad(-37.5f), 0.01f).roll, side * rad(6.f)));
		assert(close(g.update(rad(-60.f), 0.01f).roll, 0.f));
		assert(close(g.update(rad(-40.f), 0.01f).roll, 0.f));

		for (int i = 0; i < 800; ++i) {
			demand = g.update(demand.pitch, 0.01f);
		}

		assert(close(demand.pitch, rad(-80.f)));
		auto good = [&]() { return g.ready(rad(65.f), 0.f, 0.f, 19.f, 19.f, 0.05f); };

		for (int i = 0; i < 4; ++i) { assert(!good()); }

		assert(!g.ready(rad(65.f), 0.f, 0.f, 18.99f, 19.f, 0.05f));

		for (int i = 0; i < 4; ++i) { assert(!good()); }

		assert(good());
		assert(!g.ready(rad(65.f), 0.f, 0.f, NAN, 19.f, 0.05f));
		assert(!g.ready(rad(65.f), rad(13.f), 0.f, 20.f, 19.f, 0.05f));
		assert(!g.ready(rad(65.f), 0.f, rad(-13.f), 20.f, 19.f, 0.05f));
		assert(!g.ready(rad(59.f), 0.f, 0.f, 20.f, 19.f, 0.05f));
		assert(!g.ready(rad(96.f), 0.f, 0.f, 20.f, 19.f, 0.05f));
		assert(!g.ready(rad(65.f), 0.f, 0.f, 20.f, 19.f, 0.11f));
		g.start(0.f, rad(-20.f), 0.f, 6.f, 0.f);
		assert(!good());
		assert(close(g.update(rad(-20.f), 0.01f).pitch, rad(-20.15f)));
		g.start(side * rad(20.f), rad(-28.f), 0.f, 6.f, 0.f);
		assert(close(g.update(rad(-28.f), 0.f).roll, side * rad(20.f)));
		assert(close(g.update(rad(-44.f), 0.01f).roll, side * rad(10.f)));
	}
}
