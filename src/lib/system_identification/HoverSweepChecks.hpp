/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#pragma once

#include <lib/system_identification/HoverSweep.hpp>
#include <uORB/topics/input_rc.h>
#include <uORB/topics/rc_channels.h>

namespace hover_id
{
inline bool fresh(uint64_t stamp, uint64_t now, uint64_t max_age)
{
	return stamp && now >= stamp && now - stamp <= max_age;
}

// A channel is dedicated to this switch. Use the scaled value and mapping
// from the same RC frame. An absent channel can retain an old scaled value.
inline bool dedicatedChannel(const rc_channels_s &rc, int channel, int mode_channel, int failsafe_channel, uint64_t now)
{
	if (channel < 1 || channel > input_rc_s::RC_INPUT_MAX_CHANNELS || rc.channel_count < channel
	    || channel == mode_channel || channel == failsafe_channel || rc.signal_lost
	    || !fresh(rc.timestamp, now, 250000) || rc.input_source == input_rc_s::RC_INPUT_SOURCE_MAVLINK) {
		return false;
	}

#if !defined(CONFIG_ARCH_BOARD_PX4_SITL)
	if (rc.input_source == input_rc_s::RC_INPUT_SOURCE_UNKNOWN) {
		return false;
	}
#endif

	for (const int8_t mapped : rc.function) {
		if (mapped == channel - 1) {
			return false;
		}
	}

	const float value = rc.channels[channel - 1];
	return std::isfinite(value) && fabsf(value) <= 1.f;
}

// Only a new receiver frame can advance the switch. Two observations of
// each endpoint filter single-frame spikes without a fixed dwell timer.
// Mid-travel or skipped frames do not erase a recent definite position.
class SweepSwitch
{
public:
	static constexpr uint64_t freshness_us = 250000;

	void reset() { *this = SweepSwitch{}; }

	bool observe(const rc_channels_s &rc, int channel, uint8_t nav)
	{
		// The caller checks the dedicated mapping and the age of the frame.
		if (channel < 1 || channel > input_rc_s::RC_INPUT_MAX_CHANNELS || channel > rc.channel_count
		    || !rc.timestamp || rc.signal_lost || !(fabsf(rc.channels[channel - 1]) <= 1.f)) {
			reset();
			return false;
		}

		if (!fresh(_last_endpoint, rc.timestamp, freshness_us) || rc.timestamp < _last || _nav != nav
		    || _channel != channel || _source != rc.input_source || _count != rc.channel_count) {
			reset();
		}

		if (_last == rc.timestamp) {
			return false;
		}

		_last = rc.timestamp;
		_nav = nav;
		_channel = channel;
		_source = rc.input_source;
		_count = rc.channel_count;
		const float value = rc.channels[channel - 1];

		if (value < -.5f) {
			_last_endpoint = _last;
			_stage = _stage == Stage::WaitOff ? Stage::FirstOff : Stage::Ready;

		} else if (value > .5f) {
			if (_stage == Stage::FirstOn) {
				reset();
				return true;
			}

			_last_endpoint = _last;
			_stage = _stage == Stage::Ready ? Stage::FirstOn : Stage::WaitOff;
		}

		return false;
	}

	// Both the generator and the attitude loop use the same last known ON
	// frame. A definite OFF cancels immediately. Middle samples cannot
	// refresh ON, even if the receiver continues publishing them.
	static bool held(float value, uint64_t last_on, uint64_t now)
	{
		return value >= -.5f && value <= 1.f && fresh(last_on, now, freshness_us);
	}

private:
	enum class Stage : uint8_t { WaitOff, FirstOff, Ready, FirstOn };
	Stage _stage{Stage::WaitOff};
	uint64_t _last{}, _last_endpoint{};
	int _channel{};
	uint8_t _nav{}, _source{}, _count{};
};

}
