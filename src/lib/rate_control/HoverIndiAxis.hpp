#pragma once

#include "HoverIndi.hpp"
#include "HoverRollGains.hpp"
#include <drivers/drv_hrt.h>
#include <uORB/PublicationMulti.hpp>
#include <uORB/topics/hover_indi_status.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_rates_setpoint.h>

class HoverIndiAxis
{
public:
	enum Axis : uint8_t { Roll = 0, Pitch = 1, Yaw = 2 };

	explicit HoverIndiAxis(Axis axis) : _axis(axis) {}

	void reset() { _controller.reset(); }

	static bool eligible(const vehicle_status_s &status, const vehicle_control_mode_s &mode,
			     const vehicle_rates_setpoint_s &setpoint, bool airborne, uint64_t allocator_us,
			     uint64_t sample_us)
	{
		constexpr uint64_t max_command_age_us = 100000;
		constexpr uint64_t max_sample_age_us = 20000;
		const uint64_t now_us = hrt_absolute_time();
		return HoverRollGains::active(status) && !status.failsafe && mode.flag_armed
		       && mode.flag_control_rates_enabled && mode.flag_control_attitude_enabled
		       && airborne && !setpoint.reset_integral && setpoint.timestamp && allocator_us && sample_us
		       && now_us - setpoint.timestamp <= max_command_age_us
		       && now_us - allocator_us <= max_command_age_us
		       && now_us - sample_us <= max_sample_age_us;
	}

	bool apply(const HoverIndi::Settings &settings, bool enabled, uint64_t sample_us, float error_rad_s,
		   float acceleration_rad_s2, float unallocated, float &command)
	{
		if (settings.mode == HoverIndi::Disabled && !_was_enabled) {
			reset();
			return false;
		}

		const HoverIndi::Sample sample{sample_us, error_rad_s, acceleration_rad_s2, unallocated, command};
		const auto result = _controller.update(settings, sample, enabled);
		hover_indi_status_s status{};
		status.timestamp = hrt_absolute_time();
		status.timestamp_sample = sample_us;
		status.axis = _axis;
		status.mode = static_cast<uint8_t>(settings.mode);
		status.valid = result.valid;
		status.blend = result.blend;
		status.native_command = command;
		status.aligned_command = result.aligned_command;
		status.candidate = result.candidate;
		status.command = result.command;
		status.desired_rad_s2 = result.desired_rad_s2;
		status.measured_rad_s2 = acceleration_rad_s2;
		_status_pub.publish(status);
		_was_enabled = settings.mode != HoverIndi::Disabled;
		command = result.command;
		return result.blend >= 1.f;
	}

private:
	const Axis _axis;
	HoverIndi _controller{};
	bool _was_enabled{false};
	uORB::PublicationMulti<hover_indi_status_s> _status_pub{ORB_ID(hover_indi_status)};
};
