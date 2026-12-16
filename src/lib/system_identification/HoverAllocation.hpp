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

#include <lib/parameters/param.h>
#include <uORB/topics/vehicle_status.h>

namespace hover_id
{
inline bool matches(const char *name, int32_t expected)
{
	const param_t param = param_find(name);
	int32_t value{};
	return param != PARAM_INVALID && param_get(param, &value) == 0 && value == expected;
}

// Called only on a request or parameter update, never in the gyro loop.
inline bool supportedLayout()
{
	return matches("CA_AIRFRAME", 4) && matches("CA_ROTOR_COUNT", 2)
	       && matches("CA_SV_CS_COUNT", 2) && matches("VT_ELEV_MC_LOCK", 0);
}

// The stock MC estimator and gain writer assume motor authority on every axis.
inline bool stockMcAvailable(const vehicle_status_s &vehicle, uint64_t now)
{
	if (!vehicle.timestamp || now < vehicle.timestamp || now - vehicle.timestamp > 1500000
	    || vehicle.vehicle_type == vehicle_status_s::VEHICLE_TYPE_UNSPECIFIED) {
		return false;
	}

	if (!vehicle.is_vtol_tailsitter) {
		return true;
	}

	const param_t count = param_find("CA_ROTOR_COUNT");
	int32_t rotors{};
	return count != PARAM_INVALID && param_get(count, &rotors) == 0 && rotors > 2;
}
}
