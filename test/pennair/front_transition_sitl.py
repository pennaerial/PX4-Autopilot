"""Loopback PX4 SITL regression for the experimental tailsitter front transition.

Run from Advanced Class controls/ with its simulation environment, a local
PX4 checkout built for px4_sitl_default and a new output directory. JSBSim
takes off. Prescribed IMU/GPS and differential pressure then exercise PX4
through a direct transition request, independently of aircraft dynamics.
No mission navigation, real wind, or aircraft recovery is simulated.
"""
import argparse
import json
from math import cos, pi, radians, sin
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path.cwd()))
import excitation_sitl as sim
import vertical_sitl as priv
from simulation.hover_aircraft import body_air
from vertical import G, GOAL, HZ


CASES = ("legacy", "mixed", "low", "lost", "rejected", "heading", "cancel", "no-pitot", "lost-high")


class PitotLink(sim.ExcitationLink):
    speed = 0.

    def send_sensor(self, msg):
        if msg.get_type() == "HIL_SENSOR" and self.speed is not None and self.tick % 6 == 0:
            # Fresh synthetic differential pressure at 40 Hz, Pa to hPa.
            msg.fields_updated |= 1 << 10
            msg.diff_pressure = (.5 * 1.225 * self.speed**2 + .02 * sin(self.tick)) / 100.
        super().send_sensor(msg)


def run(checkout, dest, case):
    args = sim.parse_args(["--px4", str(checkout), "--output", str(dest), "--method", "C"])
    config = sim.configuration(args)
    config["params"].update(VT_F_TRANS_DUR=6., VT_TRANS_TIMEOUT=10., VT_ARSP_TRANS=19.,
                            ASPD_PRIMARY=int(case != "no-pitot"), SYS_HAS_NUM_ASPD=int(case != "no-pitot"),
                            FW_USE_AIRSPD=int(case != "rejected"))
    if case != "legacy":
        config["params"]["VT_F_WIND_EN"] = 1
    dest.mkdir(parents=True, exist_ok=False)
    plane = sim.HoverAircraft("physics", sim.Parameters())
    assert priv.HOST == "127.0.0.1"
    # Separate private PX4 instances let cases run concurrently.
    class CaseLink(PitotLink):
        system_id = 31 + CASES.index(case)
        speed = None if case == "no-pitot" else 0.

    with sim.simulator(checkout, config, dest, link_type=CaseLink, log_profile=27) as link:
        assert link.sock.getpeername()[0] == link.local.getpeername()[0] == priv.HOST
        link.takeoff(plane, GOAL)
        while link.tick - link.armed_tick < 26 * HZ:
            plane.advance(link.u, lambda: link.exchange(plane))
        assert abs(plane.z - GOAL) < .5
        roll0, pitch0, yaw = plane.euler
        old_v = 0.
        for i in range(-3 * HZ, 12 * HZ):
            t = i / HZ
            if i == 0:
                link.command(priv.mav.MAV_CMD_DO_VTOL_TRANSITION, 4, 0, 0, 0, 0, 0, 0)

            if case == "cancel" and i == 2 * HZ:
                link.command(priv.mav.MAV_CMD_DO_VTOL_TRANSITION, 3, 0, 0, 0, 0, 0, 0)

            def ramp(start, duration):
                return .5 - .5 * cos(pi * min(1., max(0., (t - start) / duration)))

            # Settle in a mixed sideways/backward lean before requesting FW.
            # Simulated ground speed passes 19 m/s before indicated speed.
            prep = ramp(-3., 2.)
            roll = roll0 * (1. - prep) + radians(12.) * (prep - ramp(2., 3.))
            pitch = pitch0 * (1. - prep) + radians(10. * prep - 95. * ramp(.2, 6.))
            v = 27. * ramp(.2, 6.)
            link.speed = 2. * prep + 11. * ramp(.2, 5.)
            if case != "low":
                link.speed += 10. * ramp(6., 1.5)
            if (case == "no-pitot" or (case == "lost" and t >= 2.)
                    or (case == "lost-high" and t >= 6.91)):
                link.speed = None
            heading = yaw + (radians(25.) * ramp(2., 2.) if case == "heading" else 0.)
            old_roll, old_pitch, old_heading = plane.euler
            plane.euler = (roll, pitch, heading)
            dp = (pitch - old_pitch) * HZ
            dh = (heading - old_heading) * HZ
            plane.rates = ((roll - old_roll) * HZ - dh*sin(pitch),
                           dp*cos(roll) + dh*cos(pitch)*sin(roll),
                           -dp*sin(roll) + dh*cos(pitch)*cos(roll))
            plane.vel = (v*cos(yaw), v*sin(yaw), 0.)
            plane.north += plane.vel[0] / HZ
            plane.east += plane.vel[1] / HZ
            accel = (v - old_v) * HZ
            plane.acc = body_air((accel*cos(yaw), accel*sin(yaw), -G), plane.euler, (0., 0., 0.))
            old_v = v
            link.exchange(plane)
        link.proc.terminate()
    audit(dest / "sitl.ulg", case)


def angles(topic, key, us):
    w, x, y, z = (topic[f"{key}[{i}]"] for i in range(4))
    pitch = np.arcsin(np.clip(2*(w*y-z*x), -1., 1.))
    roll = np.arctan2(2*(w*x+y*z), 1-2*(x*x+y*y))
    yaw = np.arctan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    return [float(np.interp(us, topic["timestamp"], np.degrees(a))) for a in (roll, pitch, yaw)]


def audit(path, case):
    log = sim.ULog(str(path))
    topics = {x.name: x.data for x in log.data_list if x.multi_id == 0}
    s = topics["vtol_vehicle_status"]
    mode = s["vehicle_vtol_state"]
    idx = np.r_[0, np.flatnonzero(np.diff(mode)) + 1]
    modes = mode[idx].tolist()
    fail = s["fixed_wing_system_failure"].astype(bool)
    success = case in ("mixed", "legacy")
    rejected = case in ("rejected", "no-pitot")
    expected = [3] if rejected else [3, 1, 4 if success else 3]
    assert modes == expected, (modes, expected)
    assert bool(fail.any()) == (not success and case != "cancel")
    assert not log.dropouts
    assert log.initial_parameters["VT_F_WIND_EN"] == int(case != "legacy")
    air = topics["airspeed_validated"]
    assert bool((air["airspeed_source"] == 1).any()) == (case != "no-pitot")
    end = s["timestamp"][fail][0] if rejected else s["timestamp"][idx[-1]]
    result = dict(case=case, prescribed_motion=True, modes=modes, failure=bool(fail.any()))

    # Check continuity of commanded thrust, including the first MC samples
    # after an abort. This is not evidence of actual pitch/altitude recovery.
    thrust = topics["vehicle_thrust_setpoint"]
    dt = (thrust["timestamp"].astype(float) - end) / 1e6
    window = (dt >= 0.) & (dt < .25)
    command = -thrust["xyz[2]"][window]
    assert len(command) >= 5 and dt[window][0] <= .03 and np.all(command > .05)
    result.update(first_thrust=float(command[0]), min_thrust_250ms=float(command.min()),
                  max_thrust_250ms=float(command.max()))
    requests = topics["vehicle_command"]
    request = (requests["command"] == 3000) & (requests["param1"] == 4)
    assert request.any()
    if rejected:
        assert 0. <= float(end) - requests["timestamp"][request][0] < 100000.
    else:
        start = s["timestamp"][idx[1]]
        elapsed = float(end - start) / 1e6
        measured = angles(topics["vehicle_attitude"], "q", start)

        def target(sec):
            return angles(topics["vehicle_attitude_setpoint"], "q_d", float(start) + sec*1e6)

        first = target(.05)
        result.update(transition_s=elapsed, entry_deg=measured, target_50ms_deg=first)
        assert abs(measured[0]-12.) < 1. and abs(measured[1]-10.) < 1.
        if case == "legacy":
            assert abs(first[0]) < 1. and abs(first[1]) < 3.
        else:
            assert np.allclose(first, measured, atol=1.5), (first, measured)
            assert abs(target(1.)[1] - (measured[1]-15.)) < 1.
            assert abs(target(1.)[0] - measured[0]) < 1.
            if elapsed > 5.:
                assert 4. < target(3.)[0] < 11. and abs(target(5.)[0]) < 1.
                result.update(roll_sp_3s_deg=target(3.)[0], roll_sp_5s_deg=target(5.)[0])
        if case in ("lost", "lost-high"):
            # Selector updates alone cannot renew the underlying measurement.
            age = (float(end) - topics["airspeed"]["timestamp_sample"][-1]) / 1e6
            result["last_raw_age_s"] = age
            assert .15 <= age <= .21
        if case == "lost":
            assert 2.0 <= elapsed <= 2.5
        elif case == "cancel":
            assert 1.9 <= elapsed <= 2.2
        else:
            position = topics["vehicle_local_position"]
            speed = np.hypot(position["vx"], position["vy"])
            ground = float(np.interp(end, position["timestamp"], speed))
            assert ground > 25.
            # Horizontal projection of the fixed-wing nose (negative MC Z).
            att = topics["vehicle_attitude"]
            i = np.searchsorted(att["timestamp"], end, side="right") - 1
            w, x, y, z = (att[f"q[{j}]"][i] for j in range(4))
            heading = float(np.degrees(np.arctan2(w*x-y*z, -x*z-w*y)))
            error = (heading - measured[2] + 180.) % 360. - 180.
            assert abs(error - (25. if case == "heading" else 0.)) < 5.
            result.update(ground_speed_m_s=ground, nose_error_deg=error)
            reached = (air["timestamp"] >= start) & (air["calibrated_airspeed_m_s"] >= 19.)
            assert bool(reached.any()) == (case != "low")
            if reached.any():
                result["first_threshold_s"] = float(air["timestamp"][reached][0] - start) / 1e6
            if case == "lost-high":
                assert 6.90 <= elapsed <= 7.25
            elif success:
                delay = elapsed - result["first_threshold_s"]
                assert abs(delay - (.2 if case == "mixed" else 0.)) < .05, delay
            else:
                assert 9.9 <= elapsed <= 10.3
    print(result)
    path.with_name("checks.json").write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("px4", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--case", choices=CASES, default="mixed")
    a = p.parse_args()
    run(a.px4.resolve(), a.output.resolve(), a.case)
