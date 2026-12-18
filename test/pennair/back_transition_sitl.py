"""Private Penn AiR PX4 SITL test. Synthetic sensor trace; no aircraft dynamics after takeoff.

Run from the Advanced Class controls directory with its project venv.
Pass a local PX4 build directory's checkout root and a fresh output directory.
The loopback-only vertical_sitl harness sets up its own PX4 and JSBSim instance.
"""
import argparse
import json
from math import cos, pi, sin
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path.cwd()))
import excitation_sitl as sim
import vertical_sitl as priv
from vertical import GOAL, HZ, G


def run(checkout, dest, enabled, timeout, rejected):
    args = sim.parse_args(["--px4", str(checkout), "--output", str(dest), "--method", "C"])
    config = sim.configuration(args)
    config["params"].update(VT_B_TR_EN=int(enabled), VT_B_TRIM=0.2, VT_B_TR_LEAD=6.,
                            VT_B_LEAN=8., VT_B_FADE=45., VT_B_TRANS_DUR=10.,
                            VT_B_TRANS_TOUT=0. if rejected else (4. if timeout else 25.), VT_B_SPD_WAIT=2., VT_B_HOV_SPD=5.,
                            FW_BTRANS_P_P=.05, FW_BTRANS_P_I=.1, FW_BTRANS_P_IMAX=.25,
                            FW_PR_FF=.35, MC_PITCH_P=2., VT_B_STALL_SCL=1, FW_USE_AIRSPD=0)
    dest.mkdir(parents=True, exist_ok=False)
    plane = sim.HoverAircraft("physics", sim.Parameters())
    assert priv.HOST == "127.0.0.1"
    prepare = priv.prepare

    def explicit_duration(source, run_dir, *ports, **kwargs):
        exe = prepare(source, run_dir, *ports, **kwargs)
        # rc.vtol_defaults overrides an explicit value equal to the compiled default.
        init = run_dir / "etc/init.d-posix/airframes/13200_generic_vtol_tailsitter"
        with init.open("a") as fp:
            fp.write('\nparam set VT_B_TRANS_DUR "$PX4_PARAM_VT_B_TRANS_DUR"\n')
        return exe

    with patch.object(priv, "prepare", explicit_duration), sim.simulator(
            checkout, config, dest, link_type=sim.ExcitationLink, log_profile=25) as link:
        assert link.sock.getpeername()[0] == link.local.getpeername()[0] == priv.HOST
        link.takeoff(plane, GOAL)
        while link.tick - link.armed_tick < 26 * HZ:
            plane.advance(link.u, lambda: link.exchange(plane))
        assert abs(plane.z - GOAL) < .5
        _, _, yaw = plane.euler
        old, speed = 0., 0.
        for i in range(23 * HZ):
            t = i / HZ
            if i in (0, 8 * HZ):
                link.command(priv.mav.MAV_CMD_DO_VTOL_TRANSITION, 4 if i == 0 else 3, 0, 0, 0, 0, 0, 0)
            # Smooth forward rotation, fast pass through vertical, rebound, settle.
            def ramp(start, duration):
                return .5 - .5 * cos(pi * min(1., max(0., (t - start) / duration)))
            pitch = (-85 * ramp(.2, 5.) + 60 * ramp(8.2, 4.) + 39 * ramp(12.2, .85)
                     - 10 * ramp(13.05, 1.4) - 4 * ramp(15., 3.)) * pi / 180.
            v = 18 * ramp(.2, 5.) - 13 * ramp(8.2, 5.) - 5 * ramp(13.2, 5.)
            accel = (v - speed) * HZ
            plane.euler = (0., pitch, yaw)
            plane.rates = (0., (pitch - old) * HZ, 0.)
            plane.vel = (v*cos(yaw), v*sin(yaw), 0.)
            plane.north += plane.vel[0] / HZ
            plane.east += plane.vel[1] / HZ
            plane.acc = (accel*cos(pitch) + G*sin(pitch), 0., accel*sin(pitch) - G*cos(pitch))
            old, speed = pitch, v
            link.exchange(plane)
        link.proc.terminate()
    audit(dest / "sitl.ulg", enabled and not rejected, timeout, rejected)


def audit(path, enabled, timeout, rejected=False):
    log = sim.ULog(str(path))
    topics = {x.name: x.data for x in log.data_list if x.multi_id == 0}
    s = topics["vtol_vehicle_status"]
    mode = s["vehicle_vtol_state"]
    idx = np.r_[0, np.flatnonzero(np.diff(mode)) + 1]
    print("modes", list(zip(mode[idx].tolist(), (s["timestamp"][idx] * 1.e-6).tolist())))
    assert mode[idx].tolist()[-5:] == [3, 1, 4, 2, 3]
    assert not log.dropouts
    result = dict(simulation_only=True, prescribed_motion=True, enabled=enabled,
                  transition_s=float(s["timestamp"][idx[-1]]-s["timestamp"][idx[-2]]) / 1e6)
    assert bool(s["fixed_wing_system_failure"].any()) == timeout
    result["rejected"] = rejected
    # Near-handoff command samples only. The trace doesn't simulate the response.
    for topic, instance, field in [("vehicle_rates_setpoint", 0, "pitch"),
                                   ("vehicle_torque_setpoint", 1, "xyz[1]")]:
        stream = log.get_dataset(topic, instance).data
        delta = stream["timestamp"].astype(float) - s["timestamp"][idx[-1]]
        result[topic] = [float(stream[field][np.argmin(np.abs(delta - offset))])
                         for offset in (-4000, 12000)]
    if enabled:
        data = topics["tailsitter_trim"]
        ok = data["active"].astype(bool) & (data["timestamp_sample"] > 0)
        rem = np.degrees(data["remaining"][ok])
        budget = data["budget"][ok]
        rate = np.degrees(data["pitch_rate"][ok])
        capture = data["captured"][ok].astype(bool)
        applied = topics["tailsitter_trim_applied"]
        extra = applied["extra"]
        assert np.max(budget) > 0 and 0 < np.max(extra) <= np.max(budget)
        assert not np.any(capture[np.abs(rate) > 10.1])
        assert not data["active"][-1]
        if timeout:
            assert not capture.any() and 3.9 <= result["transition_s"] <= 4.2
        else:
            assert np.min(rem) < -5 and capture[-1]
            cross = np.flatnonzero(rem <= 0)[0]
            assert np.all(budget[cross:] == 0)
            after = applied["timestamp_sample"] >= data["timestamp"][ok][cross]
            assert after.any() and np.all(extra[after] == 0)
            start = np.flatnonzero(~capture)[-1] + 1
            assert s["timestamp"][idx[-1]] - data["timestamp"][ok][start] >= 195000
        result.update(peak_budget=float(max(budget)), max_rate_deg_s=float(max(rate)),
                      min_remaining_deg=float(min(rem)), captured=bool(capture[-1]), peak_extra=float(max(extra)))
    else:
        assert "tailsitter_trim" not in topics or not topics["tailsitter_trim"]["active"].any()
    print(result)
    path.with_name("checks.json").write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("px4", type=Path)
    p.add_argument("output", type=Path)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--legacy", action="store_true")
    mode.add_argument("--timeout", action="store_true")
    mode.add_argument("--rejected", action="store_true")
    a = p.parse_args()
    run(a.px4.resolve(), a.output.resolve(), not a.legacy, a.timeout, a.rejected)
