"""Automatic departure alignment with centered sticks and a live JSBSim hover."""
import argparse
import json
import math
from pathlib import Path
import numpy as np
from front_transition_sitl import PitotLink, sim, priv, HZ, GOAL


class AutoLink(PitotLink):
    system_id = 18
    speed = 2.  # Synthetic pitot. Deliberately below handoff speed.


def run(checkout, dest):
    args = sim.parse_args(["--px4", str(checkout), "--output", str(dest), "--method", "C"])
    config = sim.configuration(args)
    config["params"].update(VT_F_TRANS_DUR=6., VT_TRANS_TIMEOUT=17., VT_ARSP_TRANS=19.,
                            ASPD_PRIMARY=1, SYS_HAS_NUM_ASPD=1, FW_USE_AIRSPD=1, WV_EN=1,
                            VT_F_WIND_EN=1, VT_F_YAWR_MAX=15., VT_F_YAW_DWELL=.5, MIS_YAW_ERR=12.)
    dest.mkdir(parents=True, exist_ok=False)
    plane = sim.HoverAircraft("physics", sim.Parameters())
    assert priv.HOST == "127.0.0.1"
    with sim.simulator(checkout, config, dest, link_type=AutoLink, log_profile=27) as link:
        assert link.sock.getpeername()[0] == link.local.getpeername()[0] == priv.HOST
        link.takeoff(plane, GOAL)
        while link.tick - link.armed_tick < 26 * HZ:
            plane.advance(link.u, lambda: link.exchange(plane))
        assert abs(plane.z - GOAL) < .5
        pos = priv.sim_coordinates(200., 200.)
        start = link.tick
        link.command(priv.mav.MAV_CMD_NAV_VTOL_TAKEOFF, 20., 0., 0., math.nan,
                     pos[0] / 1.e7, pos[1] / 1.e7, plane.base + GOAL)
        for i in range(12 * HZ):
            plane.wind_ned = (0., min(i/HZ, 1.), 0.)
            plane.advance(link.u, lambda: link.exchange(plane))
            if abs(plane.euler[1]) > math.radians(25) or abs(plane.z - GOAL) > 3:
                break
        print(link.modes, link.acks, flush=True)
        link.proc.terminate()

    audit(dest, start)


def audit(dest, start):
    log = sim.ULog(str(dest / "sitl.ulg"))
    state = log.get_dataset("vtol_vehicle_status").data
    nav = log.get_dataset("vehicle_local_position").data
    times = nav["timestamp"] * 1e-6 - (1. + start/HZ)
    m = times >= 0
    print("heading", np.degrees(nav["heading"][m][::60]))
    entries = state["timestamp"][state["vehicle_vtol_state"] == 1]
    assert not log.dropouts
    assert log.initial_parameters["WV_EN"] == 1
    assert len(entries) and not state["fixed_wing_system_failure"].any()
    entry = entries[0] * 1e-6 - (1. + start/HZ)
    w = (times <= entry) & (times >= entry - .45)
    h = np.degrees(nav["heading"][w])
    assert len(h) > 10 and np.max(abs(h - 45)) < 12.5
    assert entry > .5 and abs(np.degrees(nav["heading"][m][0]) - 45) > 25
    result = dict(transition_after_s=entry, heading_deg=h[-1],
                  peak_hold_error_m=np.max(np.hypot(nav["x"][m & (times <= entry)], nav["y"][m & (times <= entry)])),
                  dropouts=len(log.dropouts))
    print(result)
    (dest / "checks.json").write_text(json.dumps(result, indent=2, default=float) + "\n")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("px4", type=Path)
    p.add_argument("output", type=Path)
    a = p.parse_args()
    run(a.px4.resolve(), a.output.resolve())
