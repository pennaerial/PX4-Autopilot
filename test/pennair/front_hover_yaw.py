"""Isolated SITL Position mode yaw comparison. Run from Advanced Class controls/."""
import argparse
import json
import math
from pathlib import Path
import sys
from unittest.mock import patch

sys.path.insert(0, str(Path.cwd()))
import excitation_sitl as sim
import vertical_sitl as priv
from vertical import GOAL, HZ


class YawLink(sim.ExcitationLink):
    system_id = 16


def run(px4, out, enabled, speed):
    args = sim.parse_args(["--px4", str(px4), "--output", str(out), "--method", "C"])
    cfg = sim.configuration(args)
    cfg["params"].update(WV_EN=enabled, WV_GAIN=1., WV_ROLL_MIN=1., WV_YRATE_MAX=30.,
                         MPC_POS_MODE=4, SDLOG_PROFILE=27)
    out.mkdir(parents=True, exist_ok=False)
    plane = sim.HoverAircraft("physics", sim.Parameters())
    assert priv.HOST == "127.0.0.1"
    prepare = priv.prepare

    def select_wv(checkout, run, *args, **kwargs):
        # Reapply zero after rc.vtol_defaults, in the private simulator only.
        exe = prepare(checkout, run, *args, **kwargs)
        airframe = run / "etc/init.d-posix/airframes/13200_generic_vtol_tailsitter"
        with airframe.open("a") as f:
            f.write(f"\nparam set WV_EN {enabled}\n")
        return exe

    with (patch.object(priv, "prepare", select_wv),
          sim.simulator(px4, cfg, out, link_type=YawLink, log_profile=27) as link):
        assert link.sock.getpeername()[0] == link.local.getpeername()[0] == priv.HOST
        link.takeoff(plane, GOAL)

        def advance():
            plane.advance(link.u, lambda: link.exchange(plane))

        while link.tick - link.armed_tick < 26 * HZ:
            advance()
        assert abs(plane.z - GOAL) < .5
        link.command(priv.mav.MAV_CMD_DO_SET_MODE, 1, 3, 0, 0, 0, 0, 0)
        for _ in range(4 * HZ):
            advance()
        assert link.modes[-1][1:] == [3, 0], link.modes
        yaw, n, e, z = plane.euler[2], plane.north, plane.east, plane.z
        samples = []
        for i in range(15 * HZ):
            # Wind from left to right in the initial heading frame.
            v = speed * min(1., i / (2 * HZ))
            plane.wind_ned = (-math.sin(yaw) * v, math.cos(yaw) * v, 0.)
            advance()
            assert link.modes[-1][1:] == [3, 0] and link.armed and link.locked
            samples.append([math.degrees(math.remainder(plane.euler[2] - yaw, 2 * math.pi)),
                            math.hypot(plane.north - n, plane.east - e), abs(plane.z - z),
                            math.degrees(math.acos(math.cos(plane.euler[0]) * math.cos(plane.euler[1]))),
                            max(abs(x) for x in link.u[2:])])
            if samples[-1][3] > 45 or samples[-1][2] > 3:
                break
        link.proc.terminate()
    log = sim.ULog(str(out / "sitl.ulg"))
    assert log.initial_parameters["WV_EN"] == enabled
    assert log.initial_parameters["SDLOG_PROFILE"] == 27

    def window(topic, key):
        data = log.get_dataset(topic).data
        times = data["timestamp"] * 1e-6
        return data[key][times > times[-1] - len(samples) / HZ]

    assert all(window("manual_control_setpoint", "valid"))
    assert max(abs(window("manual_control_setpoint", "yaw"))) == 0.
    assert all(window("vehicle_status", "nav_state") == 2)
    target = window("trajectory_setpoint", "yaw")
    if enabled:
        assert all(math.isnan(value) for value in target)
    else:
        assert all(math.isfinite(value) for value in target)
        assert max(abs(target - target[0])) < math.radians(.1)
    peaks = [max(map(abs, col)) for col in zip(*samples)]
    result = dict(WV_EN=enabled, wind_m_s=speed, duration_s=len(samples) / HZ,
                  fixed_target_deg=None if enabled else math.degrees(target[0]),
                  peak_heading_change_deg=peaks[0], end_heading_change_deg=samples[-1][0],
                  peak_horizontal_error_m=peaks[1], peak_altitude_change_m=peaks[2],
                  peak_tilt_deg=peaks[3], peak_surface_request=peaks[4],
                  dropouts=len(log.dropouts), modes=link.modes)
    (out / "checks.json").write_text(json.dumps(result, indent=2) + "\n")
    print(result, flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("px4", type=Path)
    p.add_argument("out", type=Path)
    p.add_argument("--speed", type=float, default=3.)
    a = p.parse_args()
    for wv in [0, 1]:
        run(a.px4.resolve(), a.out.resolve() / f"wv-{wv}", wv, a.speed)
