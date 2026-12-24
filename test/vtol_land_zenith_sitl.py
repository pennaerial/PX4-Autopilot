"""Run the existing Zenith SITL plant with wind variations on the synthetic course."""

from pathlib import Path
import argparse
import json
import math
import sys

import numpy as np

from pyulog import ULog


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("controls", type=Path, help="Zenith simulator controls directory")
parser.add_argument("checkout", type=Path, help="PX4 checkout with px4_sitl_default built")
parser.add_argument("plan", type=Path, help="Synthetic Zenith plan with simple VTOL Land")
parser.add_argument("params", type=Path, help="Matching Zenith parameter export")
parser.add_argument("out", type=Path)
parser.add_argument("case", choices=["calm", "headwind", "tailwind", "crosswind", "gust"])
parser.add_argument("option", type=int, choices=(2, 3))
parser.add_argument("--timeout", type=float, default=30)
parser.add_argument("--system-id", type=int, choices=range(1, 11), default=8)
parser.add_argument("--seconds", type=int, default=200)
args = parser.parse_args()

sys.path.insert(0, str(args.controls.resolve()))
import gust_sitl
import zenith_mission as study

checkout = args.checkout.resolve()
out = args.out.resolve()
study.SYSTEM = gust_sitl.SYSTEM = study.MissionLink.system_id = args.system_id
plan = json.loads(args.plan.read_text(encoding="utf-8-sig"))
landing = next(i for i in plan["mission"]["items"] if i["command"] == 85)
landing["params"][0] = args.option
route = out.with_name(out.name + ".plan")
with route.open("x") as stream:
    json.dump(plan, stream)
export = out.with_name(out.name + ".params")
params = [line for line in args.params.read_text(encoding="utf-8-sig").splitlines()
          if not line.startswith("# Git Revision:") and "\tMIS_VT_LND_TOUT\t" not in line]
params.append(f"1\t1\tMIS_VT_LND_TOUT\t{args.timeout}\t9")
with export.open("x") as stream:
    stream.write("\n".join(params) + "\n")

# Run the checked SITL executable directly. No board package is used in this comparison.
binary = checkout / "build/px4_sitl_default/bin/px4"
header = (binary.parents[1] / "src/lib/version/build_git_version.h").read_text()
revision = header.split('PX4_GIT_VERSION_STR "')[1].split('"')[0]
study.firmware = lambda *_args, **_kwargs: (revision, None)
study_controls = study.controls


def configure(values, *args, **kwargs):
    chosen, roles = study_controls(values, *args, **kwargs)
    chosen["MIS_VT_LND_TOUT"] = values["MIS_VT_LND_TOUT"]
    roles["MIS_VT_LND_TOUT"] = "PX4"
    return chosen, roles


study.controls = configure


class WindCase(study.SiteFlight):
    ticks = 0

    def advance(self, inputs, observe):
        # The runner sets a nominal wind vector along the route before every step.
        if args.case in ("crosswind", "gust"):
            north, east, down = self.wind_ned
            factor = 1.0
            if args.case == "gust":
                # Two-second pulses with one second between them.
                phase = (self.ticks / study.HZ) % 3
                factor = math.sin(math.pi * phase / 2) ** 2 if phase < 2 else 0.
            self.wind_ned = np.array([-east, north, down]) * factor
        self.ticks += 1
        return super().advance(inputs, observe)


study.SiteFlight = WindCase
wind = {"calm": 0., "headwind": -1.5, "tailwind": 1.5, "crosswind": 1.5, "gust": 3.}[args.case]
result = study.run(binary, route, export, checkout, out, "tmotor-loaded", wind, args.seconds)
ulog = ULog(str(out / "sitl.ulg"))
sp = ulog.get_dataset("position_setpoint_triplet").data
status = ulog.get_dataset("vehicle_status").data
items = ulog.get_dataset("navigator_mission_item").data
position = ulog.get_dataset("vehicle_global_position").data
velocity = ulog.get_dataset("vehicle_local_position").data
sequences = items["sequence_current"]
landing_items = items["timestamp"][sequences == len(result["mission"]) - 1]
mc = (status["vehicle_type"] == 1) & ~status["in_transition_mode"].astype(bool)
entries = status["timestamp"][mc & (status["timestamp"] >= landing_items[0])] if len(landing_items) else []
land = sp["timestamp"][(sp["current.type"] == 4) & (sp["timestamp"] >= entries[0] - 200_000)] if len(entries) else []
summary = {"scenario": args.case, "option": args.option, "outcome": result["termination"],
           "touchdown_error_m": result["landing_error_m"] if result["termination"] == "ground contact" else None,
           "failsafe": result["failsafe"], "mission_elapsed_s": result["duration_s"],
           "final_error_m": result["landing_error_m"]}
if len(land):
    land = int(land[0])
    entry = int(entries[0])
    landing_altitudes = np.flatnonzero((sequences == len(result["mission"]) - 1)
                                       & (items["nav_cmd"] == 16)
                                       & (items["timestamp"] >= entry - 200000)
                                       & (items["timestamp"] < land))
    lat = np.interp(land, position["timestamp"], position["lat"])
    lon = np.interp(land, position["timestamp"], position["lon"])
    p = landing["params"]
    radius = 111_195 * math.hypot(lat-p[4], (lon-p[5])*math.cos(math.radians(p[4])))
    for i in np.flatnonzero((sp["current.type"] == 4) & (sp["timestamp"] >= land)):
        distance = 111_195 * math.hypot(sp["current.lat"][i]-p[4],
                                      (sp["current.lon"][i]-p[5])*math.cos(math.radians(p[4])))
        assert distance < 0.1
    speed = math.hypot(*(np.interp(land, velocity["timestamp"], velocity[k]) for k in ("vx", "vy")))
    starts = [phase["seconds"] for phase in result["phases"] if phase["phase"] == "Approach and landing"]
    summary.update(mc_to_land_s=(land-entry)/1e6,
                   correction_to_land_s=(land-int(items["timestamp"][landing_altitudes[-1]]))/1e6
                   if len(landing_altitudes) else None,
                   mc_to_touchdown_s=result["duration_s"]-starts[0] if summary["touchdown_error_m"] is not None else None,
                   handoff_error_m=radius, handoff_speed_m_s=speed)
    summary["correction_setpoints"] = []
    for i in landing_altitudes:
        timestamp = items["timestamp"][i]
        latitude = np.interp(timestamp, position["timestamp"], position["lat"])
        longitude = np.interp(timestamp, position["timestamp"], position["lon"])
        summary["correction_setpoints"].append({
            "mc_elapsed_s": (int(timestamp) - entry) / 1e6,
            "target_alt_m": float(items["altitude"][i]),
            "estimated_alt_m": float(np.interp(timestamp, position["timestamp"], position["alt"])),
            "estimated_pad_error_m": 111_195 * math.hypot(
                latitude - p[4], (longitude - p[5]) * math.cos(math.radians(p[4])),
            ),
        })
(out / "metrics.json").write_text(json.dumps(summary, indent=2) + "\n")
print(json.dumps(summary))
