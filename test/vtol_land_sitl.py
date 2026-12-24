"""Run a landing case on the PX4 standard VTOL SIH model and report ULog metrics."""

import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import time
from functools import partial

import numpy as np
from pymavlink.dialects.v20 import common
from pymavlink import mavutil
from pyulog import ULog


def distance(lat, lon, target):
    north = (lat - target[0]) * 111_195
    east = (lon - target[1]) * 111_195 * math.cos(math.radians(target[0]))
    return math.hypot(north, east)


def read_metrics(log_path, target, starts_in_mc, parameters=()):
    log = ULog(str(log_path))
    for param in parameters:
        name, expected = param.split("=", 1)
        actual = log.initial_parameters[name]
        if not math.isclose(actual, float(expected), rel_tol=1e-6, abs_tol=1e-8):
            raise ValueError(f"{name} logged {actual}, expected {expected}")
    status = log.get_dataset("vehicle_status").data
    triplet = log.get_dataset("position_setpoint_triplet").data
    landed = log.get_dataset("vehicle_land_detected").data
    local = log.get_dataset("vehicle_local_position").data
    global_pos = log.get_dataset("vehicle_global_position").data
    truth = next(
        (item.data for item in log.data_list if item.name == "vehicle_global_position_groundtruth"), global_pos,
    )
    item = log.get_dataset("navigator_mission_item").data
    incomplete = {
        "outcome": "No LAND handoff",
        "final_navigation_state": int(status["nav_state"][-1]),
        "final_error_m": distance(truth["lat"][-1], truth["lon"][-1], target),
        "failsafe": bool(np.any(status["failsafe"])),
    }
    landing_seq = 1 if starts_in_mc else 3
    landing_items = item["timestamp"][item["sequence_current"] == landing_seq]
    if not len(landing_items):
        return {**incomplete, "mission_elapsed_s": (log.last_timestamp - log.start_timestamp) / 1e6}
    if starts_in_mc:
        entry = int(landing_items[0])
    else:
        mc = (status["vehicle_type"] == 1) & ~status["in_transition_mode"].astype(bool)
        entries = status["timestamp"][mc & (status["timestamp"] >= landing_items[0])]
        if not len(entries):
            return {**incomplete, "mission_elapsed_s": (log.last_timestamp - log.start_timestamp) / 1e6}
        entry = int(entries[0])
    land_indices = np.flatnonzero(
        (triplet["current.type"] == 4) & (triplet["timestamp"] >= entry - 200_000)
    )
    if not len(land_indices):
        return {**incomplete, "mc_elapsed_s": (log.last_timestamp - entry) / 1e6}
    land_index = land_indices[0]
    assert all(distance(triplet["current.lat"][i], triplet["current.lon"][i], target) < 0.1
               for i in land_indices)
    land = int(triplet["timestamp"][land_index])
    correction = np.flatnonzero((item["sequence_current"] == landing_seq)
                                & (item["nav_cmd"] == 16)
                                & (item["timestamp"] >= entry - 200_000)
                                & (item["timestamp"] < land))
    touch_candidates = landed["timestamp"][(landed["timestamp"] > land) & landed["landed"].astype(bool)]
    touch = int(touch_candidates[0]) if len(touch_candidates) else None

    def interpolate(at, topic, key):
        return np.interp(at, topic["timestamp"], topic[key])

    def error(at, topic):
        return distance(interpolate(at, topic, "lat"), interpolate(at, topic, "lon"), target)

    speed = math.hypot(interpolate(land, local, "vx"), interpolate(land, local, "vy"))
    result = {
        "outcome": "Touchdown" if touch else "LAND without touchdown",
        "mc_to_land_s": (land - entry) / 1e6,
        "mc_to_touchdown_s": (touch - entry) / 1e6 if touch else None,
        "correction_to_land_s": (land - int(item["timestamp"][correction[-1]])) / 1e6 if len(correction) else 0.,
        "correction_target_alt_m": float(item["altitude"][correction[-1]]) if len(correction) else None,
        "correction_setpoints": [
            {"mc_elapsed_s": (int(item["timestamp"][i]) - entry) / 1e6,
             "target_alt_m": float(item["altitude"][i]),
             "estimated_alt_m": interpolate(item["timestamp"][i], global_pos, "alt"),
             "estimated_pad_error_m": error(item["timestamp"][i], global_pos)}
            for i in correction
        ],
        "handoff_error_m": error(land, global_pos),
        "handoff_speed_m_s": speed,
        "touchdown_error_m": error(touch, truth) if touch else None,
        "touchdown_position_source": "estimate" if truth is global_pos else "ground truth",
        "entry_alt_m": interpolate(entry, global_pos, "alt"),
        "land_alt_m": interpolate(land, global_pos, "alt"),
        "failsafe": bool(np.any(status["failsafe"])),
    }
    if not touch:
        result.update(incomplete, outcome="LAND without touchdown", mc_elapsed_s=(log.last_timestamp - entry) / 1e6)
    battery = next((item.data for item in log.data_list if item.name == "battery_status"), None)
    if touch and battery is not None:
        during = (battery["timestamp"] >= entry) & (battery["timestamp"] <= touch)
        ts = battery["timestamp"][during]
        amps = battery["current_a"][during]
        volts = battery["voltage_v"][during]
        if len(ts) > 1 and np.all(amps > 0) and np.all(volts > 0):
            power = amps * volts
            result["reported_energy_Wh"] = float(np.sum(np.diff(ts) * (power[1:] + power[:-1]) / 7.2e9))
    return result


def fly(args):
    os.environ["MAVLINK20"] = "1"
    mavutil.set_dialect("common")
    inst = args.instance
    conn = mavutil.mavlink_connection(f"udpin:127.0.0.1:{14540 + inst}", source_system=250)
    mav = conn.mav
    send = partial(mav.command_long_send, inst + 1, 1)
    heartbeat = partial(mav.heartbeat_send, common.MAV_TYPE_GCS, common.MAV_AUTOPILOT_INVALID, 0, 0, 0)

    def receive(kinds, accept=lambda _: True, timeout=12):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            heartbeat()
            packet = conn.recv_match(type=kinds, blocking=True, timeout=0.3)
            if packet and accept(packet):
                return packet
        raise TimeoutError(f"No matching {kinds}")

    def command(cmd, *parameters):
        send(cmd, 0, *parameters, *([0] * (7 - len(parameters))))
        ack = receive("COMMAND_ACK", lambda m: m.command == cmd)
        if ack.result != common.MAV_RESULT_ACCEPTED:
            raise RuntimeError(f"Command {cmd} rejected: {ack}")

    env = {key: val for key, val in os.environ.items() if not key.startswith("PX4_")}
    env.update(
        PX4_SYS_AUTOSTART="10043", PX4_SIM_MODEL="sihsim_standard_vtol", PX4_SIMULATOR="sihsim",
        PX4_SIM_SPEED_FACTOR=str(args.speed), PX4_HOME_LAT="47.397742", PX4_HOME_LON="8.545594",
        PX4_HOME_ALT="488", PX4_PARAM_SDLOG_PROFILE="1", PX4_PARAM_COM_DISARM_LAND="1",
    )
    for param in args.param:
        name, value = param.split("=", 1)
        env["PX4_PARAM_" + name] = value
    args.out.mkdir(parents=True)
    with (args.out / "sitl.log").open("w") as output:
        proc = subprocess.Popen(
            [str(args.binary), "-d", "-i", str(inst), "-w", str(args.out), str(args.romfs)],
            cwd=args.out, env=env, stdout=output, stderr=subprocess.STDOUT,
        )
        try:
            receive("HEARTBEAT")
            home = receive("GLOBAL_POSITION_INT", lambda p: p.lat != 0)
            fixed_wing = args.entry == "transition"
            offsets = [(0, 36), (120, 36), (320, 36), (650, 0)] if fixed_wing else [
                (0, args.height), (args.offset, 0),
            ]
            points = [(round(home.lat + north / 111_195 * 1e7), home.lon) for north, _ in offsets]
            commands = [84, 16, 16, 85] if fixed_wing else [22, 85]
            target = tuple(v / 1e7 for v in points[-1])
            mission = list(zip(commands, points, [alt for _, alt in offsets]))
            mav.mission_count_send(inst + 1, 1, len(mission), 0)
            for _ in mission:
                req = receive("MISSION_REQUEST_INT")
                cmd, (lat, lon), alt = mission[req.seq]
                mav.mission_item_int_send(inst + 1, 1, req.seq, 6, cmd, 0, 1,
                                          args.option if cmd == 85 else 0, 0, 0, math.nan, lat, lon, alt, 0)
            ack = receive("MISSION_ACK")
            if ack.type != 0:
                raise RuntimeError(f"Mission upload rejected: {ack}")
            mav.mission_request_list_send(inst + 1, 1, 0)
            assert receive("MISSION_COUNT").count == len(mission)
            for seq in range(len(mission)):
                mav.mission_request_int_send(inst + 1, 1, seq, 0)
                readback = receive("MISSION_ITEM_INT", lambda m: m.seq == seq)
            assert readback.command == 85 and readback.param1 == (0 if args.option == 1 else args.option)
            mav.mission_ack_send(inst + 1, 1, 0, 0)
            receive("SYS_STATUS", lambda m: bool(m.onboard_control_sensors_health & common.MAV_SYS_STATUS_PREARM_CHECK))
            command(common.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            command(common.MAV_CMD_DO_SET_MODE, 1, 4, 4)
            if args.hold:
                receive("MISSION_CURRENT", lambda m: m.seq == len(mission) - 1, timeout=65)
                receive("EXTENDED_SYS_STATE", lambda m: m.vtol_state == common.MAV_VTOL_STATE_MC)
                command(common.MAV_CMD_DO_SET_MODE, 1, 4, 3)
                time.sleep(3 / args.speed)
                command(common.MAV_CMD_DO_SET_MODE, 1, 4, 4)
            receive("HEARTBEAT", lambda m: bool(m.base_mode & common.MAV_MODE_FLAG_SAFETY_ARMED))
            try:
                receive("HEARTBEAT", lambda m: not m.base_mode & common.MAV_MODE_FLAG_SAFETY_ARMED, timeout=70)
            except TimeoutError:
                pass  # Include incomplete runs in the results.
        finally:
            proc.terminate()
            proc.wait(timeout=10)
    log_path = sorted(args.out.rglob("*.ulg"))[-1]
    result = read_metrics(log_path, target, not fixed_wing, args.param)
    (args.out / "result.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=lambda p: Path(p).resolve())
    parser.add_argument("romfs", type=lambda p: Path(p).resolve())
    parser.add_argument("out", type=lambda p: Path(p).resolve())
    parser.add_argument("--instance", type=int, choices=range(10), default=0)
    parser.add_argument("--option", type=int, choices=(0, 1, 2, 3), required=True)
    parser.add_argument("--entry", choices=("transition", "mc"), default="transition")
    parser.add_argument("--offset", type=float, default=25)
    parser.add_argument("--height", type=float, default=15)
    parser.add_argument("--speed", type=int, default=4)
    parser.add_argument("--hold", action="store_true")
    parser.add_argument("--param", action="append", default=[])
    fly(parser.parse_args())
