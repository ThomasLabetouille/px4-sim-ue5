#!/usr/bin/env python3
"""Drives PX4 through a test flight over MAVLink and records what happened.

The truth comes from the host's CSV log; this script only commands PX4 and timestamps the phases,
in PX4 time (lockstep: PX4 time = simulation time + 1 s, see Px4Bridge::kTimeOffsetUs).

  quad:  arm, take off to 5 m, hold 60 s, 4-waypoint mission (20 m square), return and land
  plane: arm, take off, 4-waypoint mission (400 m square), return and loiter above home

With --scenario FILE (Config/scenarios/*.json), faults are injected into the simulator at times
relative to the phases above, through the host's command port (the instructor-station channel), and
the flight ends when the scenario says so. The criteria are scored by Tools/analyze_scenario.py.
"""
import argparse
import json
import math
import socket
import struct
import sys
import time

from pymavlink import mavutil

PX4_TIME_OFFSET = 1.0

# PX4Link/include/px4link/ig_protocol.hpp
COMMAND_MAGIC = 0x43495350
COMMAND_VERSION = 1
COMMANDS = {"gnss_off": 3, "gnss_on": 4, "wind": 5, "gnss_jump": 6, "actuator_fail": 7, "pitot_block": 8,
            "mag_offset": 9, "turbulence": 10, "baro_offset": 11}


class Flight:
    def __init__(self, url, timeout_scale=1.0):
        self.m = mavutil.mavlink_connection(url, source_system=255)
        self.events = {}
        self.warnings = []
        self.boot_s = 0.0
        self.scale = timeout_scale
        self.armed = False
        self.landed_state = None
        self.rel_alt = 0.0
        self.pos = None
        self.home = None
        self.mission_seq = -1
        self.prearm_ok = False
        self.last_hb = 0.0
        self.texts = []
        self.faults = []          # pending scenario faults
        self.end_rule = None      # {"at": event, "delay": s}
        self.cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.cmd_seq = 0

    def send_fault(self, f):
        args = (list(f.get("args", [])) + [0.0] * 4)[:4]
        self.cmd_seq += 1
        pkt = struct.pack("<IHHII4d", COMMAND_MAGIC, COMMAND_VERSION, 0, COMMANDS[f["command"]], self.cmd_seq, *args)
        self.cmd_sock.sendto(pkt, ("127.0.0.1", 5601))
        self.mark("fault:" + f["name"])

    def scenario_done(self):
        r = self.end_rule
        return bool(r) and r["at"] in self.events and self.sim_time() >= self.events[r["at"]] + r["delay"]

    def pump(self, timeout=0.1):
        # Behave like a ground station: PX4 requires a GCS heartbeat when NAV_DLL_ACT is set.
        if time.time() - self.last_hb > 1.0:
            self.m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            self.last_hb = time.time()
        msg = self.m.recv_match(blocking=True, timeout=timeout)
        while msg is not None:
            t = msg.get_type()
            if hasattr(msg, "time_boot_ms"):
                self.boot_s = msg.time_boot_ms / 1000.0
            if t == "HEARTBEAT" and msg.get_srcComponent() == 1:
                self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            elif t == "STATUSTEXT":
                text = msg.text
                self.texts.append((round(self.sim_time(), 3), msg.severity, text))
                if "Ready for takeoff" in text:
                    self.prearm_ok = True
                if msg.severity <= mavutil.mavlink.MAV_SEVERITY_WARNING:
                    self.warnings.append((self.sim_time(), msg.severity, text))
                print(f"[px4 {self.sim_time():7.2f}] {text}", flush=True)
            elif t == "EXTENDED_SYS_STATE":
                self.landed_state = msg.landed_state
            elif t == "GLOBAL_POSITION_INT":
                self.rel_alt = msg.relative_alt / 1000.0
                self.pos = (msg.lat * 1e-7, msg.lon * 1e-7, msg.alt / 1000.0)
            elif t == "HOME_POSITION":
                self.home = (msg.latitude * 1e-7, msg.longitude * 1e-7, msg.altitude / 1000.0)
            elif t == "SYS_STATUS":
                bit = mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK
                self.prearm_ok = self.prearm_ok or bool(msg.onboard_control_sensors_health & bit)
            elif t == "MISSION_CURRENT":
                self.mission_seq = msg.seq
            msg = self.m.recv_match(blocking=False)
        for f in self.faults:
            if not f.get("sent") and f["at"] in self.events and self.sim_time() >= self.events[f["at"]] + f.get("delay", 0.0):
                f["sent"] = True
                self.send_fault(f)

    def sim_time(self):
        return self.boot_s - PX4_TIME_OFFSET

    def mark(self, name):
        self.events[name] = round(self.sim_time(), 3)
        print(f"[test {self.sim_time():7.2f}] {name}", flush=True)

    def wait(self, cond, timeout, what):
        t0 = time.time()
        while not cond():
            self.pump()
            if time.time() - t0 > timeout * self.scale:
                raise TimeoutError(f"timeout waiting for {what}")

    def sleep_sim(self, seconds):
        start = self.sim_time()
        self.wait(lambda: self.sim_time() - start >= seconds, seconds * 5 + 30, f"{seconds} s of sim time")

    def command(self, cmd, *params, retries=20):
        p = list(params) + [0.0] * (7 - len(params))
        for _ in range(retries):
            self.m.mav.command_long_send(1, 1, cmd, 0, *p)
            t0 = time.time()
            while time.time() - t0 < 1.0 * self.scale:
                ack = self.m.recv_match(type="COMMAND_ACK", blocking=True, timeout=0.2)
                self.pump(0.0)
                if ack and ack.command == cmd:
                    if ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                        return True
                    break
            time.sleep(0.5)
        return False

    def set_param(self, name, value):
        self.m.mav.param_set_send(1, 1, name.encode(), float(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        self.pump(0.5)

    def upload_mission(self, items):
        """items: list of (cmd, lat, lon, rel_alt, params) in MAV_FRAME_GLOBAL_RELATIVE_ALT_INT."""
        mav = self.m.mav
        mav.mission_count_send(1, 1, len(items), mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
        sent = set()
        t0 = time.time()
        while len(sent) < len(items) or True:
            msg = self.m.recv_match(type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"], blocking=True, timeout=1)
            if msg is None:
                if time.time() - t0 > 20 * self.scale:
                    raise TimeoutError("mission upload")
                continue
            if msg.get_type() == "MISSION_ACK":
                if msg.type != mavutil.mavlink.MAV_MISSION_ACCEPTED:
                    raise RuntimeError(f"mission rejected: {msg.type}")
                return
            seq = msg.seq
            cmd, lat, lon, alt, params = items[seq]
            p = list(params) + [0.0] * (4 - len(params))
            mav.mission_item_int_send(1, 1, seq, mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, cmd,
                                      0, 1, p[0], p[1], p[2], p[3], int(lat * 1e7), int(lon * 1e7), alt,
                                      mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
            sent.add(seq)


def offset(lat, lon, north, east):
    return lat + north / 111320.0, lon + east / (111320.0 * math.cos(math.radians(lat)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--vehicle", choices=["quad", "plane"], default="quad")
    ap.add_argument("--url", default="udpin:0.0.0.0:14550")
    ap.add_argument("--out", default="logs/flight_events.json")
    ap.add_argument("--hover", type=float, default=60.0)
    ap.add_argument("--pre-arm-wait", type=float, default=None,
                    help="seconds of sim time on the ground before arming (plane default 60, see FA-SIM-002)")
    ap.add_argument("--timeout-scale", type=float, default=1.0, help="multiply wall-clock timeouts (slow speed factors)")
    ap.add_argument("--scenario", default=None, help="Config/scenarios/*.json: faults and end of flight")
    a = ap.parse_args()
    f = Flight(a.url, a.timeout_scale)
    result = {"vehicle": a.vehicle, "ok": False}
    scenario = None
    if a.scenario:
        with open(a.scenario) as fp:
            scenario = json.load(fp)
        f.faults = [dict(x) for x in scenario.get("faults", [])]
        f.end_rule = scenario.get("end")
        result["scenario"] = scenario.get("id")
        if "hover_s" in scenario:
            a.hover = float(scenario["hover_s"])
    end = lambda: f.scenario_done()  # noqa: E731
    try:
        f.wait(lambda: f.m.target_system != 0, 120, "PX4 heartbeat")
        f.m.wait_heartbeat(timeout=30)
        f.wait(lambda: f.home is not None, 180, "home position (GNSS fix and EKF2 aligned)")
        f.mark("home_set")
        result["home"] = f.home
        lat0, lon0, _ = f.home
        if a.vehicle == "quad":
            f.set_param("MIS_TAKEOFF_ALT", 5.0)
        # Arm only once PX4 reports its pre-arm checks as passed: warnings caused by arming too early
        # would say nothing about the simulator.
        f.wait(lambda: f.prearm_ok, 120, "pre-arm checks passed")
        f.mark("prearm_passed")  # SIM-PX4-003 rev B: warnings after this instant count, earlier ones are boot transients
        wait = a.pre_arm_wait if a.pre_arm_wait is not None else (60.0 if a.vehicle == "plane" else 0.0)
        if wait > 0:
            f.sleep_sim(wait)  # FA-SIM-002: PX4's TECS altitude reference needs ~50 s to converge
        f.mark("prearm_ok")
        warnings_before_arm = list(f.warnings)
        if not f.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1):
            raise RuntimeError("arming refused")
        f.mark("armed")
        result["preflight_warnings"] = warnings_before_arm
        f.command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, float("nan"), float("nan"), float("nan"), float("nan"))
        f.mark("takeoff_cmd")
        if a.vehicle == "quad":
            f.wait(lambda: f.rel_alt > 4.8, 120, "takeoff altitude")
            f.sleep_sim(5.0)  # let the takeoff transient settle
            f.mark("hover_start")
            start = f.sim_time()
            f.wait(lambda: f.sim_time() - start >= a.hover or end(), a.hover * 5 + 60, "hover")
            if end():
                raise StopIteration
            f.mark("hover_end")
            items = []
            for n, e in [(20, 0), (20, 20), (0, 20), (0, 0)]:
                la, lo = offset(lat0, lon0, n, e)
                items.append((mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, la, lo, 10.0, [0, 1.0, 0, float("nan")]))
            items.append((mavutil.mavlink.MAV_CMD_NAV_LAND, lat0, lon0, 0.0, [0, 0, 0, float("nan")]))
        else:
            f.wait(lambda: f.rel_alt > 25.0, 240, "takeoff altitude")
            f.mark("airborne")
            items = []
            for n, e in [(400, 0), (400, 400), (0, 400), (0, 0)]:
                la, lo = offset(lat0, lon0, n, e)
                items.append((mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, la, lo, 60.0, [0, 30.0, 0, float("nan")]))
            items.append((mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM, lat0, lon0, 60.0, [0, 0, 80.0, float("nan")]))
        f.upload_mission(items)
        f.mark("mission_uploaded")
        if not f.command(mavutil.mavlink.MAV_CMD_MISSION_START, 0, 0):
            raise RuntimeError("mission start refused")
        f.mark("mission_start")
        if a.vehicle == "quad":
            f.wait(lambda: (not f.armed and f.landed_state == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND) or end(), 400,
                   "landing and disarm")
            if end():
                raise StopIteration
            f.mark("landed")
        else:
            f.wait(lambda: f.mission_seq >= 4 or end(), 600, "mission completion (loiter item reached)")
            if end():
                raise StopIteration
            f.mark("loiter_started")
            start = f.sim_time()
            f.wait(lambda: f.sim_time() - start >= 60.0 or end(), 400, "loiter")
            if end():
                raise StopIteration
            f.mark("loiter_home")
        result["ok"] = True
    except StopIteration:  # the scenario ended the flight (its criteria decide)
        f.mark("scenario_end")
        result["ok"] = True
    except Exception as exc:  # report, never hide
        result["error"] = str(exc)
        print(f"[test] FAILED: {exc}", flush=True)
    result["events"] = f.events
    result["warnings"] = f.warnings
    result["texts"] = f.texts
    with open(a.out, "w") as fp:
        json.dump(result, fp, indent=2)
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
