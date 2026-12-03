#!/usr/bin/env python3
"""
zumo_dashboard.py - live dashboard for the Zumo waypoint follower (ZumoCAN).

It shows:
  * FIELD : the planned route (waypoints), the route the Zumo is driving now
            (full route, or straight to the barn / waypoint 1 after a tone), the
            path actually driven (coloured by speed), the robot position +
            heading and the lookahead point L
  * SPEED : measured speed [m/s] (from the camera positions) and the commanded
            motor speed (RPP v) over time
  * INFO  : run time, mode, route, waypoints reached + split times, distance
            driven, average / top speed, events (tones, commands, ...)
  * WI-FI : the Pico 2 W link and the strip measurements (live state + results)
  * START / STOP buttons: start the route or stop the Zumo from the PC
  * MEASURE STRIP button: the Zumo measures the grey strip it is standing on
    (STOP cancels it). Every result is also saved in logs/strips_<date>.csv

Data sources (live mode uses both at the same time):
  * USB serial (COM7): the Zumo's full log (most detail, needs the cable)
  * Wi-Fi: the Pico 2 W forwards the Zumo telemetry (CAN 0x203/0x204) to UDP
    port 5001 on this PC, so the Zumo can drive without a cable. When the
    cable is also connected, the serial log is used and the Wi-Fi copy ignored.

Path of a START click:
  dashboard --UDP 5002--> Pico 2 W --CAN 0x210--> Zumo (same as pressing button A)
Path of a MEASURE STRIP click and its result:
  dashboard --UDP 5002 "strip"--> Pico 2 W --CAN 0x210 D0=3--> Zumo
  Zumo --CAN 0x205 progress, 0x202 result--> Pico 2 W --UDP 5001--> dashboard
Tones (no dashboard needed): Pico microphone --CAN 0x201--> Zumo
  tone A 1000 Hz -> straight to the barn and park, tone B 1600 Hz -> waypoint 1

Usage (from this folder):
  python zumo_dashboard.py                    # live: COM7 + Wi-Fi UDP 5001
  python zumo_dashboard.py --wifi-only        # robot not plugged in: Wi-Fi only
  python zumo_dashboard.py --port COM5        # other serial port
  python zumo_dashboard.py --pico-ip 192.168.1.40   # if the heartbeat never arrives
  python zumo_dashboard.py --list             # show the serial ports
  python zumo_dashboard.py --strip-max-mm 1300 --strip-timeout 15 --strip-speed 1000
  python zumo_dashboard.py --replay logs/zumo_20261203_101500.log [--rate 2]

Close the VS Code serial monitor first: only ONE program can open the port.
The first time, Windows asks to let Python through the firewall: allow it on
PRIVATE networks, or the Wi-Fi frames are blocked.
Every live session is saved in logs/ (raw log with times, serial AND Wi-Fi,
+ CSV of the robot samples), so a run can be replayed and analysed later.

Wi-Fi contract (see wifi_LocalPositioning.c, keep both equal):
  Pico -> PC, UDP port 5001, one JSON line per datagram. The network is shared
  with other teams, so every message carries "dev":"zumo15" (zumo + marker id)
  and messages from other devices are ignored.
    {"dev":"zumo15","type":"heartbeat","ip":"...","rssi":-55,"can_ok":1,"zumo":12,...}  every 1 s
    {"dev":"zumo15","type":"zumo","x_mm":-123,"y_mm":1050,"hdg10":123,"wp":3,"mode":2,
     "v":1500,"run_ds":123,"last":2,"reached":2,"route":0,"flags":19}   Zumo telemetry, 5/s
        mode  : 0 waiting 1 rotate 2 drive 3 stopped 4 marker lost 5 no position
                6 parking 7 done 8 strip measuring
        route : 0 full 1 barn (tone A) 2 waypoint 1 (tone B) 3 strip measurement
        flags : bit0 running, bit1 position valid, bit2 finished, bit3 tones on,
                bits 4-7 run number
    {"dev":"zumo15","type":"tone","tone":1,"event":5,"strength":900}   tone 0 = ended
    {"dev":"zumo15","type":"ack","cmd":"start","id":7,"can":1}          can 0 = no CAN ACK
    {"dev":"zumo15","type":"strip","seq":17,"status":0,"distance_01mm":12345,
     "duration_ms":850,"exit_mask":5}                                   (also accepted without "dev")
        status: 0 OK 1 TIMEOUT 2 NO_STRIP 3 ABORTED   (sent 3 times, same seq)
    {"dev":"zumo15","type":"strip_live","seq":17,"phase":2,"distance_01mm":5230,
     "elapsed_ms":2100,"mask":0}     progress, 10/s while measuring
        phase : 1 reference 2 driving 3 edge being confirmed 4 done 5 corner turn; side = 1-4
    {"dev":"zumo15","type":"strip_side","seq":17,"side":2,"distance_01mm":5012,
     "duration_ms":3500,"exit_mask":31}   one per finished side of the square
        (the "strip" result then carries the TOTAL and "sides" = sides measured)
  PC -> Pico, UDP port 5002 (the Pico's IP comes from its heartbeat):
    {"dev":"zumo15","cmd":"start","id":7}   {"dev":"zumo15","cmd":"stop","id":8}
    {"dev":"zumo15","cmd":"strip","id":9,"max_mm":1400,"timeout_s":20,"speed":1200}
    {"dev":"zumo15","cmd":"hello"}  every 2 s: the Pico then sends to this PC
                                    directly instead of broadcasting.
  A non-JSON line received on 5001 is treated like a line of the serial log.

Keys in the window:  r = clear the drawing   q = quit
Needs: pip install pyserial matplotlib numpy
"""
import argparse
import csv
import json
import math
import queue
import random
import re
import socket
import sys
import textwrap
import threading
import time
import logging
from collections import deque
from datetime import datetime
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation
from matplotlib.collections import LineCollection
from matplotlib.widgets import Button

# The map keeps 1:1 scale by moving its x limits (expected, not an error).
logging.getLogger("matplotlib.axes._base").setLevel(logging.ERROR)

HERE = Path(__file__).resolve().parent
ZUMO_C = HERE.parent / "ZumoCAN.c"          # the waypoints are read from here
LOG_DIR = HERE / "logs"

# Used only if ZumoCAN.c cannot be read (same list as in the firmware).
DEFAULT_WAYPOINTS = [
    (-0.36, 1.10), (-0.22, 1.11), (-0.22, 0.36), (-0.07, 0.36), (-0.07, 1.10),
    (0.07, 1.10), (0.07, 0.42), (0.22, 0.42), (0.22, 1.11), (0.36, 1.10),
    (0.36, 0.23), (0.28, 0.15), (-0.28, 0.15), (-0.36, 0.23), (0.67, -1.01),
]

V_MAX_MOTOR = 2500           # V_MAX in ZumoCAN.c (only for the axis range)
SPEED_WINDOW_S = 0.5         # measured speed = distance over the last 0.5 s
JITTER_M = 0.003             # camera noise: smaller steps don't count as distance
HISTORY_S = 60.0             # speed plot shows the last 60 s
UDP_PORT = 5001              # Wi-Fi frames arrive here (5000 = ArUco to the Pico)
STRIP_DUP_S = 2.0            # same strip seq again within 2 s = repeat, ignored
STRIP_STATUS = {0: "OK", 1: "TIMEOUT", 2: "NO_STRIP", 3: "ABORTED"}
UDP_PREFIX = "[udp] "        # JSON messages from Wi-Fi are marked like this
CMD_PREFIX = "[cmd] "        # commands this dashboard sent (logged for the replay)
CMD_UDP_PORT = 5002          # START/STOP go to the Pico on this port
DEVICE = "zumo15"            # our Pico's "dev" tag ("zumo" + ArUco marker id)
HELLO_S = 2.0                # tell the Pico where we are this often
SERIAL_FRESH_S = 2.0         # serial log newer than this -> ignore Wi-Fi telemetry
PICO_LOST_S = 5.0            # no heartbeat for this long -> Pico shown as lost

# Codes in the Zumo telemetry (ZumoCAN.c zumo_mode_t / route_t)
MODE_NAMES = ["WAITING FOR START", "ROTATE", "DRIVE (pure pursuit)", "STOPPED at waypoint",
              "MARKER LOST (stopped)", "NO CAN DATA (stopped)", "PARKING at the barn", "DONE",
              "STRIP MEASURING"]
ROUTE_NAMES = {0: "FULL", 1: "BARN", 2: "WP1", 3: "STRIP"}
ROUTE_STRIP = 3
STRIP_PHASES = {0: "idle", 1: "reading reference", 2: "measuring",
                3: "edge found, confirming", 4: "done", 5: "turning at the corner"}
STRIP_LIVE_STALE_S = 3.0     # no progress for this long while measuring -> shown
STRIP_N_SIDES = 4            # the strip is a square (ZumoCAN.c STRIP_SIDES)
# Defaults sent with MEASURE STRIP (0 = use the Zumo's own STRIP_* defaults)
STRIP_MAX_MM = 1400          # per side
STRIP_TIMEOUT_S = 60         # whole square
STRIP_SPEED = 0
ROUTE_TEXT = {"FULL": "full route", "BARN": "straight to the barn (tone A)",
              "WP1": "straight to waypoint 1 (tone B)"}
TONE_TEXT = {1: "Tone A heard (hold 3 s -> barn)", 2: "Tone B heard (hold 3 s -> wp 1)"}

# ---------------------------------------------------------------------------
# Log line patterns (they match the printf()s in ZumoCAN.c)
# ---------------------------------------------------------------------------
N = r"(-?\d+(?:\.\d+)?)"
RE_POS = re.compile(rf"\| seg(\d+)(?: wp(\d+))? x={N} y={N} hdg={N} Ld={N} L=\({N},{N}\)"
                    rf"( OFFPATH)? alpha={N}")
RE_ROUTE = re.compile(rf"ROUTE (FULL|BARN|WP1) from \({N}, {N}\) -> waypoint (\d+)")
RE_ROUTE_DONE = re.compile(r"ROUTE (\w+) DONE")
RE_HEARD = re.compile(r"(TONE [AB] \(\d+ Hz\)) heard -> go to (.*)")
RE_RPP = re.compile(rf"-> RPP v={N}")
RE_ROT = re.compile(r"-> ROTATE (LEFT|RIGHT)")
RE_REACHED = re.compile(r"WAYPOINT (\d+) REACHED")
RE_START = re.compile(rf"Start \({N}, {N}\)")
RE_WAIT = re.compile(rf"WAIT x={N} y={N} heading={N}")
RE_PARK = re.compile(rf"PARK +\d+: x={N} y={N} hdg={N}")
RE_ALL = re.compile(r"ALL \d+ WAYPOINTS REACHED")
RE_TIMESTAMP = re.compile(r"^(\d+\.\d+)\t(.*)$")   # lines of our own saved logs
RE_STRIP_START = re.compile(r"STRIP #(\d+) START")
RE_STRIP_D = re.compile(rf"STRIP d= *{N} mm")
RE_STRIP_RESULT = re.compile(rf"STRIP RESULT seq=(\d+) status=(\w+) distance={N} mm "
                             r"time=(\d+) ms mask=0x([0-9A-Fa-f]+)")
STRIP_STATUS_CODE = {v: k for k, v in STRIP_STATUS.items()}


def load_waypoints(c_file: Path):
    """Read the waypoints[] array from ZumoCAN.c, so the dashboard always shows
    the route that is really flashed."""
    try:
        src = c_file.read_text(encoding="utf-8", errors="ignore")
        body = re.search(r"waypoints\[\]\s*=\s*\{(.*?)\};", src, re.S).group(1)
        pts = [(float(a), float(b)) for a, b in
               re.findall(r"\{\s*(-?[\d.]+)f?\s*,\s*(-?[\d.]+)f?\s*\}", body)]
        if pts:
            return pts
    except (OSError, AttributeError):
        pass
    print("Could not read the waypoints from ZumoCAN.c, using the built-in list")
    return DEFAULT_WAYPOINTS


# ---------------------------------------------------------------------------
# Run state: everything the dashboard knows, updated line by line
# ---------------------------------------------------------------------------
class Run:
    def __init__(self, waypoints, device=DEVICE):
        self.waypoints = waypoints
        self.device = device             # only Wi-Fi messages with this "dev" are ours
        self.pose = None              # (x, y, heading) latest
        self.strips = deque(maxlen=50)   # strip measurements (kept across runs)
        self.wifi_frames = 0             # JSON messages received over Wi-Fi
        self.pico = None                 # (time, msg) of the last Pico heartbeat
        self.wifi_ignored = 0            # messages from other devices (not our format)
        self.wifi_zumo = 0               # Zumo telemetry messages received over Wi-Fi
        self.last_tm_t = None            # time of the last one
        self.last_serial_t = -1e9        # time of the last line from the USB cable
        self.tm_run = None               # run number in the Wi-Fi telemetry
        self.tm_running = False
        self.last_ack = None             # (time, msg) of the last command ACK
        self.events = deque(maxlen=12)   # (time, text), kept across runs
        self.tones_on = None             # tones armed by button A / START (None = unknown)
        self.pico_zumo = None            # Pico heartbeat counter of Zumo CAN frames
        self.zumo_can_t = None           # last time that counter went up (Zumo alive on CAN)
        self.tm_route_now = None         # route / running of the newest telemetry, even when
        self.tm_running_now = False      # the USB log is the main source
        # Strip measurement in progress (kept across route runs):
        #   {"t", "seq", "phase", "distance_mm", "elapsed_ms", "mask"} or None
        self.strip_live = None
        self.strip_sent_t = None         # time MEASURE STRIP was clicked
        self.strip_sides = {}            # seq -> {side number: length mm}
        self.strip_csv = None            # csv.writer for logs/strips_<date>.csv (live only)
        self.reset()

    def reset(self):
        self.started_t = None         # time of "Started"
        self.finished_t = None        # time of "ALL ... REACHED"
        self.route = "FULL"           # route being driven (FULL / BARN / WP1)
        self.start_xy = None          # where the current route started
        self.trail = []               # (t, x, y, measured speed) while running
        self.speed = []               # (t, measured m/s)
        self.cmd = []                 # (t, commanded motor speed)
        self.reached = {}             # waypoint number -> time
        self.window = deque()         # recent (t, x, y) for the speed
        self.distance = 0.0
        self.top_speed = 0.0
        self.v_now = 0.0
        self.target = 1               # waypoint number the robot is driving to (0 = none)
        self.tm_reached = 0           # "reached" counter of the Wi-Fi telemetry
        self.L = None
        self.offpath = False
        self.mode = "WAITING FOR START"

    def start(self, t, how):
        self.reset()
        self.started_t = t
        self.mode = "STARTED"
        self.event(t, f"Run started{how}")

    def new_route(self, t, route, start_xy, target):
        """The Zumo starts driving `route` from start_xy (at the start, or after a tone)."""
        if route != self.route or start_xy != self.start_xy:
            if route != "FULL" or self.started_t is not None and t - self.started_t > 0.5:
                short = {"FULL": "full route", "BARN": "the barn", "WP1": "waypoint 1"}
                self.event(t, f"New route -> {short.get(route, route)}")
        self.route = route
        self.start_xy = start_xy
        self.target = target

    # --- one log line ---------------------------------------------------------
    def feed(self, t, line):
        if line.startswith(UDP_PREFIX):
            self.wifi_message(t, line[len(UDP_PREFIX):])
            return
        if line.startswith(CMD_PREFIX):
            self.event(t, f"Sent {line[len(CMD_PREFIX):]}")
            if line[len(CMD_PREFIX):].startswith("STRIP"):
                self.strip_sent_t = t
            return
        if not line.startswith("["):
            self.last_serial_t = t        # the USB cable is delivering the full log
        if line.strip() == "Started":
            self.start(t, "")
            return
        if line.startswith("STRIP"):      # strip measurement lines (USB serial)
            self.strip_line(t, line)
            return

        m = RE_POS.search(line)
        if m:
            seg, wp, x, y, hdg, _ld, lx, ly, off, _alpha = m.groups()
            self.target = int(wp) if wp else int(seg) + 1    # old firmware: no "wpN"
            self.L = (float(lx), float(ly))
            self.offpath = bool(off)
            self.position(t, float(x), float(y), float(hdg))
        if (m := RE_RPP.search(line)):
            self.mode = "DRIVE (pure pursuit)"
            self.command(t, float(m.group(1)))
        elif (m := RE_ROT.search(line)):
            self.mode = f"ROTATE {m.group(1)}"
            self.command(t, 0.0)

        if (m := RE_REACHED.search(line)):
            n = int(m.group(1))
            self.reached[n] = t
            if self.route == "FULL" and n < len(self.waypoints):
                self.target = n + 1                      # firmware: seg++ -> next waypoint
            self.mode = f"STOP at waypoint {n}"
            self.command(t, 0.0)
            self.event(t, f"Waypoint {n} reached" +
                       (" (close enough)" if "close enough" in line else ""))
        elif (m := RE_ROUTE.search(line)):
            self.new_route(t, m.group(1), (float(m.group(2)), float(m.group(3))),
                           int(m.group(4)))
        elif (m := RE_HEARD.search(line)):
            self.event(t, f"{m.group(1)} heard -> {m.group(2)}")
        elif (m := RE_START.search(line)):              # older firmware
            self.start_xy = (float(m.group(1)), float(m.group(2)))
        elif "STOP received" in line:
            self.mode = "STOPPED from the dashboard"
            self.command(t, 0.0)
            if self.started_t is not None and self.finished_t is None:
                self.finished_t = t
            self.event(t, "STOP: robot stopped")
        elif (m := RE_ROUTE_DONE.search(line)):
            self.finished_t = t
            self.mode = f"ROUTE {m.group(1)} DONE"
            self.event(t, f"Route {m.group(1)} done")
        elif "Waiting for START:" in line:
            self.mode = "WAITING FOR START"
        elif (m := RE_WAIT.search(line)):
            self.pose = (float(m.group(1)), float(m.group(2)), float(m.group(3)))
            if self.started_t is None or self.finished_t is not None:
                self.mode = "WAITING FOR START"
        elif (m := RE_PARK.search(line)):
            self.mode = "PARKING at the barn"
            self.position(t, float(m.group(1)), float(m.group(2)), float(m.group(3)))
        elif "PARK: DONE" in line:
            self.mode = "PARKED"
            self.event(t, "Parked at the barn")
        elif RE_ALL.search(line):
            self.finished_t = t
            self.mode = "ALL WAYPOINTS REACHED"
            self.event(t, "ALL WAYPOINTS REACHED")
        elif "not seen -> STOP" in line:
            self.mode = "MARKER LOST (stopped)"
            self.command(t, 0.0)
            self.event(t, "Camera lost the marker")
        elif "No CAN message" in line:
            self.mode = "NO CAN DATA (stopped)"
            self.command(t, 0.0)
            self.event(t, "No CAN position -> stop")
        elif "STALL" in line:
            self.event(t, "Drive stall -> rotate")
        # Tones on/off (USB log; the Wi-Fi telemetry carries it in flags bit 3)
        if line.startswith(("Button A", "START received", "Waiting: tones ON")):
            self.tones_on = True
        elif "Tones OFF" in line or "Tones are OFF" in line or "STOP received" in line:
            self.tones_on = False
        elif "IGNORED, tones are off" in line:
            self.event(t, "Tone ignored: press A / START first")

    def position(self, t, x, y, hdg):
        self.pose = (x, y, hdg)
        if self.started_t is None:
            return
        if self.trail:
            _, px, py, _ = self.trail[-1]
            step = math.hypot(x - px, y - py)
            if step > JITTER_M:
                self.distance += step
        # measured speed: straight-line distance over the last SPEED_WINDOW_S
        self.window.append((t, x, y))
        while self.window and t - self.window[0][0] > SPEED_WINDOW_S:
            self.window.popleft()
        t0, x0, y0 = self.window[0]
        if t - t0 >= 0.15:
            self.v_now = math.hypot(x - x0, y - y0) / (t - t0)
        self.top_speed = max(self.top_speed, self.v_now)
        self.trail.append((t, x, y, self.v_now))
        self.speed.append((t, self.v_now))

    def wifi_message(self, t, text):
        """One JSON message from Wi-Fi (see "Wi-Fi contract" at the top)."""
        try:
            msg = json.loads(text)
        except ValueError:
            self.wifi_ignored += 1           # not JSON (e.g. another team's device)
            return
        # The "embedded" network is shared: other teams' devices broadcast their
        # own JSON on port 5001 too. Ours carry "dev":"zumo15"; a strip message
        # without "dev" is accepted too (the original contract had none). The
        # rest is counted and ignored silently (no event, it would flood the list).
        if not isinstance(msg, dict):
            self.wifi_ignored += 1
            return
        kind, dev = msg.get("type"), msg.get("dev")
        ours = dev == self.device or (dev is None and kind == "strip")
        if not ours or kind not in ("strip", "strip_live", "strip_side", "heartbeat", "zumo",
                                    "tone", "ack"):
            self.wifi_ignored += 1
            return
        self.wifi_frames += 1
        try:
            if kind == "heartbeat":
                # Pico 2 W alive message (every second): shown in the WI-FI panel,
                # not as an event (it would flood the event list).
                self.pico = (t, msg)
                z = msg.get("zumo")
                if isinstance(z, int):
                    if self.pico_zumo is not None and z != self.pico_zumo:
                        self.zumo_can_t = t          # the Pico still hears the Zumo on CAN
                    self.pico_zumo = z
            elif kind == "zumo":
                self.zumo_telemetry(t, msg)
            elif kind == "strip_live":
                self.set_strip_live(t, int(msg["seq"]) & 0xFF, int(msg["phase"]),
                                    int(msg["distance_01mm"]) / 10.0,
                                    int(msg["elapsed_ms"]), int(msg["mask"]) & 0x1F,
                                    int(msg.get("side", 1)))
            elif kind == "strip_side":
                self.add_side(t, int(msg["seq"]) & 0xFF, int(msg["side"]),
                              int(msg["distance_01mm"]) / 10.0)
            elif kind == "tone":
                if int(msg["tone"]) in TONE_TEXT:
                    self.event(t, TONE_TEXT[int(msg["tone"])] +
                               (" OFF" if self.tones_on is False else ""))
            elif kind == "ack":
                self.last_ack = (t, msg)
                self.event(t, f"{str(msg['cmd']).upper()} -> Zumo: " +
                           ("CAN ok" if msg.get("can") else "NO CAN ACK"))
        except (KeyError, TypeError, ValueError):
            self.event(t, f"Wi-Fi: {kind} message with missing fields")
        if kind != "strip":
            return
        try:
            s = {
                "t": t,
                "seq": int(msg["seq"]) & 0xFF,
                "status": int(msg["status"]),
                "distance_mm": int(msg["distance_01mm"]) / 10.0,
                "duration_ms": int(msg["duration_ms"]),
                "exit_mask": int(msg["exit_mask"]) & 0x1F,
                "n_sides": int(msg.get("sides", 0)),
            }
        except (KeyError, TypeError, ValueError):
            self.event(t, "Wi-Fi: strip message with missing fields")
            return
        self.add_strip(t, s)

    # --- strip measurement ------------------------------------------------------
    def add_strip(self, t, s):
        """A strip result (from Wi-Fi or from the USB log). The Zumo sends each one
        3 times and both sources may deliver it: same seq within STRIP_DUP_S = repeat."""
        if any(o["seq"] == s["seq"] and t - o["t"] < STRIP_DUP_S for o in self.strips):
            return
        side_map = self.strip_sides.get(s["seq"], {})
        s["sides"] = [side_map[k] for k in sorted(side_map)]   # side lengths [mm]
        self.strips.append(s)
        status = STRIP_STATUS.get(s["status"], f"?{s['status']}")
        n = len(s["sides"]) or s.get("n_sides", 0)
        self.event(t, f"Strip #{s['seq']} {status} {s['distance_mm']:.1f}mm"
                      + (f" {n} sides" if n else ""))
        self.strip_live = {"t": t, "seq": s["seq"], "phase": 4, "distance_mm": s["distance_mm"],
                           "elapsed_ms": s["duration_ms"], "mask": s["exit_mask"],
                           "status": s["status"], "side": n}
        if self.strip_csv:
            self.strip_csv(s)

    def add_side(self, t, seq, side, dist_mm):
        """One side of the square finished (Wi-Fi strip_side or USB "STRIP SIDE")."""
        sides = self.strip_sides.setdefault(seq, {})
        if side in sides:
            return                                     # repeat
        sides[side] = dist_mm
        self.event(t, f"Strip #{seq} side {side}: {dist_mm:.1f} mm")

    def set_strip_live(self, t, seq, phase, dist_mm, elapsed_ms, mask, side=1):
        old = self.strip_live
        if phase == 4 and old and old["seq"] == seq and "status" in old:
            return                                     # the result is already shown
        self.strip_live = {"t": t, "seq": seq, "phase": phase, "distance_mm": dist_mm,
                           "elapsed_ms": elapsed_ms, "mask": mask, "side": side}
        if phase in (1, 2) and (old is None or old["seq"] != seq):
            self.event(t, f"Strip #{seq} started")

    def strip_line(self, t, line):
        """STRIP ... lines of the Zumo's USB log (ZumoCAN.c strip_run())."""
        old = self.strip_live or {}
        if (m := RE_STRIP_RESULT.search(line)):
            seq = int(m.group(1)) & 0xFF
            for k, mm in re.findall(r" L(\d)=(\d+\.\d+)", line):   # side lengths
                self.add_side(t, seq, int(k), float(mm))
            ns = re.search(r"sides=(\d+)", line)
            self.add_strip(t, {
                "t": t, "seq": seq,
                "status": STRIP_STATUS_CODE.get(m.group(2), 3),
                "distance_mm": float(m.group(3)), "duration_ms": int(m.group(4)),
                "exit_mask": int(m.group(5), 16) & 0x1F,
                "n_sides": int(ns.group(1)) if ns else 0})
        elif (m := RE_STRIP_START.search(line)):
            self.set_strip_live(t, int(m.group(1)) & 0xFF, 1, 0.0, 0, 0)
        elif (m := re.match(r"STRIP SIDE (\d+): (\d+\.\d+) mm", line)) and old:
            self.add_side(t, old["seq"], int(m.group(1)), float(m.group(2)))
        elif (m := re.match(r"STRIP REF side (\d+)", line)) and old:
            self.strip_live = {**old, "t": t, "phase": 1, "side": int(m.group(1)),
                               "distance_mm": 0.0}
        elif line.startswith("STRIP corner") and old.get("phase") in (1, 2, 3):
            self.strip_live = {**old, "t": t, "phase": 5}
        elif (m := RE_STRIP_D.search(line)) and old.get("phase") in (1, 2):
            self.strip_live = {**old, "t": t, "phase": 2, "distance_mm": float(m.group(1))}
        elif line.startswith("STRIP edge?") and old.get("phase") in (1, 2):
            self.strip_live = {**old, "t": t, "phase": 3}
        elif line.startswith("STRIP aborted"):
            self.event(t, f"Strip aborted: {line.split(':', 1)[1].strip()}"[:60])
            if line.rstrip().endswith("STOP"):
                self.tones_on = False                  # STOP also turns the tones off

    def zumo_telemetry(self, t, m):
        """Zumo state forwarded by the Pico (CAN 0x203 + 0x204, see the contract).
        Used only when the USB cable is not delivering the full log."""
        self.wifi_zumo += 1
        self.last_tm_t = t
        self.tones_on = bool(int(m["flags"]) & 8)     # tones armed (button A / START)
        self.tm_route_now = int(m["route"])
        self.tm_running_now = bool(int(m["flags"]) & 1)
        if t - self.last_serial_t < SERIAL_FRESH_S:
            return
        flags = int(m["flags"])
        running, pos_ok, finished = flags & 1, flags & 2, flags & 4
        run_id = flags >> 4
        run_s = int(m["run_ds"]) / 10.0
        x, y, hdg = int(m["x_mm"]) / 1000.0, int(m["y_mm"]) / 1000.0, int(m["hdg10"]) / 10.0
        if int(m["route"]) == ROUTE_STRIP:
            # Strip measurement: not a route run (the strip panel shows it).
            self.tm_run, self.tm_running = run_id, bool(running)
            mode = int(m["mode"])
            self.mode = MODE_NAMES[mode] if 0 <= mode < len(MODE_NAMES) else f"mode {mode}"
            if pos_ok:
                self.pose = (x, y, hdg)
            return
        route = ROUTE_NAMES.get(int(m["route"]), "FULL")

        if running and (run_id != self.tm_run or not self.tm_running):
            self.start(t - run_s, " (Wi-Fi)")            # a new run began run_s ago
            self.start_xy = (x, y) if pos_ok else None
            self.route = route
        if running and route != self.route:              # tone during the run
            self.new_route(t, route, (x, y) if pos_ok else self.start_xy, int(m["wp"]))
        self.tm_run, self.tm_running = run_id, bool(running)

        if pos_ok and running:
            self.position(t, x, y, hdg)                  # trail + speed
        elif pos_ok:
            self.pose = (x, y, hdg)                      # waiting: just show where it is
        if int(m["wp"]):
            self.target = int(m["wp"])
        mode = int(m["mode"])
        self.mode = MODE_NAMES[mode] if 0 <= mode < len(MODE_NAMES) else f"mode {mode}"
        self.L = None                                    # not in the telemetry
        if running:
            self.command(t, float(m["v"]))
        if int(m["reached"]) > self.tm_reached and int(m["last"]):
            n = int(m["last"])
            self.reached[n] = t
            self.event(t, f"Waypoint {n} reached")
        self.tm_reached = int(m["reached"])
        if finished and self.started_t is not None and self.finished_t is None:
            self.finished_t = self.started_t + run_s
            self.event(t, f"Route {route} done")
        if not running and not finished and self.started_t is not None \
                and self.finished_t is None:
            self.finished_t = self.started_t + run_s     # stopped from the dashboard

    def command(self, t, v):
        if self.started_t is not None:
            self.cmd.append((t, v))

    def event(self, t, text):
        self.events.append((t, text))

    def rel(self, t):
        return 0.0 if self.started_t is None else t - self.started_t

    def elapsed(self, now):
        if self.started_t is None:
            return 0.0
        return (self.finished_t if self.finished_t is not None else now) - self.started_t


# ---------------------------------------------------------------------------
# Line sources: live serial port or a saved log
# ---------------------------------------------------------------------------
def status(out: queue.Queue, source: str, text: str):
    """Status line for the info panel (one per source: serial, wifi, replay)."""
    out.put((time.monotonic(), f"[status:{source}] {text}"))


class SessionLog:
    """logs/zumo_<date>.log: every line from serial AND Wi-Fi with its time,
    in the format --replay reads back. Both reader threads write here."""
    def __init__(self, path: Path):
        self.path = path
        self.t0 = time.monotonic()
        self.lock = threading.Lock()
        self.f = open(path, "w", encoding="utf-8")

    def write(self, t, line):
        with self.lock:
            self.f.write(f"{t - self.t0:.3f}\t{line}\n")
            self.f.flush()

    def close(self):
        with self.lock:
            self.f.close()


def serial_reader(port, baud, out: queue.Queue, stop: threading.Event, log: SessionLog):
    """Read lines from the Zumo over USB; reconnect when it is reset or unplugged."""
    import serial
    while not stop.is_set():
        try:
            with serial.Serial(port, baud, timeout=0.2) as ser:
                status(out, "serial", f"{port} connected")
                while not stop.is_set():
                    raw = ser.readline()
                    if not raw:
                        continue
                    t = time.monotonic()
                    line = raw.decode("utf-8", errors="replace").rstrip()
                    log.write(t, line)
                    out.put((t, line))
        except serial.SerialException:
            status(out, "serial", f"{port} not available (retrying)")
            stop.wait(1.0)


def local_ip():
    """This PC's IP on the network (the address the Wi-Fi sender must use).
    connect() on a UDP socket only picks a route, it sends nothing."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("10.255.255.255", 1))
            return s.getsockname()[0]
    except OSError:
        return "?"


class PicoLink:
    """Commands to our Pico 2 W (UDP port 5002), which puts them on CAN for the Zumo.
    The Pico's IP is learned from its heartbeat (or given with --pico-ip)."""
    def __init__(self, out: queue.Queue, log: SessionLog, device=DEVICE, pico_ip=None):
        self.out, self.log, self.device = out, log, device
        self.ip = pico_ip
        self.fixed = pico_ip is not None
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # Start from a random id: the Zumo ignores a command with the same id as the
        # previous one, which could otherwise happen after restarting the dashboard.
        self.cmd_id = random.randint(1, 255)
        self.lock = threading.Lock()

    def heard(self, ip):
        """Heartbeat from our Pico arrived from `ip`."""
        if self.fixed or ip == self.ip:
            return
        self.ip = ip
        status(self.out, "pico", f"Pico 2 W found at {ip}")
        self._send({"cmd": "hello"})                 # unicast from now on

    def _send(self, msg):
        if not self.ip:
            return False
        data = json.dumps({"dev": self.device, **msg}, separators=(",", ":")).encode()
        try:
            self.sock.sendto(data, (self.ip, CMD_UDP_PORT))
            return True
        except OSError as e:
            status(self.out, "pico", f"cannot send to {self.ip}: {e}")
            return False

    def command(self, name, **settings):
        """START / STOP / STRIP button: 3 copies with the same id (UDP can lose one;
        the Pico and the Zumo act on it once). `settings` go into the JSON as they
        are (e.g. max_mm, timeout_s, speed for "strip")."""
        if not self.ip:
            status(self.out, "pico", f"{name.upper()} not sent: Pico not found yet "
                                     "(no heartbeat: same Wi-Fi? firewall?)")
            return
        with self.lock:
            self.cmd_id = self.cmd_id % 255 + 1
            cid = self.cmd_id
        ok = all(self._send({"cmd": name, "id": cid, **settings}) for _ in range(3))
        t = time.monotonic()
        extra = " ".join(f"{k}={v}" for k, v in settings.items())
        line = (f"{CMD_PREFIX}{name.upper()} (id {cid}{', ' + extra if extra else ''}) "
                f"to {self.ip}" + ("" if ok else " FAILED"))
        self.log.write(t, line)
        self.out.put((t, line))

    def hello_loop(self, stop: threading.Event):
        """Keep telling the Pico where this PC is (it then sends here directly)."""
        while not stop.wait(HELLO_S):
            self._send({"cmd": "hello"})


def udp_reader(port, out: queue.Queue, stop: threading.Event, log: SessionLog,
               link: PicoLink = None):
    """Receive Wi-Fi frames: UDP datagrams on `port`, from any sender."""
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(("0.0.0.0", port))
    except OSError as e:
        status(out, "wifi", f"cannot listen on UDP {port}: {e}")
        return
    sock.settimeout(0.2)
    status(out, "wifi", f"listening on {local_ip()}:{port} (UDP), nothing received yet")
    senders = set()
    with sock:
        while not stop.is_set():
            try:
                data, addr = sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:          # e.g. Windows ICMP "port unreachable" echoes
                continue
            t = time.monotonic()
            if addr[0] not in senders:
                senders.add(addr[0])
                status(out, "wifi", f"receiving on UDP {port} from {', '.join(sorted(senders))}")
            for raw in data.decode("utf-8", errors="replace").splitlines():
                raw = raw.strip()
                if not raw:
                    continue
                # JSON = message from the contract; anything else = a Zumo log line
                line = UDP_PREFIX + raw if raw.startswith("{") else raw
                if link and '"heartbeat"' in raw and f'"dev":"{link.device}"' in raw:
                    link.heard(addr[0])                  # our Pico: commands go there
                log.write(t, line)
                out.put((t, line))


def replay_reader(path, rate, out: queue.Queue, stop: threading.Event):
    """Play a log back at `rate` x real time. Our own logs carry times; a plain
    copy of the serial monitor gets 0.15 s per position line."""
    t_log = 0.0
    start = time.monotonic()
    with open(path, encoding="utf-8", errors="replace") as f:
        for raw in f:
            if stop.is_set():
                return
            line = raw.rstrip("\n")
            m = RE_TIMESTAMP.match(line)
            if m:
                t_log, line = float(m.group(1)), m.group(2)
            elif RE_POS.search(line):
                t_log += 0.15
            wait = start + t_log / rate - time.monotonic()
            if wait > 0:
                stop.wait(wait)
            out.put((t_log, line))
    out.put((t_log, "[status:replay] end of replay"))


# ---------------------------------------------------------------------------
# The window
# ---------------------------------------------------------------------------
class Dashboard:
    """The window. Layout (figure coordinates):
        top bar     title + status chips (PICO, ZUMO, TONES, MODE)
        left        field map
        right       speed plot / RUN + EVENTS panels / STRIP panel
        bottom bar  START, STOP, MEASURE STRIP + a hint that says what to do now
    Every text panel clips its text, so a long line can never cover another panel."""

    # semantic colours (chips, state lines)
    C_OK, C_WARN, C_BAD, C_IDLE, C_INFO, C_STRIP = \
        "#2e7d32", "#b26a00", "#c62828", "#37474f", "#1565c0", "#6a1b9a"
    PANEL_BG, PANEL_EDGE, TEXT_DIM = "#101519", "#2c3740", "#8fa0aa"
    ZUMO_FRESH_S = 2.5            # telemetry / USB line newer than this = Zumo online
    HINT_S = 6.0                  # a click warning stays this long

    def __init__(self, run: Run, lines: queue.Queue, live: bool, title: str, csv_path=None,
                 link: PicoLink = None, strip_settings=None):
        self.run, self.lines, self.live, self.link = run, lines, live, link
        # MEASURE STRIP settings: only the non-zero ones are sent (0 = Zumo default)
        self.strip_settings = {k: v for k, v in (strip_settings or {}).items() if v}
        self.now = 0.0
        self.hint = None              # (time, text, colour) of a click warning
        self.t_first = None           # time of the first message (event clock zero)
        self.csv = None
        if csv_path:
            self.csv_file = open(csv_path, "w", newline="", encoding="utf-8")
            self.csv = csv.writer(self.csv_file)
            self.csv.writerow(["time_s", "x_m", "y_m", "heading_deg", "target_waypoint",
                               "speed_mps", "mode", "route"])
        self.status = {}              # source -> latest status text

        plt.style.use("dark_background")
        plt.rcParams.update({"font.size": 9, "axes.titlesize": 10.5, "axes.titleweight": "bold",
                             "axes.edgecolor": self.PANEL_EDGE, "axes.labelcolor": "#c8d3d9"})
        self.fig = plt.figure(figsize=(15, 9.5))
        self.fig.canvas.manager.set_window_title(title)
        bottom = 0.10 if link else 0.04

        outer = self.fig.add_gridspec(1, 2, width_ratios=[1.0, 1.0], left=0.05, right=0.985,
                                      top=0.875, bottom=bottom, wspace=0.10)
        self.ax_map = self.fig.add_subplot(outer[0, 0])
        right = outer[0, 1].subgridspec(3, 2, height_ratios=[1.0, 1.05, 0.85],
                                        hspace=0.32, wspace=0.06)
        self.ax_spd = self.fig.add_subplot(right[0, :])
        self.ax_info = self._panel(right[1, 0], "RUN")
        self.ax_events = self._panel(right[1, 1], "EVENTS")
        self.ax_strip = self._panel(right[2, :], "STRIP MEASUREMENT")

        self.info = self._text(self.ax_info, 0.03, 0.97)
        self.events_text = self._text(self.ax_events, 0.03, 0.97)
        self.strip_state = self._text(self.ax_strip, 0.015, 0.95, size=10.5, weight="bold")
        self.strip_text = self._text(self.ax_strip, 0.015, 0.76)

        self._build_header()
        self._build_map()
        self._build_speed()
        self.fig.canvas.mpl_connect("key_press_event", self._key)
        if link:
            self._build_buttons()
        self.status_line = self.fig.text(0.985, 0.008, "", ha="right", va="bottom",
                                         fontsize=7.5, color=self.TEXT_DIM, family="monospace")

    # --- static parts ---------------------------------------------------------
    def _panel(self, spec, title):
        ax = self.fig.add_subplot(spec)
        ax.set_xticks([])
        ax.set_yticks([])
        ax.set_facecolor(self.PANEL_BG)
        for s in ax.spines.values():
            s.set_color(self.PANEL_EDGE)
        ax.set_title(title, loc="left", fontsize=9.5, color="#c8d3d9", pad=4)
        return ax

    def _text(self, ax, x, y, size=9, weight="normal"):
        return ax.text(x, y, "", va="top", ha="left", family="monospace", fontsize=size,
                       fontweight=weight, transform=ax.transAxes, clip_on=True,
                       color="#e6edf0", linespacing=1.35)

    def _build_header(self):
        self.fig.text(0.035, 0.952, "Zumo field robot", fontsize=16, fontweight="bold",
                      va="center")
        self.fig.text(0.035, 0.922, "waypoint following  ·  tones  ·  strip measurement",
                      fontsize=9, color=self.TEXT_DIM, va="center")
        # Fixed slots so chips never overlap; the texts are cut to fit their slot.
        self.chips = {}
        for key, x in (("pico", 0.26), ("cam", 0.395), ("zumo", 0.525), ("tones", 0.66),
                       ("mode", 0.735)):
            self.chips[key] = self.fig.text(
                x, 0.945, "", fontsize=9.5, fontweight="bold", va="center", color="white",
                family="monospace",
                bbox=dict(boxstyle="round,pad=0.45", fc=self.C_IDLE, ec="none"))

    def _set_chip(self, key, text, colour, width):
        chip = self.chips[key]
        chip.set_text(text if len(text) <= width else text[:width - 1] + "…")
        chip.get_bbox_patch().set_facecolor(colour)

    def _build_buttons(self):
        """START / STOP / MEASURE STRIP go over Wi-Fi to the Pico, which passes them to
        the Zumo on CAN. STOP cancels a route or a measurement."""
        specs = (("START", "#2e7d32", "#43a047", 0.035, 0.075, lambda _e: self._send("start")),
                 ("STOP", "#c62828", "#e53935", 0.117, 0.075, lambda _e: self._send("stop")),
                 ("MEASURE STRIP", "#1565c0", "#1e88e5", 0.199, 0.115, self._on_strip))
        self.buttons = []
        for label, c, hc, x, w, cb in specs:
            b = Button(self.fig.add_axes([x, 0.022, w, 0.052]), label, color=c, hovercolor=hc)
            b.label.set_color("white")
            b.label.set_fontweight("bold")
            b.label.set_fontsize(11.5)
            b.on_clicked(cb)
            self.buttons.append(b)
        self.hint_text = self.fig.text(0.325, 0.048, "", va="center", fontsize=10,
                                       family="monospace")

    def _send(self, name):
        self.hint = None
        self.link.command(name)

    def _on_strip(self, _e):
        """MEASURE STRIP. The Zumo ignores it while a route runs, so say so instead."""
        if self._route_running():
            self.hint = (self.now, "A route is running: press STOP first, then MEASURE STRIP",
                         self.C_WARN)
            return
        self.hint = None
        self.link.command("strip", **self.strip_settings)

    def _build_map(self):
        ax, wps = self.ax_map, self.run.waypoints
        xs, ys = zip(*wps)
        ax.set_title("Field  (camera coordinates, m)", loc="left")
        ax.set_aspect("equal", adjustable="datalim")   # fill the column, keep 1:1
        ax.grid(alpha=0.15)
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        ax.set_facecolor("#0b0f12")
        self.route, = ax.plot(xs, ys, "--", color="0.5", lw=1.1, label="planned route")
        # The route the Zumo is driving now (from where it started, or from where a
        # tone redirected it): full route, straight to the barn, or to waypoint 1.
        self.active, = ax.plot([], [], "-", color="#4dd0e1", lw=7, alpha=0.25, zorder=1,
                               solid_capstyle="round", label="current route")
        self.wp_dots = ax.scatter(xs, ys, s=120, c=["#3a444b"] * len(wps),
                                  edgecolors="#dfe7eb", linewidths=0.9, zorder=3)
        for i, (x, y) in enumerate(wps, start=1):
            ax.annotate("barn" if i == len(wps) else str(i), (x, y), color="#c8d3d9",
                        textcoords="offset points", xytext=(8, 6), fontsize=8.5)
        self.trail = LineCollection([], cmap="plasma", linewidths=3, zorder=2)
        self.trail.set_clim(0, 0.3)
        ax.add_collection(self.trail)
        cb = self.fig.colorbar(self.trail, ax=ax, fraction=0.03, pad=0.015)
        cb.set_label("driven path speed [m/s]")
        self.robot, = ax.plot([], [], "o", ms=12, color="#29b6f6", zorder=5, label="Zumo")
        self.nose = ax.quiver([0], [0], [0], [0], color="#29b6f6", angles="xy",
                              scale_units="xy", scale=1, width=0.008, zorder=6)
        self.look, = ax.plot([], [], "x", ms=9, mew=2, color="#ffca28", zorder=5,
                             label="lookahead L")
        self.look_line, = ax.plot([], [], "-", lw=0.8, color="#ffca28", zorder=4)
        ax.legend(loc="lower left", fontsize=7.5, framealpha=0.6)
        pad = 0.12
        self.bounds = [min(xs) - pad, max(xs) + pad, min(ys) - pad, max(ys) + pad]
        ax.set_xlim(self.bounds[0], self.bounds[1])
        ax.set_ylim(self.bounds[2], self.bounds[3])

    def _build_speed(self):
        ax = self.ax_spd
        ax.set_title("Speed", loc="left")
        ax.set_xlabel("run time [s]")
        ax.set_ylabel("measured [m/s]", color="#ef5350")
        ax.grid(alpha=0.15)
        ax.set_facecolor("#0b0f12")
        self.meas_line, = ax.plot([], [], color="#ef5350", lw=1.6, label="measured (camera)")
        ax.set_ylim(0, 0.35)
        self.ax_cmd = ax.twinx()
        self.ax_cmd.set_ylabel("motor command", color="#66bb6a")
        self.cmd_line, = self.ax_cmd.step([], [], where="post", color="#66bb6a", lw=1.1,
                                          alpha=0.8, label="commanded (RPP v)")
        self.ax_cmd.set_ylim(0, V_MAX_MOTOR * 1.15)
        self.wp_marks = []
        ax.legend(handles=[self.meas_line, self.cmd_line], loc="upper left", fontsize=7.5,
                  framealpha=0.6)

    # --- state helpers ---------------------------------------------------------
    def _zumo_state(self):
        """(colour, text) of the ZUMO chip: is the robot itself still talking?"""
        r, now = self.run, self.now
        if now - r.last_serial_t < self.ZUMO_FRESH_S:
            return self.C_OK, "ZUMO online (USB)"
        if r.last_tm_t is not None and now - r.last_tm_t < self.ZUMO_FRESH_S:
            return self.C_OK, "ZUMO online"
        pico_alive = r.pico is not None and now - r.pico[0] < PICO_LOST_S
        if pico_alive and r.zumo_can_t is not None and now - r.zumo_can_t < 3.0:
            return self.C_WARN, "ZUMO on CAN, no data"
        last = max([x for x in (r.last_tm_t, r.zumo_can_t) if x is not None]
                   + ([r.last_serial_t] if r.last_serial_t > 0 else []), default=None)
        if last is None:
            return self.C_IDLE, "ZUMO not heard yet"
        return self.C_BAD, f"ZUMO SILENT {now - last:.0f} s"

    def _zumo_online(self):
        return self._zumo_state()[0] == self.C_OK

    def _route_running(self):
        r = self.run
        if r.last_tm_t is not None and self.now - r.last_tm_t < 3.0:
            return r.tm_running_now and r.tm_route_now != ROUTE_STRIP
        return r.started_t is not None and r.finished_t is None and self._zumo_online()

    def _strip_running(self):
        lv = self.run.strip_live
        return lv is not None and lv["phase"] in (1, 2, 3) and \
            (not self.live or self.now - lv["t"] < STRIP_LIVE_STALE_S)

    def _mode_colour(self, mode):
        m = mode.upper()
        if "LOST" in m or "NO CAN" in m:
            return self.C_BAD
        if "STRIP" in m:
            return self.C_STRIP
        if "DONE" in m or "REACHED" in m or "PARKED" in m:
            return self.C_OK
        if "WAIT" in m or "STOP" in m:
            return self.C_IDLE
        return self.C_INFO

    # --- updates -------------------------------------------------------------
    def _key(self, ev):
        if ev.key == "r":
            self.run.reset()
        elif ev.key == "q":
            plt.close(self.fig)

    def _drain(self):
        while True:
            try:
                t, line = self.lines.get_nowait()
            except queue.Empty:
                return
            self.now = max(self.now, t)
            if self.t_first is None:
                self.t_first = t
            if line.startswith("[status:"):
                source, _, text = line[8:].partition("] ")
                self.status[source] = text
                continue
            n_before = len(self.run.trail)
            self.run.feed(t, line)
            if self.csv and len(self.run.trail) > n_before:
                tt, x, y, v = self.run.trail[-1]
                self.csv.writerow([f"{self.run.rel(tt):.3f}", x, y, self.run.pose[2],
                                   self.run.target, f"{v:.4f}", self.run.mode, self.run.route])

    def update(self, _frame=None):
        # One bad message must not freeze the window: report it and keep drawing.
        try:
            self._update()
        except Exception as e:                      # noqa: BLE001 (keep the GUI alive)
            print(f"[dashboard] update error: {e!r}")
        return ()

    def _update(self):
        self._drain()
        if self.live:
            self.now = time.monotonic()
        r = self.run
        self._update_header()
        self._update_map()
        t_end = r.elapsed(self.now)
        self._update_speed(t_end)
        self.info.set_text(self._info_text(t_end))
        self.events_text.set_text(self._events_text())
        state, colour = self._strip_state_line()
        self.strip_state.set_text(state)
        self.strip_state.set_color(colour)
        self.strip_text.set_text(self._strip_table())
        if self.link:
            text, colour = self._hint()
            self.hint_text.set_text(text)
            self.hint_text.set_color(colour)
        self.status_line.set_text("   ".join(f"[{k}] {v}" for k, v in self.status.items())[-170:])

    def _update_header(self):
        r = self.run
        if r.pico is None:
            self._set_chip("pico", "PICO searching", self.C_IDLE, 22)
        else:
            age = self.now - r.pico[0]
            hb = r.pico[1]
            if self.live and age > PICO_LOST_S:
                self._set_chip("pico", f"PICO LOST {age:.0f} s", self.C_BAD, 22)
            elif not hb.get("can_ok"):
                self._set_chip("pico", "PICO  CAN NOT OK", self.C_BAD, 22)
            elif hb.get("eflg", 0) & 0x20:
                self._set_chip("pico", "PICO CAN BUS-OFF", self.C_BAD, 22)
            elif hb.get("ovr", 0) > 0:          # frames lost: read too late (code)
                self._set_chip("pico", f"PICO CAN overflow {hb['ovr']}", self.C_BAD, 22)
            elif hb.get("tec", 0) or hb.get("rec", 0):   # garbled bits: wiring / module
                self._set_chip("pico", f"PICO CAN err T{hb['tec']} R{hb['rec']}",
                               self.C_WARN, 22)
            else:
                self._set_chip("pico", f"PICO {hb.get('rssi', '?')} dBm  CAN ok",
                               self.C_OK, 22)
        # Camera feed as the Pico sees it (heartbeat): packets/s and longest gap.
        # A long gap HERE = camera / Wi-Fi problem, not CAN or the Zumo.
        hb = r.pico[1] if r.pico else {}
        if "cam" not in hb:
            self._set_chip("cam", "CAM ?", self.C_IDLE, 18)
        else:
            gap, pkts, seen = hb.get("cam_gap", 0), hb.get("cam", 0), hb.get("cam_seen", 0)
            colour = (self.C_BAD if pkts == 0 or gap > 500 else
                      self.C_WARN if gap > 250 or seen < pkts else self.C_OK)
            self._set_chip("cam", f"CAM {pkts}/s gap {gap}ms", colour, 18)
        colour, text = self._zumo_state()
        self._set_chip("zumo", text, colour, 22)
        tones = {True: ("TONES ON", self.C_OK), False: ("TONES OFF", self.C_IDLE),
                 None: ("TONES ?", self.C_IDLE)}[r.tones_on]
        self._set_chip("tones", *tones, 12)
        stale = colour == self.C_BAD
        mode = r.mode + (" (last known)" if stale else "")
        self._set_chip("mode", mode, self.C_IDLE if stale else self._mode_colour(r.mode), 30)

    def _update_map(self):
        r = self.run
        # waypoint colours: green = reached, amber = current target
        running = r.started_t is not None and r.finished_t is None
        colours = []
        for i in range(1, len(r.waypoints) + 1):
            if i in r.reached:
                colours.append("#43a047")
            elif running and i == r.target:
                colours.append("#ffb300")
            else:
                colours.append("#3a444b")
        self.wp_dots.set_facecolors(colours)

        # current route: start -> waypoints still to drive
        if r.started_t is not None and r.start_xy:
            if r.route == "FULL":
                pts = [r.start_xy] + list(r.waypoints)
            elif r.route == "BARN":
                pts = [r.start_xy, r.waypoints[-1]]
            else:
                pts = [r.start_xy, r.waypoints[0]]
            self.active.set_data([p[0] for p in pts], [p[1] for p in pts])
        else:
            self.active.set_data([], [])

        if len(r.trail) > 1:
            pts = np.array([(x, y) for _, x, y, _ in r.trail])
            segs = np.stack([pts[:-1], pts[1:]], axis=1)
            self.trail.set_segments(segs)
            self.trail.set_array(np.array([v for *_, v in r.trail[1:]]))
            self.trail.set_clim(0, max(0.3, r.top_speed))
        else:
            self.trail.set_segments([])

        if r.pose:
            x, y, h = r.pose
            self.robot.set_data([x], [y])
            # grey robot = position is old (Zumo silent)
            self.robot.set_color("#29b6f6" if self._zumo_state()[0] != self.C_BAD else "#607d8b")
            a = math.radians(h)
            self.nose.set_offsets([[x, y]])
            self.nose.set_UVC([0.07 * math.cos(a)], [0.07 * math.sin(a)])
            self._keep_in_view(x, y)
            if r.L and r.started_t is not None:
                self.look.set_data([r.L[0]], [r.L[1]])
                self.look_line.set_data([x, r.L[0]], [y, r.L[1]])
        if r.started_t is None:
            self.look.set_data([], [])
            self.look_line.set_data([], [])

    def _update_speed(self, t_end):
        r = self.run
        if r.speed:
            self.meas_line.set_data([r.rel(t) for t, _ in r.speed], [v for _, v in r.speed])
            self.ax_spd.set_ylim(0, max(0.35, r.top_speed * 1.2))
        else:
            self.meas_line.set_data([], [])
        if r.cmd:
            ct = [r.rel(t) for t, _ in r.cmd] + [t_end]
            cv = [v for _, v in r.cmd] + [r.cmd[-1][1]]
            self.cmd_line.set_data(ct, cv)
        else:
            self.cmd_line.set_data([], [])
        for m in self.wp_marks:
            m.remove()
        self.wp_marks = [self.ax_spd.axvline(r.rel(t), color="#43a047", lw=0.8, alpha=0.6)
                         for t in r.reached.values()]
        self.ax_spd.set_xlim(max(0.0, t_end - HISTORY_S), max(10.0, t_end + 1.0))

    def _hint(self):
        """(text, colour) next to the buttons: what to do now."""
        r = self.run
        if self.hint and self.now - self.hint[0] < self.HINT_S:
            return self.hint[1], self.hint[2]
        if self.link and not self.link.ip:
            return "Waiting for the Pico heartbeat (PC on the same Wi-Fi? firewall?)", self.C_WARN
        colour, _ = self._zumo_state()
        if colour == self.C_BAD:
            return ("Zumo not talking: check its power switch and the CAN wires, "
                    "then reset it"), "#ef9a9a"
        if colour == self.C_WARN:
            return "Pico hears the Zumo on CAN but gets no telemetry", "#ffcc80"
        if self._strip_running():
            return "Measuring the strip...  STOP cancels", "#ce93d8"
        if self._route_running():
            return "Route running  ·  STOP stops it  ·  tones work after 3 s", "#90caf9"
        return ("Ready  ·  START = route  ·  MEASURE STRIP = measure the strip "
                "under the robot"), "#a5d6a7"

    def _info_text(self, t_run):
        r = self.run
        n_wp = len(r.waypoints)
        avg = r.distance / t_run if t_run > 0 else 0.0
        mins, secs = divmod(t_run, 60)
        nxt = "-" if r.started_t is None or r.finished_t or not r.target else \
              ("barn" if r.target == n_wp else str(r.target))
        lines = [
            f"RUN TIME  {int(mins):02d}:{secs:05.2f}",
            f"ROUTE     {ROUTE_TEXT.get(r.route, r.route)}",
            f"WAYPOINTS {len(r.reached)}/{n_wp}   next: {nxt}",
            f"SPEED     {r.v_now:5.3f} m/s",
            f"          top {r.top_speed:5.3f}  avg {avg:5.3f}",
            f"COMMAND   {r.cmd[-1][1]:.0f}" if r.cmd else "COMMAND   -",
            f"DISTANCE  {r.distance:5.2f} m",
        ]
        if r.pose:
            lines.append(f"POSE      x {r.pose[0]:+.3f}  y {r.pose[1]:+.3f}")
            lines.append(f"          heading {r.pose[2]:+6.1f} deg")
        if r.offpath:
            lines.append("          OFF PATH")
        return "\n".join(line[:40] for line in lines)

    def _events_text(self):
        r = self.run
        lines = [f"{self._clock(t)} {e}"[:41] for t, e in list(r.events)[-7:]] or ["(nothing yet)"]
        if r.reached:
            lines += ["", "SPLITS  wp   time    leg"]
            prev, rows = r.started_t, []
            for n in sorted(r.reached):
                t = r.reached[n]
                rows.append(f"        {n:>2} {r.rel(t):6.1f}s {t - prev:5.1f}s")
                prev = t
            lines += rows[-4:]
        return "\n".join(lines)

    def _clock(self, t):
        """Session clock mm:ss for the event list (same time base for every source)."""
        if self.t_first is None:
            self.t_first = t
        m, s = divmod(max(0.0, t - self.t_first), 60)
        return f"{int(m):02d}:{s:04.1f}"

    def _strip_state_line(self):
        """(text, colour) of the big line in the strip panel."""
        text = self._strip_state()
        lv = self.run.strip_live
        if "no answer" in text or (lv and lv.get("status") == 3):
            return text, "#ef9a9a"
        if lv and lv["phase"] == 4 and lv.get("status") == 0:
            return text, "#a5d6a7"
        if lv and lv["phase"] == 4:
            return text, "#ffcc80"
        if self._strip_running():
            return text, "#ce93d8"
        return text, "#e6edf0"

    def _strip_table(self):
        r = self.run
        lines = [" seq  status       total     time    side 1   side 2   side 3   side 4"]
        # The measurement in progress: sides finished so far.
        lv = r.strip_live
        if lv and lv["phase"] != 4 and r.strip_sides.get(lv["seq"]):
            done = r.strip_sides[lv["seq"]]
            cells = "".join(f"{done[k]:8.1f} " if k in done else "     ... "
                            for k in range(1, STRIP_N_SIDES + 1))
            lines.append(f" {lv['seq']:3d}  measuring {sum(done.values()):8.1f}        -  {cells}")
        if not r.strips and len(lines) == 1:
            lines.append("  no results yet: the robot blinks 3x, measures each side of the")
            lines.append("  square, turns 90 deg at each corner; lengths in mm appear here")
        for s in list(r.strips)[-4:][::-1]:              # newest first
            no_dist = s["status"] == 2                   # NO_STRIP: nothing measured
            dist = "       -" if no_dist else f"{s['distance_mm']:8.1f}"
            dur = "     -" if no_dist else f"{s['duration_ms'] / 1000:5.1f}s"
            sides = s.get("sides") or []
            cells = "".join(f"{sides[k]:8.1f} " if k < len(sides) else "       - "
                            for k in range(STRIP_N_SIDES))
            lines.append(f" {s['seq']:3d}  {STRIP_STATUS.get(s['status'], '?'):9s} "
                         f"{dist}  {dur}  {cells}")
        return "\n".join(lines)

    def _strip_state(self):
        """One line: what the strip measurement is doing right now."""
        r, lv = self.run, self.run.strip_live
        sent = r.strip_sent_t
        if lv is None or (sent is not None and sent > lv["t"]):
            if sent is not None and self.now - sent < 5.0:
                return "STATE  command sent, waiting for the Zumo..."
            if sent is not None:
                return "STATE  no answer from the Zumo (CAN? busy? STOP + retry)"
            return "STATE  waiting  (place the Zumo on the strip, press MEASURE STRIP)"
        leds = "".join("●" if lv["mask"] >> i & 1 else "○" for i in range(5))
        if lv["phase"] == 4:
            if "status" in lv:
                st = STRIP_STATUS.get(lv["status"], "?")
                n = lv.get("side", 0)
                return (f"STATE  #{lv['seq']} RESULT {st}  total {lv['distance_mm']:.1f} mm"
                        + (f"  ({n} of {STRIP_N_SIDES} sides)" if n else ""))
            return f"STATE  #{lv['seq']} done  {lv['distance_mm']:.1f} mm (result coming)"
        stale = self.live and self.now - lv["t"] > STRIP_LIVE_STALE_S
        side = f"side {lv.get('side', 1)}/{STRIP_N_SIDES}"
        if lv["phase"] == 5:
            return (f"STATE  #{lv['seq']} {side} done, turning at the corner"
                    + (f"  (silent {self.now - lv['t']:.0f} s)" if stale else ""))
        return (f"STATE  #{lv['seq']} {side} {STRIP_PHASES.get(lv['phase'], '?')}  "
                f"{lv['distance_mm']:7.1f} mm  {leds}"
                + (f"  (silent {self.now - lv['t']:.0f} s)" if stale else ""))

    def _keep_in_view(self, x, y):
        b, m = self.bounds, 0.1
        grow = False
        if x < b[0] + m: b[0], grow = x - m, True
        if x > b[1] - m: b[1], grow = x + m, True
        if y < b[2] + m: b[2], grow = y - m, True
        if y > b[3] - m: b[3], grow = y + m, True
        if grow:
            self.ax_map.set_xlim(b[0], b[1])
            self.ax_map.set_ylim(b[2], b[3])

    def close(self):
        if self.csv:
            self.csv_file.close()


def main():
    ap = argparse.ArgumentParser(description="Live dashboard for the Zumo waypoint follower")
    ap.add_argument("--port", default="COM7", help="Zumo serial port (default COM7)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--replay", help="play back a saved log instead of the serial port")
    ap.add_argument("--rate", type=float, default=1.0, help="replay speed (2 = twice as fast)")
    ap.add_argument("--udp-port", type=int, default=UDP_PORT,
                    help=f"UDP port for Wi-Fi frames (default {UDP_PORT})")
    ap.add_argument("--wifi-only", action="store_true", help="don't open the serial port")
    ap.add_argument("--no-wifi", action="store_true", help="don't listen for Wi-Fi frames")
    ap.add_argument("--pico-ip", help="Pico 2 W IP for START/STOP (default: from its heartbeat)")
    ap.add_argument("--device", default=DEVICE,
                    help=f"our Pico's \"dev\" tag, zumo + marker id (default {DEVICE})")
    ap.add_argument("--strip-max-mm", type=int, default=STRIP_MAX_MM,
                    help=f"MEASURE STRIP: stop after this distance (default {STRIP_MAX_MM}, "
                         "0 = Zumo default)")
    ap.add_argument("--strip-timeout", type=int, default=STRIP_TIMEOUT_S,
                    help=f"MEASURE STRIP: stop after this many s (default {STRIP_TIMEOUT_S}, "
                         "0 = Zumo default)")
    ap.add_argument("--strip-speed", type=int, default=STRIP_SPEED,
                    help="MEASURE STRIP: speed in motor units, 800-3000 (default 0 = Zumo "
                         "default STRIP_SPEED)")
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    ap.add_argument("--zumo-c", default=str(ZUMO_C), help="ZumoCAN.c to read the waypoints from")
    args = ap.parse_args()

    if args.list:
        from serial.tools import list_ports
        for p in list_ports.comports():
            print(f"{p.device:8s} {p.description}")
        return

    lines: queue.Queue = queue.Queue()
    stop = threading.Event()
    csv_path = None
    log = None
    link = None
    threads = []
    if args.replay:
        threads.append(threading.Thread(target=replay_reader,
                                        args=(args.replay, args.rate, lines, stop), daemon=True))
        title = f"Zumo dashboard - replay {Path(args.replay).name}"
    else:
        if args.wifi_only and args.no_wifi:
            ap.error("--wifi-only and --no-wifi together leave no data source")
        LOG_DIR.mkdir(exist_ok=True)
        stamp = f"{datetime.now():%Y%m%d_%H%M%S}"
        csv_path = LOG_DIR / f"zumo_{stamp}.csv"
        log = SessionLog(LOG_DIR / f"zumo_{stamp}.log")
        sources = []
        if not args.wifi_only:
            threads.append(threading.Thread(target=serial_reader,
                                            args=(args.port, args.baud, lines, stop, log),
                                            daemon=True))
            sources.append(args.port)
        if not args.no_wifi:
            link = PicoLink(lines, log, device=args.device, pico_ip=args.pico_ip)
            threads.append(threading.Thread(target=udp_reader,
                                            args=(args.udp_port, lines, stop, log, link),
                                            daemon=True))
            threads.append(threading.Thread(target=link.hello_loop, args=(stop,), daemon=True))
            sources.append(f"Wi-Fi UDP {args.udp_port}")
        title = f"Zumo dashboard - {' + '.join(sources)}"
        print(f"Saving to {log.path}")
        if not args.no_wifi:
            print(f"Wi-Fi senders must send to {local_ip()}:{args.udp_port} (UDP)")

    run = Run(load_waypoints(Path(args.zumo_c)), device=args.device)
    strip_file = None
    if not args.replay:
        # Every strip result, one row each (also printed in the console).
        strip_path = LOG_DIR / f"strips_{stamp}.csv"
        strip_file = open(strip_path, "w", newline="", encoding="utf-8")
        strip_writer = csv.writer(strip_file)
        strip_writer.writerow(["time", "seq", "status", "total_mm", "duration_ms", "sides"]
                              + [f"side{k}_mm" for k in range(1, STRIP_N_SIDES + 1)]
                              + ["exit_sensors_last"])
        print(f"Strip results go to {strip_path}")

        def save_strip(s):
            sensors = " ".join(str(i + 1) for i in range(5) if s["exit_mask"] >> i & 1)
            status_txt = STRIP_STATUS.get(s["status"], str(s["status"]))
            sides = s.get("sides") or []
            cells = [f"{sides[k]:.1f}" if k < len(sides) else "" for k in range(STRIP_N_SIDES)]
            strip_writer.writerow([f"{datetime.now():%H:%M:%S}", s["seq"], status_txt,
                                   f"{s['distance_mm']:.1f}", s["duration_ms"],
                                   len(sides) or s.get("n_sides", 0)] + cells + [sensors])
            strip_file.flush()
            print(f"STRIP #{s['seq']}: {status_txt} total {s['distance_mm']:.1f} mm in "
                  f"{s['duration_ms']} ms  sides: "
                  + (", ".join(f"{v:.1f}" for v in sides) or "-"))
        run.strip_csv = save_strip

    strip_settings = {"max_mm": args.strip_max_mm, "timeout_s": args.strip_timeout,
                      "speed": args.strip_speed}
    dash = Dashboard(run, lines, live=not args.replay, title=title, csv_path=csv_path,
                     link=link, strip_settings=strip_settings)
    for th in threads:
        th.start()
    _anim = FuncAnimation(dash.fig, dash.update, interval=100, cache_frame_data=False)
    try:
        plt.show()
    finally:
        stop.set()
        dash.close()
        if log:
            log.close()
        if strip_file:
            strip_file.close()


if __name__ == "__main__":
    sys.exit(main())
