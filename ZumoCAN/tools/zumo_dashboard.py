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
  * WI-FI : the Pico 2 W link and the strip measurements
  * START / STOP buttons: start the route or stop the Zumo from the PC

Data sources (live mode uses both at the same time):
  * USB serial (COM7): the Zumo's full log (most detail, needs the cable)
  * Wi-Fi: the Pico 2 W forwards the Zumo telemetry (CAN 0x203/0x204) to UDP
    port 5001 on this PC, so the Zumo can drive without a cable. When the
    cable is also connected, the serial log is used and the Wi-Fi copy ignored.

Path of a START click:
  dashboard --UDP 5002--> Pico 2 W --CAN 0x210--> Zumo (same as pressing button A)
Tones (no dashboard needed): Pico microphone --CAN 0x201--> Zumo
  tone A 1000 Hz -> straight to the barn and park, tone B 1600 Hz -> waypoint 1

Usage (from this folder):
  python zumo_dashboard.py                    # live: COM7 + Wi-Fi UDP 5001
  python zumo_dashboard.py --wifi-only        # robot not plugged in: Wi-Fi only
  python zumo_dashboard.py --port COM5        # other serial port
  python zumo_dashboard.py --pico-ip 192.168.1.40   # if the heartbeat never arrives
  python zumo_dashboard.py --list             # show the serial ports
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
                6 parking 7 done
        route : 0 full 1 barn (tone A) 2 waypoint 1 (tone B)
        flags : bit0 running, bit1 position valid, bit2 finished, bits 4-7 run number
    {"dev":"zumo15","type":"tone","tone":1,"event":5,"strength":900}   tone 0 = ended
    {"dev":"zumo15","type":"ack","cmd":"start","id":7,"can":1}          can 0 = no CAN ACK
    {"dev":"zumo15","type":"strip","seq":17,"status":0,"distance_01mm":12345,
     "duration_ms":850,"exit_mask":5}                                   (also accepted without "dev")
  PC -> Pico, UDP port 5002 (the Pico's IP comes from its heartbeat):
    {"dev":"zumo15","cmd":"start","id":7}   {"dev":"zumo15","cmd":"stop","id":8}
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
from collections import deque
from datetime import datetime
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation
from matplotlib.collections import LineCollection
from matplotlib.widgets import Button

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
              "MARKER LOST (stopped)", "NO CAN DATA (stopped)", "PARKING at the barn", "DONE"]
ROUTE_NAMES = {0: "FULL", 1: "BARN", 2: "WP1"}
ROUTE_TEXT = {"FULL": "full route", "BARN": "straight to the barn (tone A)",
              "WP1": "straight to waypoint 1 (tone B)"}
TONE_TEXT = {1: "Tone A (1000 Hz) heard -> barn", 2: "Tone B (1600 Hz) heard -> waypoint 1"}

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
        self.events = deque(maxlen=7)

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
            return
        if not line.startswith("["):
            self.last_serial_t = t        # the USB cable is delivering the full log
        if line.strip() == "Started":
            self.start(t, "")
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
        if not ours or kind not in ("strip", "heartbeat", "zumo", "tone", "ack"):
            self.wifi_ignored += 1
            return
        self.wifi_frames += 1
        try:
            if kind == "heartbeat":
                # Pico 2 W alive message (every second): shown in the WI-FI panel,
                # not as an event (it would flood the event list).
                self.pico = (t, msg)
            elif kind == "zumo":
                self.zumo_telemetry(t, msg)
            elif kind == "tone":
                if int(msg["tone"]) in TONE_TEXT:
                    self.event(t, TONE_TEXT[int(msg["tone"])])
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
            }
        except (KeyError, TypeError, ValueError):
            self.event(t, "Wi-Fi: strip message with missing fields")
            return
        if any(o["seq"] == s["seq"] and t - o["t"] < STRIP_DUP_S for o in self.strips):
            return                                     # repeat of the same measurement
        self.strips.append(s)
        status = STRIP_STATUS.get(s["status"], f"?{s['status']}")
        self.event(t, f"Strip #{s['seq']} {status}" +
                   (f" {s['distance_mm']:.1f} mm" if s["status"] == 0 else ""))

    def zumo_telemetry(self, t, m):
        """Zumo state forwarded by the Pico (CAN 0x203 + 0x204, see the contract).
        Used only when the USB cable is not delivering the full log."""
        self.wifi_zumo += 1
        self.last_tm_t = t
        if t - self.last_serial_t < SERIAL_FRESH_S:
            return
        flags = int(m["flags"])
        running, pos_ok, finished = flags & 1, flags & 2, flags & 4
        run_id = flags >> 4
        run_s = int(m["run_ds"]) / 10.0
        x, y, hdg = int(m["x_mm"]) / 1000.0, int(m["y_mm"]) / 1000.0, int(m["hdg10"]) / 10.0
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
        self.events.append((self.rel(t), text))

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

    def command(self, name):
        """START / STOP button: 3 copies with the same id (UDP can lose one; the Pico
        and the Zumo act on it once)."""
        if not self.ip:
            status(self.out, "pico", f"{name.upper()} not sent: Pico not found yet "
                                     "(no heartbeat: same Wi-Fi? firewall?)")
            return
        with self.lock:
            self.cmd_id = self.cmd_id % 255 + 1
            cid = self.cmd_id
        ok = all(self._send({"cmd": name, "id": cid}) for _ in range(3))
        t = time.monotonic()
        line = f"{CMD_PREFIX}{name.upper()} (id {cid}) to {self.ip}" + ("" if ok else " FAILED")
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
    def __init__(self, run: Run, lines: queue.Queue, live: bool, title: str, csv_path=None,
                 link: PicoLink = None):
        self.run, self.lines, self.live, self.link = run, lines, live, link
        self.now = 0.0
        self.csv = None
        if csv_path:
            self.csv_file = open(csv_path, "w", newline="", encoding="utf-8")
            self.csv = csv.writer(self.csv_file)
            self.csv.writerow(["time_s", "x_m", "y_m", "heading_deg", "target_waypoint",
                               "speed_mps", "mode", "route"])
        self.status = {}              # source -> latest status text

        plt.style.use("dark_background")
        self.fig = plt.figure(figsize=(14, 9))
        self.fig.canvas.manager.set_window_title(title)
        # top=0.90 leaves room for the suptitle above the map title; the strip
        # panel is taller so its rows + the status lines fit without overlapping.
        gs = self.fig.add_gridspec(3, 2, width_ratios=[1.25, 1], height_ratios=[1, 1.1, 0.95],
                                   left=0.05, right=0.97, top=0.90,
                                   bottom=0.11 if link else 0.05,   # room for the buttons
                                   wspace=0.18, hspace=0.3)
        self.ax_map = self.fig.add_subplot(gs[:, 0])
        self.ax_spd = self.fig.add_subplot(gs[0, 1])
        self.ax_info = self.fig.add_subplot(gs[1, 1])
        self.ax_strip = self.fig.add_subplot(gs[2, 1])
        self.ax_strip.axis("off")
        self.strip_text = self.ax_strip.text(0.0, 1.0, "", va="top", ha="left",
                                             family="monospace", fontsize=9.5,
                                             transform=self.ax_strip.transAxes)
        self.fig.suptitle("Zumo waypoint following", fontsize=15, fontweight="bold", y=0.97)
        self._build_map()
        self._build_speed()
        self.ax_info.axis("off")
        # Two columns: run figures + events on the left, waypoint splits on the right.
        self.info = self.ax_info.text(0.0, 1.0, "", va="top", ha="left",
                                      family="monospace", fontsize=10,
                                      transform=self.ax_info.transAxes)
        self.info_right = self.ax_info.text(0.70, 1.0, "", va="top", ha="left",
                                            family="monospace", fontsize=10,
                                            transform=self.ax_info.transAxes)
        self.fig.canvas.mpl_connect("key_press_event", self._key)
        if link:
            self._build_buttons()

    # --- static parts ---------------------------------------------------------
    def _build_buttons(self):
        """START / STOP: sent over Wi-Fi to the Pico, which passes them to the Zumo
        on CAN (START = same as button A: the full route)."""
        ax_start = self.fig.add_axes([0.05, 0.02, 0.10, 0.05])
        ax_stop = self.fig.add_axes([0.16, 0.02, 0.10, 0.05])
        self.btn_start = Button(ax_start, "START", color="#2e7d32", hovercolor="#43a047")
        self.btn_stop = Button(ax_stop, "STOP", color="#c62828", hovercolor="#e53935")
        for b in (self.btn_start, self.btn_stop):
            b.label.set_color("white")
            b.label.set_fontweight("bold")
            b.label.set_fontsize(12)
        self.btn_start.on_clicked(lambda _e: self.link.command("start"))
        self.btn_stop.on_clicked(lambda _e: self.link.command("stop"))
        self.link_text = self.fig.text(0.28, 0.045, "", va="center", fontsize=10,
                                       family="monospace")

    def _build_map(self):
        ax, wps = self.ax_map, self.run.waypoints
        xs, ys = zip(*wps)
        ax.set_title("Field  (camera coordinates, m)")
        ax.set_aspect("equal")
        ax.grid(alpha=0.2)
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        self.route, = ax.plot(xs, ys, "--", color="0.55", lw=1.2, label="planned route")
        # The route the Zumo is driving now (from where it started, or from where a
        # tone redirected it): full route, straight to the barn, or to waypoint 1.
        self.active, = ax.plot([], [], "-", color="#4dd0e1", lw=7, alpha=0.3, zorder=1,
                               solid_capstyle="round", label="current route")
        self.wp_dots = ax.scatter(xs, ys, s=140, c=["#444"] * len(wps),
                                  edgecolors="white", linewidths=1.0, zorder=3)
        for i, (x, y) in enumerate(wps, start=1):
            ax.annotate("barn" if i == len(wps) else str(i), (x, y),
                        textcoords="offset points", xytext=(9, 7), fontsize=9)
        self.trail = LineCollection([], cmap="plasma", linewidths=3, zorder=2)
        self.trail.set_clim(0, 0.3)
        ax.add_collection(self.trail)
        cb = self.fig.colorbar(self.trail, ax=ax, fraction=0.035, pad=0.02)
        cb.set_label("driven path: speed [m/s]")
        self.robot, = ax.plot([], [], "o", ms=13, color="#29b6f6", zorder=5, label="Zumo")
        self.nose = ax.quiver([0], [0], [0], [0], color="#29b6f6", angles="xy",
                              scale_units="xy", scale=1, width=0.008, zorder=6)
        self.look, = ax.plot([], [], "x", ms=10, mew=2, color="#ffca28", zorder=5,
                             label="lookahead L")
        self.look_line, = ax.plot([], [], "-", lw=0.8, color="#ffca28", zorder=4)
        ax.legend(loc="lower left", fontsize=8)
        pad = 0.12
        self.bounds = [min(xs) - pad, max(xs) + pad, min(ys) - pad, max(ys) + pad]
        ax.set_xlim(self.bounds[0], self.bounds[1])
        ax.set_ylim(self.bounds[2], self.bounds[3])

    def _build_speed(self):
        ax = self.ax_spd
        ax.set_title("Speed")
        ax.set_xlabel("run time [s]")
        ax.set_ylabel("measured [m/s]", color="#ef5350")
        ax.grid(alpha=0.2)
        self.meas_line, = ax.plot([], [], color="#ef5350", lw=1.8, label="measured (camera)")
        ax.set_ylim(0, 0.35)
        self.ax_cmd = ax.twinx()
        self.ax_cmd.set_ylabel("commanded motor speed", color="#66bb6a")
        self.cmd_line, = self.ax_cmd.step([], [], where="post", color="#66bb6a", lw=1.2,
                                          alpha=0.8, label="commanded (RPP v)")
        self.ax_cmd.set_ylim(0, V_MAX_MOTOR * 1.15)
        self.wp_marks = []
        ax.legend(handles=[self.meas_line, self.cmd_line], loc="upper left", fontsize=8)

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
        self._drain()
        if self.live:
            self.now = time.monotonic()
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
                colours.append("#444")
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

        if self.link:
            self.link_text.set_text(self._link_text())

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

        # speed plot
        t_end = r.elapsed(self.now)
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

        left, right = self._info_text(t_end)
        self.info.set_text(left)
        self.info_right.set_text(right)
        self.strip_text.set_text(self._strip_text())
        return ()

    def _link_text(self):
        """Next to the buttons: can a click reach the Zumo?"""
        r, link = self.run, self.link
        if not link.ip:
            return "Pico 2 W: not found yet - waiting for its heartbeat (same Wi-Fi? firewall?)"
        if r.pico is None:
            return f"Pico 2 W {link.ip} (given with --pico-ip, no heartbeat yet)"
        age = self.now - r.pico[0]
        if age > PICO_LOST_S:
            return f"Pico 2 W {link.ip}: LOST (no heartbeat for {age:.0f} s)"
        if r.last_tm_t is not None and self.now - r.last_tm_t < PICO_LOST_S:
            zumo = "Zumo telemetry ok"
        else:
            zumo = "no Zumo telemetry (Zumo off, or CAN Zumo<->Pico down)"
        return f"Pico 2 W {link.ip}: connected   {zumo}"

    def _strip_text(self):
        r = self.run
        lines = [f"WI-FI   ours: {r.wifi_frames}   other devices: {r.wifi_ignored}"]
        # Pico 2 W heartbeat: proves the Wi-Fi link even before any measurement.
        if r.pico is None:
            lines.append("PICO  no heartbeat yet")
        else:
            t_hb, hb = r.pico
            age = f"  ({self.now - t_hb:.0f} s ago)" if self.live else ""
            lines.append(f"PICO  {hb.get('ip', '?')}  RSSI {hb.get('rssi', '?')} dBm  "
                         f"CAN {'ok' if hb.get('can_ok') else 'NOT OK'}  "
                         f"Zumo msgs {hb.get('zumo', '?')}{age}")
        lines.append("STRIP MEASUREMENTS")
        lines.append(" seq  status     distance    time     sensors 1-5")
        if not r.strips:
            lines.append("  (none received yet)")
        for s in list(r.strips)[-6:][::-1]:              # newest first
            ok = s["status"] == 0
            dist = f"{s['distance_mm']:7.1f} mm" if ok else "      -   "
            dur = f"{s['duration_ms']:5d} ms" if ok else "     - "
            leds = " ".join("●" if s["exit_mask"] >> i & 1 else "○" for i in range(5))
            lines.append(f" {s['seq']:3d}  {STRIP_STATUS.get(s['status'], '?'):9s}  "
                         f"{dist}  {dur}   {leds}")
        # Connection status (serial / Wi-Fi), wrapped so long lines stay inside the panel.
        if self.status:
            lines.append("")
            for src, text in self.status.items():
                lines += textwrap.wrap(f"[{src}] {text}", width=64, subsequent_indent="        ")
        return "\n".join(lines)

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

    def _info_text(self, t_run):
        r = self.run
        n_wp = len(r.waypoints)
        avg = r.distance / t_run if t_run > 0 else 0.0
        mins, secs = divmod(t_run, 60)
        # Left column: keep every line <= 42 characters so it never reaches the
        # SPLITS column at x = 0.70 of the panel.
        nxt = "-" if r.started_t is None or r.finished_t or not r.target else \
              ("barn" if r.target == n_wp else str(r.target))
        lines = [
            f"RUN TIME {int(mins):02d}:{secs:05.2f}",
            f"MODE     {r.mode}{' (OFF PATH)' if r.offpath else ''}"[:42],
            f"ROUTE    {ROUTE_TEXT.get(r.route, r.route)}"[:42],
            f"SPEED    {r.v_now:5.3f} m/s (top {r.top_speed:5.3f}, avg {avg:5.3f})",
            f"COMMAND  {r.cmd[-1][1]:.0f} motor units" if r.cmd else "COMMAND  -",
            f"DISTANCE {r.distance:5.2f} m",
            f"WAYPTS   {len(r.reached)}/{n_wp}   next: {nxt}",
        ]
        if r.pose:
            lines.append(f"POSE     x={r.pose[0]:+.3f} y={r.pose[1]:+.3f} hdg={r.pose[2]:+6.1f}")
        if r.events:
            lines.append("")
            lines.append("EVENTS")
            lines += [f" {t:6.2f}s  {e}"[:42] for t, e in list(r.events)[-5:]]

        # Right column: split times of the last waypoints.
        right = []
        if r.reached:
            right.append("SPLITS")
            right.append(" wp   time    leg")
            prev = r.started_t
            rows = []
            for n in sorted(r.reached):
                t = r.reached[n]
                rows.append(f" {n:>2} {r.rel(t):6.2f}s {t - prev:5.2f}s")
                prev = t
            right += rows[-8:]
        return "\n".join(lines), "\n".join(right)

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

    dash = Dashboard(Run(load_waypoints(Path(args.zumo_c)), device=args.device), lines,
                     live=not args.replay, title=title, csv_path=csv_path, link=link)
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


if __name__ == "__main__":
    sys.exit(main())
