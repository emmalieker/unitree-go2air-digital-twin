#!/usr/bin/env python3
"""
go2_record_actions.py - Record the REAL Go2's joint motion for each action, so the
digital twin can replay real movements instead of hand-made guesses.

What it does
  1. Connects to the dog over Wi-Fi (same library and settings as your action menu)
     and measures how often joint and body data arrive.
  2. Reads the dog's motion mode once ("normal" / "mcf") with the read-only
     motion_switcher CheckMode request (api 1001); it decides the Sport API numbers.
  3. Stands the dog up ("Reset / Stand up from a fall", L2+X).
  4. For every action in RECORD (in that order, REPEATS times): asks you to go
     ahead, sends the action (remote buttons, a Sport API request, a timed walk
     with Move, or a 360 degree turn stopped by the IMU), records joints and body
     state for the action's duration + POST_EXTRA_S, then sends the reset (L2+X)
     and records the stand-up as well (not after walks and turns: the dog is
     still standing, StopMove is sent instead).
  5. Writes one CSV per recording plus a JSON summary (including the motion mode).

RECORD is exhaustive: every remote combo and Sport API action we know of. Rows
that are commented out have NOT been tested on our Go2 Air (firmware V1.1.11).
Not yet tested on our Go2 Air (update after testing on a padded, clear area):
  move   : walking/running/stair/endurance modes (remote) and all Sport API gaits;
           the walk and turn rows (Move)
  stationary (API): Balance stand, Stand up, Rise from sit, Content, Scrape,
           Wiggle hips, Dance 2
  risky  : Front, left, right and back flip, Handstand, Walk upright, Stand out,
           Free jump. Risky rows are also blocked unless ALLOW_RISKY = True, and
           each one needs RISKY_CONFIRM_WORD typed before it is sent.

Safety
  - Only actions listed (not commented out) in RECORD are ever sent.
  - Walk and turn rows are sent only while the dog is standing (sportmodestate
    mode 1) and always end with StopMove.
  - Type 0 + Enter at ANY time = Damping (L2+B, soft e-stop) and stop.
    q + Enter = stop after the current step (dog is reset first). Ctrl+C = stop now
    (neutral frames, no damping).
  - Clear area (about 2 m), nobody near the dog, physical remote in hand, Unitree
    app closed (only one connection at a time).

Inputs   : the dog (rt/lf/lowstate, rt/lf/sportmodestate); your Enter / 0 / s / q.
Outputs  : OUT_DIR/<action>_<n>.csv and reset_after_<action>_<n>.csv with columns
           t_s (0 = button press), wall_time, mode, body_height, pos_x/y/z,
           roll/pitch/yaw, then q_, dq_, tau_ for 12 motors (Unitree order
           FR, FL, RR, RL x hip, thigh, calf), foot_force_FR..RL,
           foot_pos_<leg>_x/y/z (foot position in the body frame, m) and
           joint_new (1 = this row holds a fresh joint sample). One row per body-
           state message (about 20 Hz); joint columns are filled only on rows
           with a fresh joint sample (the Air streams lowstate at about 1 Hz);
           OUT_DIR/<name>_angles_deg.csv: readable copy for sharing (time, body
           height in cm, tilt and 12 joint angles in degrees, plain column names);
           OUT_DIR/summary_<timestamp>.json (data rates, rows per file, failed flag).
           Failed recordings: if an action shows no motion (body height, roll/pitch,
           yaw and travel all below the FAIL_* master values), its two CSVs are saved
           as FAIL_PREFIX + name (e.g. failed4Go2Air_back_flip_1.csv), and so is the
           stand-up recorded after it. Stand-ups are never tested on their own: from
           standing they always show no motion.
Limits   : data rate depends on the dog's Wi-Fi stream (measured at start);
           the Go2 Air gives READ-ONLY joint data, nothing here moves single joints.
Requires : unitree_webrtc_connect (same environment as your other Go2 scripts).
Run      : python go2_record_actions.py      (try it on the twin first:
           bash run_with_twin.sh go2_record_actions.py)

Author: Emma L. D. Lieker, 2026-12-18, Version 1.5.0
"""

# =============================================================================
# MASTER VALUES  (edit only this block; everything below derives from it)
# =============================================================================
CONN_METHOD    = "LocalSTA"              # "LocalSTA" (home Wi-Fi) or "LocalAP"
ROBOT_IP       = None                    # None = auto-discover; or "192.168.x.y"
SERIAL_NUMBER  = None                    # optional, if several robots are on the network
DISCOVERY_S    = 3

# Actions to record, in this order. Comment out a line to skip it; move lines to
# reorder. (label, how, class, duration_s)
#   how       : list of remote buttons, e.g. ["R1", "B"]
#               | "api:<SPORT_ID name>"            Sport API request
#               | ("move", vx, vy, yaw_rate)       walk with Move for duration_s (m/s, rad/s)
#               | ("turn", +1 or -1)               360 deg turn left / right, IMU stop
#   class     : "stationary" | "move" | "risky" | "freeze"  (shown in the plan; risky
#               rows need ALLOW_RISKY = True and the typed word)
#   duration_s: time the dog needs to finish after the press (walk: how long it walks;
#               turn: ignored, TURN_DEG / TURN_YAW_RATE is used); None = UNMEASURED_S
# Commented-out rows: NOT yet tested on our Go2 Air.
RECORD = [
    # --- stationary (tested on our Go2 Air) ----------------------------------------
    # ("Sit Down",                ["R1", "B"], "stationary", 1.0),
    # ("Shake Hands",             ["R2", "B"], "stationary", 4.0),
    # ("Greet",                   ["L1", "A"], "stationary", 7.0),
    # ("Love",                    ["R2", "Y"], "stationary", 5.5),
    # ("Stretch",                 ["R2", "A"], "stationary", 4.0),
    # ("Locking Posture / prone", ["L2", "A"], "stationary", 1.0),
    # ("Damping",                 ["L2", "B"], "stationary", 2.0),   # legs go limp, dog sinks down
    # --- move (tested on our Go2 Air) ---------------------------------------------
    #("Dance",                     ["L1", "B"], "move",      20.0),   # 20 s window: the 12 s recording (2026-12-03) was cut mid-dance
    # ("Pounce",                  ["R1", "X"], "move",       3.0),   # recorded 2026-12-03
    # ("Jump Forward",            ["R1", "A"], "move",       3.0),
    # --- stationary, Sport API (NOT yet tested) ------------------------------------
    # ("Balance stand",           "api:BalanceStand", "stationary", None),
    # ("Stand up (API)",          "api:StandUp",      "stationary", None),
    #("Rise from sit",           "api:RiseSit",      "stationary", None),
    # ("Content",                 "api:Content",      "stationary", None),
    #("Scrape",                  "api:Scrape",       "stationary", None),
    #("Wiggle hips",             "api:WiggleHips",   "stationary", None),
    # ("Dance 2",                 "api:Dance2",       "stationary", None),
    # --- move: walking and turning with Move (NOT yet tested) ----------------------
    # ("Walk forward",            ("move",  0.3, 0.0, 0.0), "move", 2.0),
    # ("Walk back",               ("move", -0.2, 0.0, 0.0), "move", 1.5),
    # ("Turn left 360",           ("turn", +1),             "move", None),
    # ("Turn right 360",          ("turn", -1),             "move", None),
    # --- move: remote modes and Sport API gaits (NOT yet tested) -------------------
    # ("Running Mode",            ["L2", "Start"],    "move", 1.0),
    # ("Stair Climbing Mode 1",   ["Right", "Start"], "move", 1.0),
    # ("Stair Climbing Mode 2",   ["Left", "Start"],  "move", 1.0),
    # ("Endurance Mode",          ["L1", "Select"],   "move", 1.0),
    #("Wallow / roll over",      "api:Wallow",       "move", None),
    #("Moon walk",               "api:MoonWalk",     "move", None),
    # ("Cross step",              "api:CrossStep",    "move", None),
    # ("Bound",                   "api:Bound",        "move", None),
    # --- risky: ALLOW_RISKY + typed word; padded clear area only (NOT yet tested) --
    #("Front flip",              "api:FrontFlip",    "risky", None),
    #("Left flip",               "api:LeftFlip",     "risky", None),
    #("Right flip",              "api:RightFlip",    "risky", None),
    #("Back flip",               "api:BackFlip",     "risky", None),
    #("Handstand",               "api:HandStand",    "risky", None),
    ("Walk upright",            "api:WalkUpright",  "risky", None),
    # ("Stand out",               "api:StandOut",     "risky", None),
    #("Free jump",               "api:FreeJump",     "risky", None),
]
ALLOW_RISKY    = True                   # False = risky rows are refused before connecting
RISKY_CONFIRM_WORD = "FLIP"              # typed (exactly) before EACH risky recording
UNMEASURED_S   = 6.0                     # duration_s used when a row says None
CHECK_MOTION_MODE  = True                # read the motion mode once (read-only, api 1001)
MOTION_MODE_FALLBACK = "mcf"          # used if the read fails: "normal" | "mcf"
MOVE_SEND_HZ   = 10                      # Move requests per second during walk/turn rows
TURN_YAW_RATE  = 0.8                     # rad/s for turn rows (as in go2_gesture.py)
TURN_DEG       = 360                     # turn until the IMU yaw has changed this much
TURN_TIMEOUT_X = 1.5                     # stop at TURN_DEG / rate x this, even without IMU
STANDING_MODES = (1,)                    # sportmodestate modes in which walk/turn rows may start
# Sport API name -> number in each motion mode (None = not in that mode's list).
# normal = unitree_webrtc_connect SPORT_CMD; mcf = unitree_sdk2 / SPORT_CMD_MCF.
SPORT_ID = {
    "StopMove":     {"normal": 1003, "mcf": 1003}, "Move":       {"normal": 1008, "mcf": 1008},
    "BalanceStand": {"normal": 1002, "mcf": 1002}, "StandUp":    {"normal": 1004, "mcf": 1004},
    "RiseSit":      {"normal": 1010, "mcf": 1010}, "Content":    {"normal": 1020, "mcf": 1020},
    "Wallow":       {"normal": 1021, "mcf": None}, "Dance2":     {"normal": 1023, "mcf": 1023},
    "Scrape":       {"normal": 1029, "mcf": 1029}, "FrontFlip":  {"normal": 1030, "mcf": 1030},
    "WiggleHips":   {"normal": 1033, "mcf": None}, "StandOut":   {"normal": 1039, "mcf": None},
    "LeftFlip":     {"normal": 1042, "mcf": 2041}, "RightFlip":  {"normal": 1043, "mcf": None},
    "BackFlip":     {"normal": 1044, "mcf": 2043}, "HandStand":  {"normal": 1301, "mcf": 2044},
    "CrossStep":    {"normal": 1302, "mcf": 2051}, "Bound":      {"normal": 1304, "mcf": 2046},
    "MoonWalk":     {"normal": 1305, "mcf": None}, "FreeJump":   {"normal": None, "mcf": 2047},
    "WalkUpright":  {"normal": None, "mcf": 2050},
}
API_PARAMS     = {"HandStand": {"data": True}, "WalkUpright": {"data": True},
                  "CrossStep": {"data": True}, "Bound": {"data": True}, "FreeJump": {"data": True}}
RESET          = ("Reset / Stand up from a fall", ["L2", "X"], 1.5)   # sent after EVERY action
ESTOP          = ("Damping (soft e-stop)",        ["L2", "B"])        # key 0
REPEATS        = 2                       # recordings per action
CONFIRM_EACH   = True                    # wait for Enter before each recording
PRE_S          = 1.0                     # recorded before the press
POST_EXTRA_S   = 2.0                     # recorded after duration_s
RESET_SETTLE_S = 1.5                     # extra wait after the reset's duration_s
RECORD_RESETS  = True                    # also save the stand-up after each action
RATE_CHECK_S   = 3.0                     # measure data rates for this long at start
MIN_SPORT_HZ   = 5.0                     # below this, stop (body/foot data too sparse)
WARN_LOWSTATE_HZ = 5.0                   # below this, only warn (Air: lowstate ~1 Hz)

# Same remote timing as the action menu
PRESS_S        = 0.5
SEND_HZ        = 20
NEUTRAL_LEAD_S = 0.3
NEUTRAL_TAIL_S = 0.5
KEYS_BITMAP    = ["R1", "L1", "Start", "Select", "R2", "L2", "F1", "F2",
                  "A", "B", "X", "Y", "Up", "Right", "Down", "Left"]   # bits 0..15

TOPIC_LOW      = "rt/lf/lowstate"
TOPIC_SPORT    = "rt/lf/sportmodestate"
OUT_DIR        = "data/actions"          # relative = next to this script
READABLE_CSV   = True                    # also write <name>_angles_deg.csv: time + 12 joint angles
                                         # + body height/tilt in degrees, for sharing
READABLE_DECIMALS = 1                    # decimals for degrees in the readable file
MARK_FAILED    = True                    # save no-motion action recordings with FAIL_PREFIX
FAIL_PREFIX    = "failed4Go2Air_"        # add FAIL_PREFIX + "*" to .gitignore to keep them out of git
FAIL_HEIGHT_M  = 0.03                    # "moved" if body_height range >= this (Air sends 0: never triggers)
FAIL_TILT_DEG  = 5.7                     # ... or roll or pitch range >= this
FAIL_YAW_DEG   = 15.0                    # ... or yaw range >= this (turns in place)
FAIL_TRAVEL_M  = 0.10                    # ... or pos_x or pos_y range >= this
# =============================================================================

import os
import sys
import csv
import json
import math
import time
import asyncio
import logging
import threading
from datetime import datetime

try:
    from unitree_webrtc_connect import UnitreeWebRTCConnection, WebRTCConnectionMethod, discover_ip_sn
except ImportError:
    sys.exit("Missing library. Install it with:  pip install unitree_webrtc_connect")

# ---- Derived values ---------------------------------------------------------
logging.basicConfig(level=logging.FATAL)
_HERE     = os.path.dirname(os.path.abspath(__file__))
_OUT      = OUT_DIR if os.path.isabs(OUT_DIR) else os.path.join(_HERE, OUT_DIR)
_STAMP    = datetime.now().strftime("%Y%m%d_%H%M%S")
_DT       = 1.0 / SEND_HZ
_TOPIC_WC = "rt/wirelesscontroller"
_NEUTRAL  = {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0, "keys": 0}
_MOTORS   = [f"{leg}_{j}" for leg in ("FR", "FL", "RR", "RL") for j in ("hip", "thigh", "calf")]
_HEADER   = (["t_s", "wall_time", "mode", "body_height", "pos_x", "pos_y", "pos_z",
              "roll", "pitch", "yaw"] + [f"q_{m}" for m in _MOTORS] + [f"dq_{m}" for m in _MOTORS]
             + [f"tau_{m}" for m in _MOTORS] + [f"foot_force_{l}" for l in ("FR", "FL", "RR", "RL")]
             + [f"foot_pos_{l}_{a}" for l in ("FR", "FL", "RR", "RL") for a in "xyz"] + ["joint_new"])
_RED, _RST = "\033[1;31m", "\033[0m"


def keys_mask(names):
    bad = [n for n in names if n not in KEYS_BITMAP]
    if bad:
        sys.exit(f"Unknown button name(s) {bad}. Use names from KEYS_BITMAP.")
    return sum(1 << KEYS_BITMAP.index(n) for n in names)


def kind(how):
    if isinstance(how, list):
        return "press"
    if isinstance(how, str) and how.startswith("api:"):
        return "api"
    if isinstance(how, tuple) and how and how[0] in ("move", "turn"):
        return how[0]
    sys.exit(f"RECORD: unknown how {how!r}")


keys_mask(RESET[1])                               # validate the table before connecting
for _lab, _how, _cls, _dur in RECORD:
    if _cls not in ("stationary", "move", "risky", "freeze"):
        sys.exit(f"RECORD {_lab!r}: unknown class {_cls!r}")
    if kind(_how) == "press":
        keys_mask(_how)
    if kind(_how) == "api" and _how[4:] not in SPORT_ID:
        sys.exit(f"RECORD {_lab!r}: {_how!r} is not a name in SPORT_ID")
    if _cls == "risky" and not ALLOW_RISKY:
        sys.exit(f"RECORD {_lab!r} is risky but ALLOW_RISKY is False. Nothing was sent.")
    if kind(_how) == "move" and (len(_how) != 4 or abs(_how[1]) > 1.0 or abs(_how[2]) > 0.5
                                 or abs(_how[3]) > 1.5):
        sys.exit(f"RECORD {_lab!r}: move needs (\"move\", vx<=1.0, vy<=0.5, yaw<=1.5)")
    if kind(_how) == "turn" and _how[1] not in (1, -1):
        sys.exit(f"RECORD {_lab!r}: turn needs +1 (left) or -1 (right)")
if not RECORD:
    sys.exit("RECORD is empty: un-comment at least one action.")
if not 0 < TURN_YAW_RATE <= 1.5:
    sys.exit("TURN_YAW_RATE must be between 0 and 1.5 rad/s")


def dur_of(how, dur):
    if kind(how) == "turn":
        return math.radians(TURN_DEG) / TURN_YAW_RATE
    return UNMEASURED_S if dur is None else dur


def _range(rows, i):
    v = [r[i] for r in rows if isinstance(r[i], (int, float))]
    return (max(v) - min(v)) if v else 0.0


def did_not_move(rows):
    """True when height, roll/pitch, yaw and travel all stay below the FAIL_* values."""
    if not rows:
        return False                                       # no data: do not judge
    tilt = math.degrees(max(_range(rows, 7), _range(rows, 8)))
    return (_range(rows, 3) < FAIL_HEIGHT_M and tilt < FAIL_TILT_DEG
            and math.degrees(_range(rows, 9)) < FAIL_YAW_DEG
            and max(_range(rows, 4), _range(rows, 5)) < FAIL_TRAVEL_M)


def slug(label):
    return "".join(c if c.isalnum() else "_" for c in label.lower()).strip("_")


def resolve_ip():
    if CONN_METHOD != "LocalSTA" or ROBOT_IP:
        return ROBOT_IP
    found = discover_ip_sn(timeout=DISCOVERY_S, device_type="Go2", sn=SERIAL_NUMBER) or {}
    if SERIAL_NUMBER:
        if SERIAL_NUMBER in found:
            return found[SERIAL_NUMBER]
        sys.exit("That serial number was not found on the network. Set ROBOT_IP instead.")
    if len(found) == 1:
        return next(iter(found.values()))
    if not found:
        sys.exit("No Go2 found on the network. Set ROBOT_IP (see your router's device list).")
    sys.exit(f"Several robots found: {found}. Set SERIAL_NUMBER or ROBOT_IP.")


class Recorder:
    """Keeps the latest body state and, while recording, one row per joint message."""

    def __init__(self):
        self.low = None          # latest joint sample: (q, dq, tau), consumed once per row
        self.rows = None
        self.counts = {TOPIC_LOW: 0, TOPIC_SPORT: 0}
        self.mode, self.yaw = None, None              # latest sportmodestate mode and IMU yaw

    def on_sport(self, msg):                       # one row per body-state message (~20 Hz)
        self.counts[TOPIC_SPORT] += 1
        d = msg.get("data", {}) if isinstance(msg, dict) else {}
        imu = d.get("imu_state", {}) or {}
        self.mode = d.get("mode")
        self.yaw = (imu.get("rpy") or [None] * 3)[2]
        if self.rows is None:
            return
        pos = list(d.get("position") or []) + [None] * 3
        rpy = list(imu.get("rpy") or []) + [None] * 3
        ff = list(d.get("foot_force") or []) + [None] * 4
        fp = list(d.get("foot_position_body") or []) + [None] * 12
        low, self.low = self.low, None
        q, dq, tau = low if low else ([None] * 12,) * 3
        self.rows.append([time.monotonic(), datetime.now().isoformat(timespec="milliseconds"),
                          d.get("mode"), d.get("body_height"), *pos[:3], *rpy[:3],
                          *q, *dq, *tau, *ff[:4], *fp[:12], 1 if low else 0])

    def on_low(self, msg):
        self.counts[TOPIC_LOW] += 1
        d = msg.get("data", {}) if isinstance(msg, dict) else {}
        motors = (d.get("motor_state") or [])[:12]
        pad = [None] * (12 - len(motors))
        self.low = ([m.get("q") for m in motors] + pad, [m.get("dq") for m in motors] + pad,
                    [m.get("tau_est") for m in motors] + pad)

    def start(self):
        self.rows = []

    def stop(self, name, t_press=None, check=False, force_fail=False):
        """Write the CSVs. check = test for no motion; force_fail = mark failed anyway."""
        rows, self.rows = self.rows or [], None
        failed = MARK_FAILED and (force_fail or (check and did_not_move(rows)))
        if failed:
            name = FAIL_PREFIX + name
        t0 = t_press if t_press is not None else (rows[0][0] if rows else 0.0)
        for r in rows:                                     # absolute clock -> seconds from the press
            r[0] = f"{r[0] - t0:.4f}"
        path = os.path.join(_OUT, f"{name}.csv")
        with open(path, "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(_HEADER)
            w.writerows(rows)
        if READABLE_CSV:
            write_readable(os.path.join(_OUT, f"{name}_angles_deg.csv"), rows)
        return path, len(rows), failed


def _deg(v):
    try:
        return f"{math.degrees(float(v)):.{READABLE_DECIMALS}f}"
    except (TypeError, ValueError):
        return ""


def write_readable(path, rows):
    """Shareable file: time (s, 0 = button press), body height (cm), roll/pitch/yaw and
    the 12 joint angles in degrees. Column names in plain words."""
    legs = {"FR": "front right", "FL": "front left", "RR": "rear right", "RL": "rear left"}
    parts = {"hip": "hip (sideways)", "thigh": "thigh", "calf": "knee"}
    head = (["time (s)", "body height (cm)", "body roll (deg)", "body pitch (deg)", "body yaw (deg)"]
            + [f"{legs[m[:2]]} {parts[m[3:]]} (deg)" for m in _MOTORS]
            + ["new joint sample (1 = yes; joints blank otherwise)"])
    i_h, i_r = _HEADER.index("body_height"), _HEADER.index("roll")
    i_q = _HEADER.index(f"q_{_MOTORS[0]}")
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(head)
        for r in rows:
            try:
                h = f"{float(r[i_h]) * 100:.1f}"
            except (TypeError, ValueError):
                h = ""
            w.writerow([f"{float(r[0]):.2f}", h, *[_deg(v) for v in r[i_r:i_r + 3]],
                        *[_deg(v) for v in r[i_q:i_q + 12]], r[-1]])


class Abort(Exception):
    pass


async def main():
    os.makedirs(_OUT, exist_ok=True)
    loop = asyncio.get_running_loop()
    lines = asyncio.Queue()

    def stdin_reader():                                   # typed lines -> asyncio queue
        for line in sys.stdin:
            loop.call_soon_threadsafe(lines.put_nowait, line.strip().lower())
    threading.Thread(target=stdin_reader, daemon=True).start()

    ip = resolve_ip()
    print(f"Connecting via {CONN_METHOD} to {ip}...")
    conn = UnitreeWebRTCConnection(getattr(WebRTCConnectionMethod, CONN_METHOD), ip=ip)
    await conn.connect()
    ps = conn.datachannel.pub_sub
    rec = Recorder()
    ps.subscribe(TOPIC_SPORT, rec.on_sport)
    ps.subscribe(TOPIC_LOW, rec.on_low)
    state = {"quit_after_step": False}
    summary = {"started": _STAMP, "files": [], "rates_hz": {}}
    motion = {"mode": MOTION_MODE_FALLBACK, "source": "fallback"}
    if CHECK_MOTION_MODE:                               # read-only: never changes the mode
        try:
            resp = await asyncio.wait_for(ps.publish_request_new(
                "rt/api/motion_switcher/request", {"api_id": 1001}), timeout=5)
            name = json.loads(resp["data"]["data"]).get("name")
            if name:
                motion.update(mode=name, source="read from dog")
        except Exception as e:
            print(f"Motion mode could not be read ({type(e).__name__}); using '{MOTION_MODE_FALLBACK}'.")
    print(f"Motion mode: {motion['mode']} ({motion['source']})")
    summary["motion_mode"] = dict(motion)
    for _lab, _how, _cls, _dur in RECORD:               # every API row needs a number in this mode
        if kind(_how) == "api" and SPORT_ID[_how[4:]].get(motion["mode"]) is None:
            raise SystemExit(f"RECORD {_lab!r}: {_how[4:]} has no number in motion mode "
                             f"'{motion['mode']}'. Comment it out. Nothing was sent.")

    async def hold(keys, seconds):
        frame = {**_NEUTRAL, "keys": keys}
        for _ in range(max(1, round(seconds * SEND_HZ))):
            ps.publish_without_callback(_TOPIC_WC, frame)
            await asyncio.sleep(_DT)

    async def estop():
        print(f"{_RED}DAMPING (soft e-stop) sent{_RST}")
        await hold(keys_mask(ESTOP[1]), PRESS_S)
        await hold(0, NEUTRAL_TAIL_S)

    async def idle(seconds):
        """Neutral remote frames for `seconds`, watching for 0 (e-stop) and q (quit)."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            await hold(0, _DT)
            while not lines.empty():
                k = lines.get_nowait()
                if k == "0":
                    await estop()
                    raise Abort("e-stop")
                if k == "q":
                    state["quit_after_step"] = True
                    print("  quitting after this step (the dog is reset first)...")

    async def api(name, parameter=None, wait=True):
        req = {"api_id": SPORT_ID[name][motion["mode"]]}
        if parameter is not None:
            req["parameter"] = parameter
        if not wait:
            ps.publish_without_callback("rt/api/sport/request", {**req, "type": "req"})
            return
        try:
            resp = await asyncio.wait_for(ps.publish_request_new("rt/api/sport/request", req), timeout=5)
            code = (((resp or {}).get("data", {}).get("header", {}) or {}).get("status", {}) or {}).get("code")
            if code not in (None, 0):
                print(f"  dog answered code {code} for {name} (not accepted?)")
        except asyncio.TimeoutError:
            print(f"  no reply to {name} within 5 s")

    async def stop_move():
        await api("StopMove")

    async def drive(vx, vy, wz, seconds, turn_dir=0):
        """Move at MOVE_SEND_HZ for `seconds`; a turn stops early once the IMU yaw has
        changed TURN_DEG. Always ends with StopMove."""
        start_yaw, last, turned = rec.yaw, rec.yaw, 0.0
        end = time.monotonic() + seconds
        try:
            while time.monotonic() < end:
                await api("Move", {"x": vx, "y": vy, "z": wz}, wait=False)
                await idle(1.0 / MOVE_SEND_HZ)
                if turn_dir and rec.yaw is not None and last is not None:
                    d = (rec.yaw - last + math.pi) % (2 * math.pi) - math.pi
                    turned += abs(d)
                    last = rec.yaw
                    if math.degrees(turned) >= TURN_DEG:
                        break
        finally:
            await stop_move()
        return start_yaw, math.degrees(turned)

    async def press(how, dur):
        """Send one RECORD row; returns the time of the press (recording t = 0)."""
        await hold(0, NEUTRAL_LEAD_S)
        t_press = time.monotonic()
        k = kind(how)
        if k == "press":
            await hold(keys_mask(how), PRESS_S)
            await hold(0, NEUTRAL_TAIL_S)
        elif k == "api":
            await api(how[4:], API_PARAMS.get(how[4:]))
        elif k == "move":
            await drive(how[1], how[2], how[3], dur)
        elif k == "turn":
            _, deg = await drive(0.0, 0.0, how[1] * TURN_YAW_RATE, dur * TURN_TIMEOUT_X, how[1])
            print(f"  turned {deg:.0f} deg (IMU)")
        return t_press

    async def ask(prompt):
        print(prompt, end="", flush=True)
        while True:
            k = await lines.get()
            if k == "0":
                await estop()
                raise Abort("e-stop")
            return k

    async def record_step(label, how, dur, after_s, name, check=False, force_fail=False):
        """Record PRE_S before the press until after_s seconds after it. Returns failed."""
        await idle(0)                                   # handle a typed 0 / q first
        rec.start()
        await idle(PRE_S)
        t_press = await press(how, dur)
        await idle(max(0.0, after_s - (time.monotonic() - t_press)))
        path, n, failed = rec.stop(name, t_press, check, force_fail)
        summary["files"].append({"file": os.path.basename(path), "label": label, "rows": n,
                                 "failed": failed})
        print(f"  saved {os.path.basename(path)} ({n} rows)"
              + (f"  {_RED}FAILED: no motion{_RST}" if failed and check else ""))
        return failed

    async def reset(name=None, force_fail=False):
        lab, btn, dur = RESET
        print(f"  -> {lab}")
        if RECORD_RESETS and name:                      # stand-ups: failed only if their action failed
            await record_step(lab, btn, dur, dur + RESET_SETTLE_S, name, force_fail=force_fail)
        else:
            await press(btn, dur)
            await idle(dur + RESET_SETTLE_S)

    try:
        # 1. data rates
        print(f"Measuring data rates for {RATE_CHECK_S:.0f} s...")
        c0 = dict(rec.counts)
        await idle(RATE_CHECK_S)
        for t in (TOPIC_LOW, TOPIC_SPORT):
            hz = (rec.counts[t] - c0[t]) / RATE_CHECK_S
            summary["rates_hz"][t] = round(hz, 1)
            print(f"  {t}: {hz:.1f} Hz")
        if summary["rates_hz"][TOPIC_SPORT] < MIN_SPORT_HZ:
            raise Abort(f"body data ({TOPIC_SPORT}) arrives at {summary['rates_hz'][TOPIC_SPORT]} Hz, "
                        f"below MIN_SPORT_HZ = {MIN_SPORT_HZ}. Nothing was moved.")
        if summary["rates_hz"][TOPIC_LOW] < WARN_LOWSTATE_HZ:
            print(f"  Note: joint angles arrive only at {summary['rates_hz'][TOPIC_LOW]} Hz. Rows are "
                  f"written at the body-state rate with foot positions; joint columns are filled "
                  f"only when a new joint sample arrives.")

        # 2. plan
        total = sum(PRE_S + dur_of(h, d) + POST_EXTRA_S + RESET[2] + RESET_SETTLE_S + 2
                    for _, h, _, d in RECORD) * REPEATS
        print("\nPlan (each followed by '" + RESET[0] + "', except walks and turns):")
        for i, (lab, how, cls, dur) in enumerate(RECORD, 1):
            k = kind(how)
            txt = ("+".join(how) if k == "press" else
                   f"API {SPORT_ID[how[4:]][motion['mode']]}" if k == "api" else
                   f"Move {how[1:]}" if k == "move" else f"turn {'left' if how[1] > 0 else 'right'}")
            print(f"  {i}. {lab:<26} {txt:<18} [{cls}] x{REPEATS}")
        print(f"About {total / 60:.1f} min. During recording: 0 + Enter = DAMPING, q + Enter = stop after step.")
        if await ask("Clear area, remote in hand? Type 'yes' to start: ") != "yes":
            raise Abort("not started")

        # 3. stand up first
        print("Standing the dog up first...")
        await reset(None)

        # 4. actions
        for lab, how, cls, dur in RECORD:
            d = dur_of(how, dur)
            walks = kind(how) in ("move", "turn")
            for n in range(1, REPEATS + 1):
                name = f"{slug(lab)}_{n}"
                if CONFIRM_EACH:
                    k = await ask(f"\nNext: {lab} ({n}/{REPEATS}). Enter = go, s = skip, q = quit, 0 = damping: ")
                    if k == "q":
                        raise Abort("quit")
                    if k == "s":
                        continue
                if cls == "risky":
                    print(f"{_RED}RISKY: {lab}. Padded clear area, nobody near?{_RST}", end=" ")
                    if (await ask(f"Type {RISKY_CONFIRM_WORD} to send: ")) != RISKY_CONFIRM_WORD.lower():
                        print("  skipped (word not typed).")
                        continue
                if walks and rec.mode not in STANDING_MODES:
                    print(f"  skipped: the dog is not standing (mode {rec.mode}); walks and turns "
                          f"start only in modes {STANDING_MODES}.")
                    continue
                print(f"Recording {lab} ({n}/{REPEATS})...")
                t_after = (d * (TURN_TIMEOUT_X if kind(how) == "turn" else 1)) + POST_EXTRA_S
                failed = await record_step(lab, how, d, t_after, name, check=True)
                if walks:
                    await idle(RESET_SETTLE_S)
                else:
                    await reset(f"reset_after_{name}", force_fail=failed)
                if state["quit_after_step"]:
                    raise Abort("quit")
        print("\nAll recordings done.")
    except Abort as e:
        print(f"\nStopped: {e}")
        if rec.rows:
            path, n, _ = rec.stop(f"partial_{_STAMP}")
            summary["files"].append({"file": os.path.basename(path), "label": "partial", "rows": n})
            print(f"  partial recording saved: {os.path.basename(path)}")
    except (KeyboardInterrupt, asyncio.CancelledError):
        print("\nInterrupted.")
    finally:
        try:
            await hold(0, NEUTRAL_TAIL_S)
        except Exception:
            pass
        summary_path = os.path.join(_OUT, f"summary_{_STAMP}.json")
        with open(summary_path, "w") as fh:
            json.dump(summary, fh, indent=2)
        print(f"Summary: {summary_path}")
        await conn.disconnect()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
