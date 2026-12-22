"""
go2_twin.py - Live digital twin of the Unitree Go2 Air in MuJoCo.

What it does
  Runs a physics simulation of the Go2 (Google DeepMind MuJoCo Menagerie model,
  original files untouched) and acts like the real dog on the network: your
  existing scripts (action menu / keyboard, gestures, voice, follow-ball) connect
  to it through the stand-in package twin_shim/unitree_webrtc_connect, WITHOUT
  editing the scripts. Start them with run_with_twin.sh instead of python.

  Understood from the scripts (same topics and formats as the real dog):
    rt/wirelesscontroller   virtual remote: button combos from your controller
                            card (L2+B damping, L2+X stand up, R1+B sit, ...),
                            Start unlocks walking, sticks walk/turn.
    rt/api/sport/request    Sport API: Damp 1001, BalanceStand 1002, StopMove 1003,
                            StandUp 1004, StandDown 1005, RecoveryStand 1006,
                            Euler 1007, Move 1008, Sit 1009, RiseSit 1010,
                            BodyHeight 1013, Hello 1016, Stretch 1017, Content 1020,
                            Dance1/2 1022/1023, Scrape 1029, FrontJump 1031,
                            FrontPounce 1032, WiggleHips 1033, FingerHeart 1036.
    rt/api/vui/request      LED colour 1007 (incl. flash_cycle), brightness 1005.
  Published back:
    rt/lf/sportmodestate    mode, body_height, position, velocity, yaw_speed,
                            foot_force, imu_state (quaternion, gyroscope,
                            accelerometer, rpy).
    rt/lf/lowstate          motor_state q/dq/tau_est in Unitree order FR,FL,RR,RL,
                            imu_state, foot_force, bms soc.
    video                   front camera rendered from the model (JPEG frames).
  Audio (dog microphone) is NOT simulated: use your laptop mic (MIC_SOURCE).

How "live-like" it is (read before trusting results)
  - Actions recorded on YOUR dog (go2_record_actions.py, REAL_MAP) are replayed
    from those recordings: joint angles from the dog's 20 Hz foot positions, plus
    the trunk's recorded height and tilt, tracked in full physics with a body
    assist (stand-in for Unitree's balance control). Actions without a recording
    (content, scrape, wiggle, lie down) are hand-made keyframes.
  - Walking: legs trot with a scripted gait, and an invisible "balance assist"
    force on the body tracks the commanded speed and keeps it upright. This
    stands in for Unitree's closed-source walking controller. Speeds, turning,
    stopping and IMU yaw behave plausibly; foot slip and gait dynamics do not.
  - Getting up after a fall rights the body kinematically (a cheat), then stands.
  - Camera is a pinhole camera (real one is wide-angle). LiDAR, obstacle
    avoidance, flips, handstand, sounds and the buzzer are not simulated
    (they are logged as "not simulated").

Inputs   : commands from scripts over a local socket (HOST:PORT); browser control
           panel at http://127.0.0.1:PANEL_PORT (a button per action, hold-to-walk pad); terminal keys:
           1 = stand up, 2 = sit, 0 = damping (soft e-stop), r or x = reset dog to start, b = ball BALL_KEY_DIST_M in front of dog, s = status, q = quit,
           , = obstacle course on/off, . = maze on/off, ; = race lanes on/off
           (one shown at a time; which worlds exist: twin_world.WORLD_MODULES),
           h = maze way-out arrows on/off.
           Viewer window keys: 7 = stand up, 8 = sit, 9 = damping, 6 = ball, . = cycle the loaded worlds,
           Return = maze way-out arrows on/off
           (0-5 belong to the viewer and hide/show shape groups; "," and letters are the viewer's own).
           Topic rt/twin/cmd {"cmd": "reset" | "course" | "maze" | "race" | "none" | "hint" | "hint_on" | "hint_off"}:
           twin-only commands from scripts (hint = maze way-out arrows, e.g. Quest Y hold).
           In the viewer: double-click a body, then Ctrl + right-drag to push it
           (works on the ball and on the dog).
Outputs  : state + video to connected scripts; log CSV in data/recordings/.
Run      : mjpython go2_twin.py        (macOS needs mjpython for the viewer)
           python go2_twin.py --headless   (no viewer window)
Requires : mujoco >= 4.1, numpy, opencv-python (camera JPEG).
Limits   : one machine (localhost); one simulated dog per twin; no LiDAR; see above.
Several twins (v1.9.0): start each with its own --port / --panel-port (or GO2_TWIN_PORT /
           GO2_TWIN_PANEL_PORT), e.g. one per player of the Quest race. --world FILE (or
           GO2_TWIN_WORLD) loads another world module instead of twin_world.py, e.g. the race
           repo's race_world.py. A world module may set TWIN_OVERRIDES = {master value: value}
           (e.g. no ball) and may handle its own rt/twin/<topic> messages (World.handle).

v1.10.1 fix: after a reset / teleport (sim time back to 0) state and video were not sent again
           until the sim time had caught up with the time before the reset (scripts saw a stale pose
           and "no dog state" for that long).
v1.11.0  : the worlds live in twin_modules/ (course, maze, race) and twin_world.py only loads
           and switches them (WORLD_MODULES). The Quest race lanes are a world like the others,
           so "." cycles course -> maze -> race, and another robot's twin can load the same worlds.

v1.11.1: no player-name question at start (ASK_PLAYER_NAME False); use "n NAME" or the panel.
v1.11.2: head light visible (glowing lamp on the head + brighter spot light) for VUI brightness 1005.
v1.12.0: brighter ambient light (AMBIENT, shading stays on). Head light fully off until a head light on
         command (no leftover glint on the face), off again after head light off.
v1.12.1: smaller lamp disc on the face (LAMP_RADIUS_M 0.009, was 0.018).
v1.13.0: head light and LED moved onto the model's round face LED below the camera (FACE_LED_POS_M):
         LED colour = outer ring, head light = inner disc; the black sphere on top is gone.
v1.13.1: one filled LED disc (like the real Go2): bright white = head light, dimmer colour = LED, dark = off.
v1.13.2: Reset from sitting replays the recorded sit -> stand (reset_after_sit_down) again. The sitting
         pitch (about -0.85 rad) had tripped the 'fallen over' check (0.8 rad), so the twin dropped flat first.
v1.13.4: the red drag marker (Ctrl+right-drag) is much smaller (DRAG_MARKER_SCALE), so it sits inside
         the ball instead of swallowing it.
v1.14.0: ball keys on the panel page: hold the arrows to move the ball across the room (diagonals with
         two arrows), Page Up / Page Down = up / down; a quick tap moves it BALL_KEY_STEP_M. The ball
         stays where the keys put it (BALL_KEY_HOLD), so it can lead the twin, e.g. through the course.

v1.14.1: SHOW_OVERLAY False by default (user: all scripts).
v1.15.0: the viewer camera follows the dog by default (VIEWER_FOLLOW); terminal f (then Enter) or the
         panel button toggles it; Esc in the viewer also frees the camera (MuJoCo's own key).
v1.15.1: no log CSV by default (LOG_ON False; a day of running wrote 517 MB).
v1.15.2: viewer opens without MuJoCo's side panels (SHOW_VIEWER_UI False).
v1.15.3: env GO2_VIEWER_POS="x,y" (screen points, top-left) opens the viewer window right there
         (GLFW 3.4 position hint; MuJoCo still picks the size: 2/3 of the screen).
v1.16.0: ball keys also in the MuJoCo window (VIEWER_BALL_KEYS): arrows / Page Up / Page Down, held
         keys read straight from the window (MuJoCo itself only reports presses), so hold and
         diagonals work there too.

Author: Emma L. D. Lieker, 2026-12-10 (1.13.3, 1.13.4: 2026-12-11; 1.14.0, 1.14.1: 2026-12-16; 1.15.0-1.16.0: 2026-12-17; 1.17.0, 1.17.1: 2026-12-19), Version 1.17.1
"""
# =============================================================================
# MASTER VALUES - edit these; everything below is derived from them.
# =============================================================================
MODEL_XML        = "mujoco_menagerie/unitree_go2/scene.xml"   # relative = next to this script
HOST, PORT       = "127.0.0.1", 8765        # where the stand-in connection looks for the twin
SHOW_VIEWER      = True                     # False = headless (tests, servers)
REAL_TIME_FACTOR = 1.0                      # 1.0 = real time
START_POSTURE    = "lie"                    # "lie" (like a dog that just booted) | "stand"
BOOT_STAND_UP    = True                     # like the real dog: stands up by itself after booting
BOOT_DELAY_S     = 2.0                      # seconds lying before it stands up

# Joint control (Unitree unitree_mujoco example/python/stand_go2.py: kp 50, kd 3.5)
KP, KD           = 50.0, 3.5                # Nm/rad, Nm*s/rad
GRAVITY_FF       = True                     # add weight-carrying feed-forward torques while standing/walking
DAMP_KD          = 1.0                      # Damping (soft e-stop): kp 0, this kd -> slow collapse

# Body and gait (stand-in for Unitree's controller; estimates, not measured)
STAND_HEIGHT_M   = 0.32                     # trunk height while standing
GAIT_HZ          = 2.5                      # trot steps per second (per leg pair)
STEP_HEIGHT_M    = 0.07                     # swing foot lift
MOVE_TIMEOUT_S   = 1.0                      # Move 1008 keeps going this long without a new one
MOVE_LIMITS      = (1.5, 0.8, 2.5)          # max |vx| m/s, |vy| m/s, |wz| rad/s for Move 1008
STICK_LIMITS     = (1.0, 0.5, 1.5)          # full stick deflection: vx, vy, wz
EULER_LIMITS     = (0.75, 0.75, 0.6)        # max |roll|, |pitch|, |yaw| rad for Euler 1007
WALK_FOOT_FRICTION = 0.05                   # foot friction while walking (feet glide; speed is set by SPEED_TAU_S)
SPEED_TAU_S      = 0.15                     # walking: speed/turn rate reach the command with this time constant
ASSIST_VEL_GAIN  = 6.0                      # 1/s, standing: how hard the balance assist holds the spot
ASSIST_FORCE_MAX = 120.0                    # N, cap on the assist push
ASSIST_YAW_GAIN  = 4.0                      # N*m per rad/s yaw-rate error
ASSIST_TILT_KP   = 80.0                     # N*m per rad roll/pitch error
ASSIST_TILT_KD   = 6.0                      # N*m per rad/s
FALL_TILT_RAD    = 1.0                      # tilt beyond this = fallen (assist off, legs limp)

# Real-dog motions (recorded with go2_record_actions.py; replayed instead of hand-made poses)
REAL_ACTIONS     = True                     # False = old hand-made keyframes for every action
REAL_ACTIONS_DIR = "data/actions"           # relative = next to this script
REAL_TRIAL       = 1                        # which take to replay (<name>_<REAL_TRIAL>.csv)
REAL_MAP         = {                        # twin action -> recording name (comment out to use the hand-made version)
    "sit":          "sit_down",
    "lock":         "locking_posture___prone",   # L2+A from the physical remote only (mirrored); no panel button since 1.13.3: no visible effect on our Air
    "shake_hands":  "shake_hands",
    "greet":        "greet",
    "love":         "love",
    "stretch":      "stretch",
    "dance":        "dance",
    "jump":         "jump_forward",
    "pounce":       "pounce",
    "wiggle":       "wiggle_hips",               # 1.17.0: real recordings (2026-12-18)
    "scrape":       "scrape",
    "front_flip":   "front_flip",
    "roll_over":    "wallow___roll_over",
    "recover_sit":  "reset_after_sit_down",      # stand up from sitting
    "recover_lie":  "reset_after_damping",       # stand up from lying / after damping
    "recover":      "reset_after_greet",         # Reset while already standing
}
REAL_TRAVEL      = ("jump", "pounce", "dance")  # these also replay the dog's recorded travel (odometry)
REAL_CUT_MODES   = (3,)                     # a recording ends where the dog switches to one of these modes (3 = walk: residual turn after roll over)
TRUNK_HALF_M     = (0.19, 0.10, 0.06)       # trunk half size (x, y, z) used for replay height when the body, not the feet, touches the ground
REAL_KINEMATIC   = ("front_flip", "roll_over")  # posed exactly as recorded, no physics (balance assist would fight the rotation)
REPLAY_BLEND_S   = 0.3                      # blend from the current pose into the recording
REPLAY_KP        = 150.0                    # joint stiffness while replaying (Nm/rad; KD as above)
REPLAY_POS_GAINS = (3000.0, 400.0)          # body position assist: N/m, N*s/m (stand-in for Unitree's balance control)
REPLAY_ROT_GAINS = (800.0, 60.0)            # body orientation assist: N*m/rad, N*m*s/rad

# Front camera (follow-ball assumes HFOV 78 deg; real camera is wide-angle)
CAMERA_ON        = True
CAMERA_SIZE      = (1280, 720)              # width, height in pixels
CAMERA_FPS       = 15
CAMERA_HFOV_DEG  = 78.0
CAMERA_POS_M     = (0.33, 0.0, 0.04)        # in trunk frame (x forward, z up); estimate
HEADLIGHT_RGB    = (1.0, 0.95, 0.8)         # head light colour at full brightness (lamp glow + spot light)
HEADLIGHT_GAIN   = 3.0                      # spot light strength at brightness 10 (1.0 was too faint to see)
FACE_LED_POS_M   = (0.3275, 0.0, 0.0075)    # centre of the round LED on the face plate, trunk frame (picked from the mesh)
LED_RADIUS_M     = 0.0083                   # face LED disc (same size as the mesh's LED disc)
LED_COLOR_GLOW   = 0.6                      # LED colours (green, red...) shine dimmer than the white head light (1.0)
LED_OFF_RGB      = (0.15, 0.15, 0.15)       # disc colour when both are off
AMBIENT          = 0.5                      # ambient light 0-1 (Menagerie scene: 0.3, looked too dark); shading stays on
CAMERA_PITCH_DEG = 0.0                      # + = looks down (pinhole: ground visible from ~0.7 m)
JPEG_QUALITY     = 80

# Chase camera: third-person view of the whole dog, topic "rt/twin/chase_cam" {"jpg": base64 JPEG}
# (twin-only topic; sent only while a script subscribes to it, e.g. the Quest 3 head-tilt inset)
CHASE_CAM        = True
CHASE_DIST_M     = 1.5                      # behind the dog
CHASE_HEIGHT_M   = 0.8                      # above the ground
CHASE_SIZE       = (1280, 720)              # width, height in pixels (Quest 3rd-person main view)
CHASE_FPS        = 15
CHASE_JPEG_QUALITY = 70

# State topics
STATE_HZ         = 20                       # rt/lf/sportmodestate and rt/lf/lowstate rate (real rate: to measure)
GYRO_NOISE_STD   = 0.005                    # rad/s  (estimates, not from a datasheet)
ACC_NOISE_STD    = 0.05                     # m/s^2
JOINT_NOISE_STD  = 0.0                      # rad

# Scene
BALL_ON          = True
BALL_DIAMETER_M  = 0.067                    # tennis ball
BALL_MASS_KG     = 0.058
BALL_RGBA        = (0.80, 0.95, 0.20, 1.0)  # tennis-ball yellow-green
BALL_START_M     = (1.5, 0.0)               # (key b puts it BALL_KEY_DIST_M in front of the dog)
BALL_KEY_DIST_M  = 1.5               # world x, y
BALL_DRAG_DIRECT = True                     # viewer Ctrl+right-drag moves the ball WITH the mouse (False = MuJoCo's spring)
DRAG_MARKER_SCALE = 0.02                   # size of the red drag marker (MuJoCo default 0.1 = bigger than the ball; 0 = invisible)
BALL_MAX_HEIGHT_M = 1.8                     # the ball never goes higher than this (drag, pad, physics); 1.8 = above head height, so a sitting dog (camera tilted up) can see it
BALL_MAX_SPEED_MS = 3.0                     # the ball never moves faster than this
BALL_AREA_M      = 5.0                      # the ball stays within this distance of the dog
BALL_STEP_M      = 0.25                     # panel ball pad: one press moves the ball this far
BALL_ROLL_SPEED_MS = 0.3                    # panel ball pad: speed of "roll around" / "roll away"
# Ball keys (panel page, browser tab active): arrows = room x/y (up = +x, left = +y), Page Up/Down = z
BALL_KEYS_ON     = True
BALL_KEY_SPEED_MS = 0.6                     # hold speed across the floor (the twin walks up to ~0.8 m/s)
BALL_KEY_SPEED_Z_MS = 0.4                   # hold speed up / down
BALL_KEY_STEP_M  = 0.10                     # a quick tap moves the ball this far (x, y or z)
BALL_KEY_TAP_S   = 0.15                     # a key held longer than this moves the ball at the hold speed
BALL_KEY_DIAG_SAME_SPEED = True             # two arrows: diagonal as fast as straight (not 1.4x)
BALL_KEY_HOLD    = True                     # the ball stays where the keys put it (even in the air);
                                            # mouse drag, key b or the ball pad give it back to physics
BALL_KEY_TIMEOUT_S = 0.5                    # no key news for this long (tab lost focus) = stop
VIEWER_BALL_KEYS = True                     # the same ball keys in the MuJoCo window (click it first)

# World modules (which ones are built: twin_world.WORLD_MODULES; layout and sizes: twin_modules/<name>.py)
WORLD_ON_START   = None                     # None | a name from twin_world.WORLD_MODULES (only one is shown at a time)
WORLD_KEYS       = {",": "course", ".": "maze", ";": "race", "x": "reset"}   # terminal keys (then Enter); x = reset twin to start
MAZE_HINT_KEY    = "h"                      # terminal key (then Enter): maze way-out arrows on/off
MAZE_HINT_VIEWER_KEY = 257                  # viewer window key code: 257 = Return (all letters, - = [ ] and 0-9 are taken)
WORLD_VIEWER_KEY = "."                      # viewer window: cycles none -> each loaded world -> none (",", "/" and letters are the viewer's own)
TERRAIN_TILT     = True                     # standing/walking on a slope: the body tilts with the ground (from foot heights)
TERRAIN_TAU_S    = 0.15                     # smoothing of that ground-tilt estimate
COMPETITION_ON_VIDEO = True                 # draw the timer and the ranking into the dog camera + chase camera images
ASK_PLAYER_NAME  = False                    # True: ask for a name in the terminal at start; False: set it with "n NAME" or the panel
TERRAIN_MAX_RAD  = (0.2, 0.35)              # cap on that tilt: roll, pitch (ramps are 15 deg = 0.27 rad)

# Browser control panel (buttons for every action + hold-to-walk pad)
PANEL_ON         = True
PANEL_PORT       = 8766                     # open http://127.0.0.1:8766 in your browser
PANEL_SPEED      = (0.5, 0.3, 0.8)          # default walk vx m/s, strafe vy m/s, turn wz rad/s (sliders)

# Viewer window shortcuts (keys 0-5 belong to the viewer: they show/hide shape groups)
VIEWER_KEYS      = {"7": "1", "8": "2", "9": "0", "6": "b"}   # viewer key -> terminal command (stand, sit, e-stop, ball)
SHOW_OVERLAY     = False                    # write the dog's mode and the key legend in the viewer
SHOW_VIEWER_UI   = False                    # MuJoCo's side panels (Tab / Shift+Tab still toggle them)
VIEWER_FOLLOW    = True                     # viewer camera follows the dog (toggle: FOLLOW_KEY, panel button)
FOLLOW_KEY       = "f"                      # terminal key (then Enter); viewer letters are MuJoCo's own
FOLLOW_VIEW      = (3.0, -25.0)             # camera distance (m) and elevation (deg) when following starts

LOG_ON           = False                    # True = write a 100 Hz log CSV (pose, mode, commands, events)
LOG_DIR          = "data/recordings"        # relative = next to this script
WORLD_FILE       = None                     # None = twin_world.py; or a path to another world module (--world FILE)
WINDOW_LABEL     = ""                       # shown after "DIGITAL TWIN" in the viewer (e.g. "P1"); --label TEXT
# =============================================================================

import os
import sys
import csv
import json
import base64
import math
import time
import queue
import contextlib
import asyncio
import threading
import http.server
from datetime import datetime

import numpy as np
import mujoco


def _arg(flag, env, default):
    """Command-line flag value (--flag VALUE), else environment variable, else the master value."""
    if flag in sys.argv[:-1]:
        return sys.argv[sys.argv.index(flag) + 1]
    return os.environ.get(env, default)


WORLD_FILE = _arg("--world", "GO2_TWIN_WORLD", WORLD_FILE)
if WORLD_FILE:                                   # another world module (e.g. race_world.py)
    import importlib.util
    _ws = importlib.util.spec_from_file_location("twin_world", os.path.abspath(os.path.expanduser(WORLD_FILE)))
    twin_world = importlib.util.module_from_spec(_ws)
    sys.modules["twin_world"] = twin_world
    _ws.loader.exec_module(twin_world)
else:
    import twin_world
globals().update(getattr(twin_world, "TWIN_OVERRIDES", {}))   # the world module's own settings
PORT = int(_arg("--port", "GO2_TWIN_PORT", PORT))
PANEL_PORT = int(_arg("--panel-port", "GO2_TWIN_PANEL_PORT", PANEL_PORT))
WINDOW_LABEL = _arg("--label", "GO2_TWIN_LABEL", WINDOW_LABEL)

try:
    import cv2
except ImportError:
    cv2 = None

# ---------------- derived values ----------------
_HERE      = os.path.dirname(os.path.abspath(__file__))
_MODEL     = MODEL_XML if os.path.isabs(MODEL_XML) else os.path.join(_HERE, MODEL_XML)
_LOG_DIR   = LOG_DIR if os.path.isabs(LOG_DIR) else os.path.join(_HERE, LOG_DIR)
_CAM_W, _CAM_H = CAMERA_SIZE
_CAM_FOVY  = math.degrees(2 * math.atan(math.tan(math.radians(CAMERA_HFOV_DEG) / 2) * _CAM_H / _CAM_W))
_LEGS      = ["FR", "FL", "RR", "RL"]                         # Unitree motor order
_STATE_DT  = 1.0 / STATE_HZ
_CAM_DT    = 1.0 / CAMERA_FPS
_SWING_T   = 0.5 / GAIT_HZ                                    # one half-cycle

# Controller-card button bits (same table as the action menu)
KEYS_BITMAP = ["R1", "L1", "Start", "Select", "R2", "L2", "F1", "F2",
               "A", "B", "X", "Y", "Up", "Right", "Down", "Left"]
def _mask(*names):
    return sum(1 << KEYS_BITMAP.index(n) for n in names)

# Remote combos -> twin action (from the controller card / action menu)
COMBOS = {
    _mask("L2", "B"):        "damp",
    _mask("L2", "X"):        "recover",
    _mask("R1", "B"):        "sit",
    _mask("R2", "A"):        "stretch",
    _mask("R2", "B"):        "shake_hands",
    _mask("L1", "A"):        "greet",
    _mask("R2", "Y"):        "love",
    _mask("L2", "A"):        "lock",
    _mask("R1", "X"):        "pounce",
    _mask("R1", "A"):        "jump",
    _mask("L1", "B"):        "dance",
    _mask("Start"):          "unlock_walk",
    _mask("L2", "Start"):    "log:Running Mode",
    _mask("Right", "Start"): "log:Stair Climbing Mode 1",
    _mask("Left", "Start"):  "log:Stair Climbing Mode 2",
    _mask("L1", "Select"):   "log:Endurance Mode",
    _mask("L2", "Select"):   "searchlight",
    _mask("X"):              "log:Avoidance ON",
    _mask("Y"):              "log:Avoidance OFF",
    _mask("F1"):             "log:Buzzer",
    _mask("Select"):         "log:Standing Mode",
}

# Sport API ids -> twin action (ids from unitree_webrtc_connect constants.py)
SPORT_API = {
    1001: "damp", 1002: "balance_stand", 1003: "stop_move", 1004: "recover",
    1005: "lie", 1006: "recover", 1007: "euler", 1008: "move", 1009: "sit",
    1010: "recover", 1013: "body_height", 1016: "greet", 1017: "stretch",
    1020: "content", 1022: "dance", 1023: "dance", 1029: "scrape",
    1031: "jump", 1032: "pounce", 1033: "wiggle", 1036: "love",
    1021: "roll_over", 1030: "front_flip",
}

# sportmodestate "mode" numbers (Unitree sport-mode docs; to verify on the dog)
MODE_ID = {"stand": 1, "action": 0, "walk": 3, "lie": 5, "lock": 6, "damp": 7,
           "recover": 8, "sit": 10, "fallen": 7}   # 0/1/6/7/8/10/12/13 seen on the real dog (2026-12-03)

LED_RGBA = {"white": (1, 1, 1), "red": (1, 0, 0), "yellow": (1, 0.9, 0),
            "blue": (0, 0.3, 1), "green": (0, 1, 0), "cyan": (0, 1, 1),
            "purple": (0.7, 0, 1)}


# =============================================================================
# Model: original Menagerie files + twin additions (camera, IMU sensors, ball, LED)
# =============================================================================
def build_model():
    spec = mujoco.MjSpec.from_file(_MODEL)
    spec.visual.global_.offwidth = max(_CAM_W, CHASE_SIZE[0], spec.visual.global_.offwidth)
    spec.visual.global_.offheight = max(_CAM_H, CHASE_SIZE[1], spec.visual.global_.offheight)
    spec.visual.headlight.ambient = [AMBIENT] * 3
    spec.visual.scale.constraint = DRAG_MARKER_SCALE               # red sphere + line shown while dragging
    base = spec.body("base")

    # camera looking along trunk +x, image up = +z, then pitched down
    r = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]], float)      # columns = camera x, y, z
    a = math.radians(CAMERA_PITCH_DEG)
    ry = np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, (ry @ r).flatten())
    base.add_camera(name="front_cam", pos=list(CAMERA_POS_M), quat=list(q), fovy=_CAM_FOVY)

    # One face LED disc (head light white or LED colour) on the model's round LED below the camera
    fx, fy, fz = FACE_LED_POS_M
    disc = [0.7071068, 0, 0.7071068, 0]                        # cylinder axis along x (facing forward)
    lamp = spec.add_material(name="twin_lamp", emission=1.0, specular=0.5)
    base.add_geom(name="twin_led", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[LED_RADIUS_M, 0.0008, 0],
                  pos=[fx + 0.0008, fy, fz], quat=disc, material="twin_lamp",
                  rgba=[*LED_OFF_RGB, 1], contype=0, conaffinity=0, density=0)
    base.add_light(name="head_light", pos=[fx + 0.01, fy, fz], dir=[1, 0, -0.2],
                   cutoff=35, diffuse=[0, 0, 0], specular=[0, 0, 0], active=False, castshadow=False)   # off until "light on"

    # IMU sensors on the model's existing imu site
    for name, typ in (("imu_gyro", mujoco.mjtSensor.mjSENS_GYRO),
                      ("imu_acc", mujoco.mjtSensor.mjSENS_ACCELEROMETER)):
        spec.add_sensor(name=name, type=typ, objtype=mujoco.mjtObj.mjOBJ_SITE, objname="imu")

    # world modules (twin_world.py -> twin_modules/), all hidden until one is shown
    twin_world.build(spec)

    if BALL_ON:
        r_b = BALL_DIAMETER_M / 2
        ball = spec.worldbody.add_body(name="ball", pos=[BALL_START_M[0], BALL_START_M[1], r_b + 0.001])
        ball.add_freejoint(name="ball_free")
        ball.add_geom(name="ball_geom", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[r_b, 0, 0],
                      mass=BALL_MASS_KG, rgba=list(BALL_RGBA), friction=[0.8, 0.02, 0.01],
                      condim=6)
    return spec.compile()


# =============================================================================
# Leg kinematics (lengths read from the model, not hard-coded)
# =============================================================================
class Legs:
    def __init__(self, m):
        self.jq, self.jv, self.act = [], [], []
        self.hip, self.l1 = {}, {}
        for leg in _LEGS:
            for part in ("hip", "thigh", "calf"):
                j = m.joint(f"{leg}_{part}_joint")
                self.jq.append(m.jnt_qposadr[j.id])
                self.jv.append(m.jnt_dofadr[j.id])
                self.act.append(m.actuator(f"{leg}_{part}").id)
            self.hip[leg] = m.body(f"{leg}_hip").pos.copy()
            self.l1[leg] = float(m.body(f"{leg}_thigh").pos[1])
        self.L2 = abs(float(m.body("FL_calf").pos[2]))
        self.L3 = abs(float(m.geom("FL").pos[2]))
        self.lo = np.array([m.jnt_range[m.joint(f"{l}_{p}_joint").id][0] for l in _LEGS for p in ("hip", "thigh", "calf")])
        self.hi = np.array([m.jnt_range[m.joint(f"{l}_{p}_joint").id][1] for l in _LEGS for p in ("hip", "thigh", "calf")])
        self.foot_geoms = [m.geom(leg).id for leg in _LEGS]
        self.foot_r = float(m.geom("FL").size[0])          # foot sphere radius
        self.foot_mu = m.geom_friction[self.foot_geoms, 0].copy()

    def ik_leg(self, leg, p):
        """Foot position p (trunk frame, relative to trunk origin) -> (hip, thigh, calf)."""
        x, y, z = p - self.hip[leg]
        l1, L2, L3 = self.l1[leg], self.L2, self.L3
        zp = -math.sqrt(max(y * y + z * z - l1 * l1, 1e-6))
        q0 = math.atan2(z, y) - math.atan2(zp, l1)
        c = (x * x + zp * zp - L2 * L2 - L3 * L3) / (2 * L2 * L3)
        q2 = -math.acos(min(1.0, max(-1.0, c)))
        q1 = math.atan2(-x, -zp) - math.atan2(L3 * math.sin(q2), L2 + L3 * math.cos(q2))
        return q0, q1, q2

    def body_pose(self, height, rpy=(0.0, 0.0, 0.0), offsets=None):
        """Joint targets for a trunk at `height` tilted by rpy with feet fixed under the hips.
        offsets: {leg: (dx, dy, dz)} foot offsets in the level frame (gait)."""
        rot = _rpy_to_mat(*rpy)
        out = []
        for leg in _LEGS:
            p = np.array([self.hip[leg][0], self.hip[leg][1] + self.l1[leg], -(height - self.foot_r)])
            if offsets and leg in offsets:
                p = p + np.asarray(offsets[leg])
            out.extend(self.ik_leg(leg, rot.T @ p))
        return np.clip(np.array(out), self.lo, self.hi)


def _rpy_to_mat(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _quat_to_rpy(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def _ik_branch(legs, leg, p, prev_hip):
    """Leg IK that also handles feet above the hip (rearing): picks the hip-roll
    solution closest to the previous one. Matches the dog's own joint readings
    to 0.1 deg RMS (checked on the 2026-12-03 recordings)."""
    x, y, z = p - legs.hip[leg]
    l1, L2, L3 = legs.l1[leg], legs.L2, legs.L3
    r = math.sqrt(max(y * y + z * z - l1 * l1, 1e-9))
    best = None
    for zp in (-r, r):
        q0 = (math.atan2(z, y) - math.atan2(zp, l1) + math.pi) % (2 * math.pi) - math.pi
        if best is None or abs(q0 - prev_hip) < abs(best[0] - prev_hip):
            best = (q0, zp)
    q0, zp = best
    c = (x * x + zp * zp - L2 * L2 - L3 * L3) / (2 * L2 * L3)
    q2 = -math.acos(min(1.0, max(-1.0, c)))
    q1 = math.atan2(-x, -zp) - math.atan2(L3 * math.sin(q2), L2 + L3 * math.cos(q2))
    return q0, q1, q2


_TRUNK_CORNERS = np.array([[sx * TRUNK_HALF_M[0], sy * TRUNK_HALF_M[1], sz * TRUNK_HALF_M[2]]
                           for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])


def load_real_actions(legs):
    """Read the real-dog recordings and turn them into replay tracks:
    t (s), q (12 joint angles from the 20 Hz foot positions), quat (trunk orientation
    relative to the start heading), pos (x, y relative to start in the start heading
    frame; z = trunk height from leg kinematics), mode (the dog's mode numbers)."""
    tracks = {}
    if not REAL_ACTIONS:
        return tracks
    folder = REAL_ACTIONS_DIR if os.path.isabs(REAL_ACTIONS_DIR) else os.path.join(_HERE, REAL_ACTIONS_DIR)
    for kind, name in REAL_MAP.items():
        path = os.path.join(folder, f"{name}_{REAL_TRIAL}.csv")
        if not os.path.exists(path):
            continue
        with open(path, newline="") as fh:
            rows = [r for r in csv.DictReader(fh) if r.get("foot_pos_FR_x") not in (None, "")]
        if len(rows) < 5:
            continue
        t = np.array([float(r["t_s"]) for r in rows])
        feet = np.array([[[float(r[f"foot_pos_{l}_{a}"]) for a in "xyz"] for l in _LEGS] for r in rows])
        rpy = np.array([[float(r[k]) for k in ("roll", "pitch", "yaw")] for r in rows])
        xy = np.array([[float(r["pos_x"]), float(r["pos_y"])] for r in rows])
        mode = [int(float(r["mode"] or 0)) for r in rows]
        # trim: from just before the first motion to just after the last one
        moving = np.abs(np.diff(feet, axis=0)).max(axis=(1, 2)) > 0.001
        changed = [i for i in range(1, len(rows)) if mode[i] != mode[0]]
        idx = np.nonzero(moving)[0]
        if len(idx) == 0 and not changed:
            continue
        starts = ([int(idx[0])] if len(idx) else []) + changed[:1]
        first = min(starts)
        cut = next((i for i in range(first + 1, len(rows)) if mode[i] in REAL_CUT_MODES), len(rows))
        idx = idx[idx < cut]
        last = int(idx[-1]) + 1 if len(idx) else cut - 1
        i0, i1 = max(0, first - 6), min(cut, last + 7)
        rz0 = _rpy_to_mat(0, 0, -rpy[i0, 2])
        q, quat, pos, prev = [], [], [], {l: 0.0 for l in _LEGS}
        for i in range(i0, i1):
            row_q = []
            for k, leg in enumerate(_LEGS):
                a = _ik_branch(legs, leg, feet[i, k], prev[leg])
                prev[leg] = a[0]
                row_q.extend(a)
            q.append(np.clip(row_q, legs.lo, legs.hi))
            rot = rz0 @ _rpy_to_mat(*rpy[i])
            qq = np.zeros(4)
            mujoco.mju_mat2Quat(qq, rot.flatten())
            if quat and np.dot(qq, quat[-1]) < 0:
                qq = -qq
            quat.append(qq)
            low_foot = min((rot @ f)[2] for f in feet[i]) - legs.foot_r
            z = -min(low_foot, (rot @ _TRUNK_CORNERS.T)[2].min())   # lowest foot OR trunk corner on the floor
            dxy = (rz0[:2, :2] @ (xy[i] - xy[i0])) if kind in REAL_TRAVEL else np.zeros(2)
            pos.append([dxy[0], dxy[1], z])
        end_mode = {10: "sit", 6: "lock", 7: "damp"}.get(mode[i1 - 1], "stand")
        tracks[kind] = {"t": t[i0:i1] - t[i0], "q": np.array(q), "quat": np.array(quat),
                        "pos": np.array(pos), "mode": mode[i0:i1], "end": end_mode,
                        "file": os.path.basename(path)}
    return tracks


def _legs(front, rear, **override):
    """12 targets in Unitree order from (hip, thigh, calf) for front and rear legs.
    Right legs get +hip, left legs -hip (as in Unitree's stand example)."""
    out = []
    for leg in _LEGS:
        h, t, c = override.get(leg, front if leg[0] == "F" else rear)
        out.extend((h if leg[1] == "R" else -h, t, c))
    return np.array(out, float)


# Hand-made postures (approximations of the real moves; tune freely)
POSE_LIE    = _legs((0.0, 1.36, -2.65), (0.0, 1.36, -2.65))
POSE_SIT    = _legs((0.0, 0.25, -0.95), (0.0, 2.35, -2.65))
POSE_CROUCH = _legs((0.0, 1.10, -2.20), (0.0, 1.10, -2.20))

# Actions: list of (pose or "stand"/callable(t), seconds to reach it) ; end state
def _wave(leg, base, t_amp, c_amp, hz):
    def f(t):
        out = dict()
        th = base[1] + t_amp * math.sin(2 * math.pi * hz * t)
        ca = base[2] + c_amp * math.sin(2 * math.pi * hz * t)
        out[leg] = (0.0, th, ca)
        return out
    return f


class Twin:
    """Physics + the stand-in for Unitree's sport controller."""

    def __init__(self):
        self.m = build_model()
        self.d = mujoco.MjData(self.m)
        self.legs = Legs(self.m)
        self.base_id = self.m.body("base").id
        self.led_geom = self.m.geom("twin_led").id
        self.light_id = self.m.light("head_light").id
        self.ball_q = self.m.jnt_qposadr[self.m.joint("ball_free").id] if BALL_ON else None
        self.ball_v = self.m.jnt_dofadr[self.m.joint("ball_free").id] if BALL_ON else None
        self.s_gyro = self.m.sensor_adr[self.m.sensor("imu_gyro").id]
        self.s_acc = self.m.sensor_adr[self.m.sensor("imu_acc").id]
        self.mass = float(self.m.body_subtreemass[self.base_id])
        self.robot_geoms = {g for g in range(self.m.ngeom)
                            if self.m.body_rootid[self.m.geom_bodyid[g]] == self.base_id}
        # obstacles stop the walk when the body or legs touch them; feet alone may step on edges
        self.world = twin_world.World(self.m, self.robot_geoms - set(self.legs.foot_geoms))
        self.foot_hips = None             # set on first use (terrain tilt)
        self.terrain = np.zeros(2)        # ground roll, pitch estimate
        self.bump_note_t = -1.0
        self.tracks = load_real_actions(self.legs)
        if REAL_ACTIONS:
            print(f"[twin] real-dog motions: {', '.join(sorted(self.tracks)) or 'none found'}"
                  f"  (from {REAL_ACTIONS_DIR}, take {REAL_TRIAL})", flush=True)
        self.rng = np.random.default_rng()
        self.inbox = queue.Queue()
        self.events = []                  # (sim_time, source, text) for the log
        self.led = {"rgba": (0.2, 0.2, 0.2), "flash_ms": 0, "until": 0.0}
        self.brightness = 0
        self.prev_keys = 0
        self.reset(START_POSTURE)
        if WORLD_ON_START:
            self.world.show(WORLD_ON_START, self.d)

    # ---------------- state ----------------
    def reset(self, posture="stand"):
        mujoco.mj_resetData(self.m, self.d)
        self.next_race = 0.0
        self.d.qpos[0:3] = (0, 0, STAND_HEIGHT_M if posture == "stand" else 0.12)
        self.d.qpos[3:7] = (1, 0, 0, 0)
        tgt = self.legs.body_pose(STAND_HEIGHT_M) if posture == "stand" else POSE_LIE
        self.d.qpos[self.legs.jq] = tgt
        if BALL_ON:
            self.d.qpos[self.ball_q:self.ball_q + 7] = (*BALL_START_M, BALL_DIAMETER_M / 2 + 0.001, 1, 0, 0, 0)
        self.world.reset(self.d)
        self.terrain = np.zeros(2)
        mujoco.mj_forward(self.m, self.d)
        self.mode = "stand" if posture == "stand" else "lie"
        self.target = tgt.copy()
        self.kp = KP
        self.walk_unlocked = False
        self.cmd = np.zeros(3)            # vx, vy, wz (body frame)
        self.cmd_until = 0.0
        self.stick = np.zeros(3)
        self.euler = np.zeros(3)
        self.height = STAND_HEIGHT_M
        self.phase = 0.0
        self.gait_amp = 0.0
        self.action = None                # dict(kind, t0, frames, end)
        self.right = None                 # kinematic righting state
        self.replay = None                # real-dog recording being played
        self.replay_mode = 1
        self.ball_drag = None             # viewer drag target for the ball centre (set by the main loop)
        self.ball_motion = None           # panel: "circle" | "away" | None
        self.ball_key_v = np.zeros(3)     # ball keys: held direction (-1..1 per axis, room frame)
        self.ball_key_until = 0.0         # sim time when held keys time out
        self.ball_hold = None             # ball keys: position the ball is held at (None = physics)
        self.target_dq = np.zeros(12)
        self.boot_pending = BOOT_STAND_UP and posture != "stand"
        self.v_kin = np.zeros(3)          # walking: enforced vx, vy (world), wz
        self.kin_on = False
        self.stance = list(_LEGS)

    def note(self, src, text):
        self.events.append((self.d.time, src, text))
        print(f"[twin {self.d.time:7.2f}s] {src}: {text}", flush=True)

    # ---------------- commands ----------------
    def handle(self, topic, data):
        """Called in the sim thread for every message a script published."""
        t = self.d.time
        if topic == "rt/wirelesscontroller":
            keys = int(data.get("keys", 0))
            if keys and keys != self.prev_keys:
                act = COMBOS.get(keys)
                names = "+".join(n for i, n in enumerate(KEYS_BITMAP) if keys >> i & 1)
                if act is None:
                    self.note("remote", f"{names}: no action mapped")
                else:
                    self.note("remote", f"{names} -> {act}")
                    self.do(act, {})
            self.prev_keys = keys
            lx, ly, rx = float(data.get("lx", 0)), float(data.get("ly", 0)), float(data.get("rx", 0))
            self.stick = np.array([ly * STICK_LIMITS[0], -lx * STICK_LIMITS[1], -rx * STICK_LIMITS[2]])
            return
        if topic in ("rt/api/sport/request", "rt/api/vui/request"):
            api_id = int(data.get("header", {}).get("identity", {}).get("api_id", data.get("api_id", 0)))
            p = data.get("parameter", {})
            if isinstance(p, str):
                try:
                    p = json.loads(p) if p else {}
                except ValueError:
                    p = {}
            if topic.endswith("vui/request"):
                self.vui(api_id, p)
                return
            act = SPORT_API.get(api_id)
            if act is None:
                self.note("sport", f"api {api_id} not simulated")
                return
            if act != "move":
                self.note("sport", f"{api_id} -> {act} {p if p else ''}")
            self.do(act, p)
            return
        if topic == "rt/twin/cmd":                         # twin-only commands (e.g. Quest B button = reset)
            c = str(data.get("cmd", ""))
            if c == "reset":
                self.reset("stand")
                self.note("twin/cmd", "reset to start")
            elif c in twin_world.MODULES or c in ("none", "cycle"):
                self.show_world(c)
            elif c in ("hint", "hint_on", "hint_off"):
                self.toggle_hint({"hint": None, "hint_on": True, "hint_off": False}[c])
            else:
                self.note("twin/cmd", f"unknown command {c!r}")
            return
        if topic.startswith("rt/twin/") and hasattr(self.world, "handle"):
            self.world.handle(topic, data, self.d)       # world module's own messages (e.g. race ghost)
            return
        self.note("pub", f"{topic}: not simulated")

    def vui(self, api_id, p):
        if api_id == 1005:
            self.brightness = int(p.get("brightness", 0))
            self.note("vui", f"brightness {self.brightness}")
        elif api_id == 1007:
            rgb = LED_RGBA.get(str(p.get("color", "white")).lower(), (1, 1, 1))
            self.led = {"rgba": rgb, "flash_ms": int(p.get("flash_cycle", 0) or 0),
                        "until": self.d.time + float(p.get("time", 3600))}
            self.note("vui", f"LED {p.get('color')} flash {self.led['flash_ms']} ms")
        else:
            self.note("vui", f"api {api_id} not simulated")

    def standing(self):
        return (self.mode in ("stand", "walk") and self.action is None and self.right is None
                and self.replay is None)

    def do(self, act, p):
        t = self.d.time
        if act == "damp":
            self.action, self.right, self.replay = None, None, None
            self.mode, self.kp, self.cmd[:] = "damp", 0.0, 0.0
            self.walk_unlocked = False
        elif act == "recover":
            self.recover()
        elif act == "balance_stand":
            if self.mode in ("stand", "walk"):
                self.euler[:] = 0
        elif act == "stop_move":
            self.cmd[:] = 0
            self.cmd_until = 0
        elif act == "move":
            if not self.standing():
                return
            v = np.array([float(p.get("x", 0)), float(p.get("y", 0)), float(p.get("z", 0))])
            self.cmd = np.clip(v, -np.array(MOVE_LIMITS), np.array(MOVE_LIMITS))
            self.cmd_until = t + MOVE_TIMEOUT_S
        elif act == "euler":
            if self.mode in ("stand", "walk"):
                e = np.array([float(p.get("x", 0)), float(p.get("y", 0)), float(p.get("z", 0))])
                self.euler = np.clip(e, -np.array(EULER_LIMITS), np.array(EULER_LIMITS))
        elif act == "body_height":
            self.height = float(np.clip(STAND_HEIGHT_M + float(p.get("data", 0)), 0.18, 0.36))
        elif act == "unlock_walk":
            if self.mode in ("stand", "walk"):
                self.walk_unlocked = True
                self.note("twin", "walking unlocked (sticks active)")
        elif act == "searchlight":
            self.brightness = 0 if self.brightness else 10
        elif act.startswith("log:"):
            self.note("twin", f"{act[4:]}: not simulated")
        elif act in ("sit", "lie", "lock"):
            if self.mode in ("damp", "fallen"):
                return
            if self.start_replay(act):
                return
            if act == "lock":
                self.note("twin", "lock: no recording, holding the stance")
                return
            self.start_action(act, [(POSE_SIT if act == "sit" else POSE_LIE, 1.0)], end=act)
        else:
            self.play(act)

    def recover(self):
        rpy = _quat_to_rpy(self.d.qpos[3:7])
        self.action = None
        self.replay = None
        self.kp = KP
        if self.mode != "sit" and (abs(rpy[0]) > 0.5 or abs(rpy[1]) > 0.8):   # sitting leans back ~0.85 rad on purpose
            # Righting cheat: rotate the trunk back to level (keep yaw) over 1 s.
            self.right = {"t0": self.d.time, "q0": self.d.qpos[3:7].copy(), "z0": float(self.d.qpos[2]),
                          "yaw": rpy[2]}
            self.mode = "recover"
            return
        self.stand_up()

    def stand_up(self):
        kind = ("recover_lie" if self.mode in ("damp", "fallen", "lie") else
                "recover_sit" if self.mode == "sit" else "recover")
        if self.start_replay(kind, mode_name="recover"):
            return
        self.start_action("recover", [(POSE_LIE if self.mode in ("damp", "fallen", "lie") else None, 0.5),
                                      ("stand", 1.2)], end="stand")

    def play(self, act):
        if self.mode not in ("stand", "walk", "sit", "lock"):
            self.note("twin", f"{act}: ignored (dog must be standing)")
            return
        if self.start_replay(act):
            return
        S = "stand"
        fr_up = (0.0, -0.5, -1.0)
        frames = {
            "shake_hands": [(POSE_SIT, 0.8), (lambda t: {"FR": fr_up}, 0.6), (lambda t: {"FR": fr_up}, 2.0), (S, 1.0)],
            "greet":       [(POSE_SIT, 0.8), (_wave("FR", fr_up, 0.35, 0.3, 1.2), 5.0), (S, 1.2)],
            "love":        [(POSE_SIT, 0.8), (lambda t: {"FR": (0, -0.6 + 0.3 * math.sin(6 * t), -1.0),
                                                         "FL": (0, -0.6 + 0.3 * math.sin(6 * t + 1), -1.0)}, 3.5), (S, 1.2)],
            "stretch":     [(_legs((0.0, 0.0, -1.0), (0.0, 0.9, -1.8)), 1.0), (_legs((0.0, 0.0, -1.0), (0.0, 0.9, -1.8)), 2.0), (S, 1.0)],
            "content":     [(POSE_SIT, 0.8), (POSE_SIT, 2.0), (S, 1.2)],
            "scrape":      [(_wave("FR", (0, 0.6, -1.2), 0.3, 0.2, 1.5), 3.0), (S, 0.8)],
            "dance":       [("dance", 10.0), (S, 0.8)],
            "wiggle":      [("wiggle", 4.0), (S, 0.8)],
            "pounce":      [(POSE_CROUCH, 0.6), ("leap", 0.5), (S, 1.2)],
            "jump":        [(POSE_CROUCH, 0.6), ("leap", 0.4), (S, 1.2)],
        }.get(act)
        if frames is None:
            self.note("twin", f"{act}: not simulated")
            return
        self.start_action(act, frames, end="stand")

    def start_replay(self, kind, mode_name="action"):
        """Play a real-dog recording (see load_real_actions). Returns False if none."""
        tr = self.tracks.get(kind)
        if tr is None:
            return False
        d = self.d
        yaw = _quat_to_rpy(d.qpos[3:7])[2]
        self.replay = {"kind": kind, "tr": tr, "t0": d.time, "yaw": yaw, "xy": d.qpos[0:2].copy(),
                       "q_from": d.qpos[self.legs.jq].copy(), "pos_from": d.qpos[0:3].copy(),
                       "quat_from": d.qpos[3:7].copy()}
        self.action = None
        self.mode = mode_name
        self.cmd[:] = 0
        self.kp = REPLAY_KP
        self.note("twin", f"{kind}: real-dog motion ({tr['file']}, {tr['t'][-1]:.1f} s)")
        return True

    def replay_frame(self, tl):
        """Interpolated joint targets, trunk position and orientation (world) at tl."""
        r, tr = self.replay, self.replay["tr"]
        t = tr["t"]
        i = int(np.clip(np.searchsorted(t, tl) - 1, 0, len(t) - 2))
        u = float(np.clip((tl - t[i]) / max(t[i + 1] - t[i], 1e-6), 0, 1))
        q = (1 - u) * tr["q"][i] + u * tr["q"][i + 1]
        dq = (tr["q"][i + 1] - tr["q"][i]) / max(t[i + 1] - t[i], 1e-3)
        p = (1 - u) * tr["pos"][i] + u * tr["pos"][i + 1]
        qq = (1 - u) * tr["quat"][i] + u * tr["quat"][i + 1]
        qy = np.array([math.cos(r["yaw"] / 2), 0, 0, math.sin(r["yaw"] / 2)])
        quat = np.zeros(4)
        mujoco.mju_mulQuat(quat, qy, qq / np.linalg.norm(qq))
        cy, sy = math.cos(r["yaw"]), math.sin(r["yaw"])
        pos = np.array([r["xy"][0] + cy * p[0] - sy * p[1], r["xy"][1] + sy * p[0] + cy * p[1], p[2]])
        return q, dq, pos, quat, tr["mode"][min(i + (u > 0.5), len(t) - 1)]

    def start_action(self, kind, frames, end):
        self.action = {"kind": kind, "t0": self.d.time, "frames": frames, "end": end,
                       "i": 0, "from": self.target.copy(), "ti": self.d.time}
        self.mode = "action" if end == "stand" or kind == "recover" else self.mode
        if kind == "recover":
            self.mode = "recover"
        self.cmd[:] = 0

    # ---------------- control ----------------
    def frame_target(self, spec, t_local):
        if spec is None:
            return self.target.copy()
        if isinstance(spec, np.ndarray):
            return spec
        if spec == "stand":
            return self.legs.body_pose(self.height)
        if spec == "dance":
            r = 0.25 * math.sin(2 * math.pi * 0.8 * t_local)
            p = 0.15 * math.sin(2 * math.pi * 1.6 * t_local)
            return self.legs.body_pose(self.height - 0.03 * (1 + math.sin(2 * math.pi * 1.6 * t_local)), (r, p, 0))
        if spec == "wiggle":
            return self.legs.body_pose(self.height, (0, 0, 0.3 * math.sin(2 * math.pi * 1.5 * t_local)))
        if spec == "leap":
            return self.legs.body_pose(min(0.36, self.height + 0.04))
        if callable(spec):
            base = POSE_SIT.copy()
            for leg, angles in spec(t_local).items():
                i = _LEGS.index(leg) * 3
                h, th, c = angles
                base[i:i + 3] = (h if leg[1] == "R" else -h, th, c)
            return base
        return self.target.copy()

    def control(self):
        m, d, t = self.m, self.d, self.d.time
        if self.boot_pending and t >= BOOT_DELAY_S:
            self.boot_pending = False
            if self.mode == "lie" and self.action is None:
                self.note("twin", "boot: standing up")
                self.recover()
        dt = m.opt.timestep
        assist = False
        tilt_target = np.zeros(2)
        v_cmd = np.zeros(3)

        if self.right is not None:                         # kinematic righting
            r = self.right
            u = min(1.0, (t - r["t0"]) / 1.0)
            q_goal = np.array([math.cos(r["yaw"] / 2), 0, 0, math.sin(r["yaw"] / 2)])
            q0 = r["q0"] if np.dot(r["q0"], q_goal) >= 0 else -r["q0"]
            q = (1 - u) * q0 + u * q_goal                  # normalised lerp is enough here
            d.qpos[3:7] = q / np.linalg.norm(q)
            d.qpos[2] = max(d.qpos[2], (1 - u) * r["z0"] + u * 0.15)
            d.qvel[0:6] = 0
            self.target = POSE_LIE.copy()
            if u >= 1.0:
                self.right = None
                self.mode = "lie"
                self.stand_up()

        elif self.replay is not None:
            r = self.replay
            tl = t - r["t0"]
            q, dq_ref, pos, quat, self.replay_mode = self.replay_frame(tl)
            w = min(1.0, tl / max(REPLAY_BLEND_S, 1e-3))
            w = w * w * (3 - 2 * w)
            self.target = (1 - w) * r["q_from"] + w * q
            self.target_dq = w * dq_ref                     # velocity feed-forward: less lag on fast moves
            pos = (1 - w) * r["pos_from"] + w * pos
            qf = r["quat_from"] if np.dot(r["quat_from"], quat) >= 0 else -r["quat_from"]
            quat = (1 - w) * qf + w * quat
            quat /= np.linalg.norm(quat)
            if r["kind"] in REAL_KINEMATIC:                  # pose exactly as recorded, no physics fight
                d.qfrc_applied[0:6] = 0
                d.qpos[0:3], d.qpos[3:7] = pos, quat
                d.qpos[self.legs.jq] = self.target
                d.qvel[0:6] = 0
                d.qvel[self.legs.jv] = 0
                self.stance = []
            else:
                # body assist toward the recorded trunk pose (stand-in for Unitree's balance control)
                kp, kd = REPLAY_POS_GAINS
                d.qfrc_applied[0:6] = 0
                d.qfrc_applied[0:3] = kp * (pos - d.qpos[0:3]) - kd * d.qvel[0:3]
                fz = d.geom_xpos[self.legs.foot_geoms, 2]
                self.stance = [leg for k, leg in enumerate(_LEGS) if fz[k] < self.legs.foot_r + 0.02]
                if not self.stance:                              # airborne: the assist carries the weight
                    d.qfrc_applied[2] += self.mass * 9.81
                err = np.zeros(3)
                qc, qe = np.zeros(4), np.zeros(4)
                mujoco.mju_negQuat(qc, d.qpos[3:7])
                mujoco.mju_mulQuat(qe, qc, quat)                 # error in the trunk frame
                mujoco.mju_quat2Vel(err, qe, 1.0)
                kr, kdr = REPLAY_ROT_GAINS
                d.qfrc_applied[3:6] = kr * err - kdr * d.qvel[3:6]
            if tl >= r["tr"]["t"][-1]:
                end = r["tr"]["end"]
                self.replay = None
                self.kp = KP
                self.mode = end
                self.euler[:] = 0
                self.note("twin", f"{r['kind']} done -> {end}")
            if self.mode in ("stand", "walk"):
                self.target = self.legs.body_pose(self.height)

        elif self.action is not None:
            a = self.action
            spec, dur = a["frames"][a["i"]]
            tl = t - a["ti"]
            u = min(1.0, tl / max(dur, 1e-3))
            s = u * u * (3 - 2 * u)                       # smoothstep
            goal = self.frame_target(spec, tl)
            name = spec if isinstance(spec, str) else None
            if callable(spec) or name in ("dance", "wiggle"):        # moving frames: blend in, then follow
                w = min(1.0, tl / 0.4)
                self.target = (1 - w) * a["from"] + w * goal
            else:
                self.target = (1 - s) * a["from"] + s * goal
            if name == "leap":
                v_cmd[0] = 1.2 if a["kind"] == "pounce" else 0.8
            if name in ("stand", "dance", "wiggle", "leap"):
                assist = True
                if name == "dance":
                    tilt_target[:] = (0.25 * math.sin(2 * math.pi * 0.8 * tl), 0.15 * math.sin(2 * math.pi * 1.6 * tl))
            if u >= 1.0:
                a["i"] += 1
                a["from"] = self.target.copy()
                a["ti"] = t
                if a["i"] >= len(a["frames"]):
                    self.action = None
                    self.mode = a["end"]
                    if self.mode == "stand":
                        self.euler[:] = 0

        elif self.mode in ("stand", "walk"):
            assist = True
            if t > self.cmd_until:
                self.cmd[:] = 0
            v_cmd = self.cmd.copy()
            if self.walk_unlocked and np.any(np.abs(self.stick) > 0.02):
                v_cmd = self.stick.copy()
            moving = np.any(np.abs(v_cmd) > 0.01)
            self.mode = "walk" if moving else "stand"
            self.gait_amp = min(1.0, self.gait_amp + dt / 0.2) if moving else max(0.0, self.gait_amp - dt / 0.3)
            offsets = None
            self.stance = list(_LEGS)
            if self.gait_amp > 0:
                self.stance = []
                self.phase = (self.phase + GAIT_HZ * dt) % 1.0
                offsets = {}
                for leg in _LEGS:
                    off = 0.0 if leg in ("FR", "RL") else 0.5
                    s = (self.phase + off) % 1.0
                    hx, hy = self.legs.hip[leg][0], self.legs.hip[leg][1]
                    vl = np.array([v_cmd[0] - v_cmd[2] * hy, v_cmd[1] + v_cmd[2] * hx])
                    stride = vl * _SWING_T
                    if s < 0.5:
                        u = s / 0.5
                        dxy, dz = stride * (u - 0.5), STEP_HEIGHT_M * math.sin(math.pi * u)
                    else:
                        u = (s - 0.5) / 0.5
                        dxy, dz = stride * (0.5 - u), 0.0
                        self.stance.append(leg)
                    offsets[leg] = (self.gait_amp * dxy[0], self.gait_amp * dxy[1], self.gait_amp * dz)
            self.target = self.legs.body_pose(self.height, tuple(self.euler), offsets)
            tilt_target[:] = self.euler[:2]
            if TERRAIN_TILT and self.world.shown:
                k = min(1.0, dt / TERRAIN_TAU_S)
                lim = np.array(TERRAIN_MAX_RAD)
                self.terrain += k * (np.clip(self.ground_tilt(), -lim, lim) - self.terrain)
                tilt_target += self.terrain

        # fall detection
        rpy = _quat_to_rpy(d.qpos[3:7])
        if assist and (abs(rpy[0]) > FALL_TILT_RAD or abs(rpy[1]) > FALL_TILT_RAD):
            self.note("twin", "fell over -> legs limp (send Reset / L2+X to get up)")
            self.mode, self.kp, self.action, assist = "fallen", 0.0, None, False

        # joint PD
        q = d.qpos[self.legs.jq]
        dq = d.qvel[self.legs.jv]
        kp = 0.0 if self.mode in ("damp", "fallen") else self.kp
        kd = DAMP_KD if self.mode in ("damp", "fallen") else KD
        dq_ref = self.target_dq if self.replay is not None else 0.0
        tau = kp * (self.target - q) + kd * (dq_ref - dq)
        if GRAVITY_FF and (assist or (self.replay is not None and self.stance)):
            tau += self.weight_ff()
        lo, hi = m.actuator_ctrlrange[self.legs.act, 0], m.actuator_ctrlrange[self.legs.act, 1]
        d.ctrl[self.legs.act] = np.clip(tau, lo, hi)

        # balance assist (stand-in for Unitree's controller), via qfrc_applied so the
        # viewer's mouse pushes (xfrc_applied) still act on top
        if self.replay is None:
            d.qfrc_applied[0:6] = 0
        if not assist:
            self.kin_on = False
            m.geom_friction[self.legs.foot_geoms, 0] = self.legs.foot_mu
        if assist:
            yaw = rpy[2]
            cy, sy = math.cos(yaw), math.sin(yaw)
            v_world = np.array([cy * v_cmd[0] - sy * v_cmd[1], sy * v_cmd[0] + cy * v_cmd[1]])
            rot = d.xmat[self.base_id].reshape(3, 3)
            tq_world = np.zeros(3)
            walking = self.gait_amp > 0 or np.any(np.abs(v_cmd) > 0.01)
            m.geom_friction[self.legs.foot_geoms, 0] = WALK_FOOT_FRICTION if walking else self.legs.foot_mu
            if walking:
                # walking: horizontal speed and yaw rate follow the command (first-order,
                # SPEED_TAU_S) and are enforced after each physics step (see step());
                # height, roll and pitch stay fully physical
                k = min(1.0, dt / SPEED_TAU_S)
                self.v_kin[0:2] += k * (v_world - self.v_kin[0:2])
                self.v_kin[2] += k * (v_cmd[2] - self.v_kin[2])
                self.kin_on = True
                d.qvel[0:2] = self.v_kin[0:2]
                w_world = rot @ d.qvel[3:6]
                w_world[2] = self.v_kin[2]
                d.qvel[3:6] = rot.T @ w_world
            else:
                self.kin_on = False
                self.v_kin[:] = (d.qvel[0], d.qvel[1], (rot @ d.qvel[3:6])[2])
                # standing: a capped force holds the spot, so pushes from the viewer still work
                f = self.mass * ASSIST_VEL_GAIN * (v_world - d.qvel[0:2])
                n = np.linalg.norm(f)
                if n > ASSIST_FORCE_MAX:
                    f *= ASSIST_FORCE_MAX / n
                d.qfrc_applied[0:2] = f
                w_world = rot @ d.qvel[3:6]
                tq_world[2] = ASSIST_YAW_GAIN * (v_cmd[2] - w_world[2])
            # roll/pitch toward the target in the yaw frame
            err_r, err_p = tilt_target[0] - rpy[0], tilt_target[1] - rpy[1]
            w_yaw = np.array([[cy, sy, 0], [-sy, cy, 0], [0, 0, 1]]) @ w_world
            tq_yaw = np.array([ASSIST_TILT_KP * err_r - ASSIST_TILT_KD * w_yaw[0],
                               ASSIST_TILT_KP * err_p - ASSIST_TILT_KD * w_yaw[1], 0])
            tq_world += np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ tq_yaw
            d.qfrc_applied[3:6] = rot.T @ tq_world

        # LED + head light
        L = self.led
        on = True
        if L["flash_ms"] > 0:
            on = (int(t * 1000 / L["flash_ms"]) % 2) == 0
        if t > L["until"]:
            on = False
        b = min(max(self.brightness, 0), 10) / 10.0
        self.m.light_diffuse[self.light_id] = [HEADLIGHT_GAIN * b * c for c in HEADLIGHT_RGB]
        self.m.light_specular[self.light_id] = [0.3 * b] * 3
        self.m.light_active[self.light_id] = b > 0          # fully off: no glint on the face
        if b > 0:                                            # head light wins: bright white disc
            disc = [LED_OFF_RGB[i] + b * (HEADLIGHT_RGB[i] - LED_OFF_RGB[i]) for i in range(3)]
        elif on:                                             # LED colour, dimmer
            disc = [LED_COLOR_GLOW * c for c in L["rgba"][:3]]
        else:
            disc = LED_OFF_RGB
        self.m.geom_rgba[self.led_geom, :3] = disc

    def weight_ff(self):
        """Feed-forward joint torques that carry the body weight on the stance feet
        (tau = J^T f), like the model-based part of a real legged controller."""
        legs = self.stance or list(_LEGS)
        f = np.array([0.0, 0.0, -self.mass * 9.81 / len(legs)])   # each stance foot pushes down
        out = np.zeros(12)
        jacp = np.zeros((3, self.m.nv))
        for leg in legs:
            k = _LEGS.index(leg)
            g = self.legs.foot_geoms[k]
            mujoco.mj_jac(self.m, self.d, jacp, None, self.d.geom_xpos[g], self.m.geom_bodyid[g])
            dofs = self.legs.jv[3 * k:3 * k + 3]
            out[3 * k:3 * k + 3] = jacp[:, dofs].T @ f
        return out

    def step(self):
        while True:
            try:
                topic, data = self.inbox.get_nowait()
            except queue.Empty:
                break
            try:
                self.handle(topic, data)
            except Exception as e:                       # a bad message must not stop the twin
                self.note("twin", f"bad message on {topic}: {e!r}")
        self.control()
        d = self.d
        if BALL_ON:
            self.ball_drive()
        self.world.before_step(d)
        if twin_world.COMPETITION and d.time >= self.next_race:
            self.next_race = d.time + 0.02
            for txt in self.world.update(d, _quat_to_rpy(d.qpos[3:7])[2]):
                self.note("race", txt)
        p0, yaw0 = d.qpos[0:2].copy(), _quat_to_rpy(d.qpos[3:7])[2]
        mujoco.mj_step(self.m, d)
        if BALL_ON:
            self.ball_limits()
        if self.kin_on:                                  # enforce commanded planar motion
            dt = self.m.opt.timestep
            if self.world.shown:
                self.v_kin[0:2] = self.bump_stop(self.v_kin[0:2].copy())
            d.qpos[0:2] = p0 + self.v_kin[0:2] * dt
            dyaw = yaw0 + self.v_kin[2] * dt - _quat_to_rpy(d.qpos[3:7])[2]
            dq = np.array([math.cos(dyaw / 2), 0, 0, math.sin(dyaw / 2)])
            q = np.zeros(4)
            mujoco.mju_mulQuat(q, dq, d.qpos[3:7].copy())
            d.qpos[3:7] = q / np.linalg.norm(q)

    # ---------------- outputs ----------------
    def foot_forces(self):
        f = np.zeros(4)
        c6 = np.zeros(6)
        for i in range(self.d.ncon):
            con = self.d.contact[i]
            for k, g in enumerate(self.legs.foot_geoms):
                if con.geom1 == g or con.geom2 == g:
                    mujoco.mj_contactForce(self.m, self.d, i, c6)
                    f[k] += abs(c6[0])
        return f

    def imu(self):
        q = self.d.qpos[3:7]
        gyro = self.d.sensordata[self.s_gyro:self.s_gyro + 3] + self.rng.normal(0, GYRO_NOISE_STD, 3)
        acc = self.d.sensordata[self.s_acc:self.s_acc + 3] + self.rng.normal(0, ACC_NOISE_STD, 3)
        return {"quaternion": [float(x) for x in q], "gyroscope": [float(x) for x in gyro],
                "accelerometer": [float(x) for x in acc], "rpy": [float(x) for x in _quat_to_rpy(q)],
                "temperature": 40}

    def sport_state(self):
        d = self.d
        rot = d.xmat[self.base_id].reshape(3, 3)
        v_body = rot.T @ d.qvel[0:3]
        ff = self.foot_forces()
        return {"stamp": {"sec": int(d.time), "nanosec": int((d.time % 1) * 1e9)},
                "mode": self.replay_mode if self.replay is not None else MODE_ID.get(self.mode, 0),
                "progress": 0.0,
                "gait_type": 1 if self.mode == "walk" else 0,
                "foot_raise_height": STEP_HEIGHT_M, "position": [float(x) for x in d.qpos[0:3]],
                "body_height": float(d.qpos[2]), "velocity": [float(x) for x in v_body],
                "yaw_speed": float((rot @ d.qvel[3:6])[2]), "range_obstacle": [0.0] * 4,
                "foot_force": [int(x) for x in ff], "imu_state": self.imu(),
                "foot_position_body": [float(x) for g in self.legs.foot_geoms
                                       for x in rot.T @ (d.geom_xpos[g] - d.xpos[self.base_id])],
                "twin": {"mode_name": self.mode, "walk_unlocked": self.walk_unlocked,
                         "action": (self.action["kind"] if self.action else
                                    self.replay["kind"] if self.replay else None)}}

    def low_state(self):
        d = self.d
        q = d.qpos[self.legs.jq] + self.rng.normal(0, JOINT_NOISE_STD, 12) if JOINT_NOISE_STD else d.qpos[self.legs.jq]
        motors = [{"mode": 1, "q": float(q[i]), "dq": float(d.qvel[self.legs.jv[i]]),
                   "tau_est": float(d.actuator_force[self.legs.act[i]]), "temperature": 35, "lost": 0}
                  for i in range(12)]
        motors += [{"mode": 0, "q": 0.0, "dq": 0.0, "tau_est": 0.0, "temperature": 0, "lost": 0}] * 8
        return {"imu_state": self.imu(), "motor_state": motors,
                "bms_state": {"soc": 100, "current": 0, "cycle": 0},
                "foot_force": [int(x) for x in self.foot_forces()], "power_v": 28.0}

    # ---------------- world modules (twin_world.py) ----------------
    def show_world(self, cmd):
        """cmd: "course" / "maze" = toggle that one (others hidden), "cycle", "none"."""
        if cmd == "cycle":
            txt = self.world.cycle(self.d)
        elif cmd == "none":
            txt = self.world.show(None, self.d)
        else:
            txt = self.world.toggle(cmd, self.d)
        mujoco.mj_forward(self.m, self.d)
        self.note("twin", txt)

    def toggle_hint(self, on=None):
        """Maze way-out arrows on/off (on=None flips). Worlds without a maze ignore it."""
        if hasattr(self.world, "toggle_hint"):
            self.note("twin", self.world.toggle_hint(on))
        else:
            self.note("twin", "this world has no way-out hint")

    def bump_stop(self, v):
        """Walking: remove the part of the enforced velocity v (world xy) that pushes into an obstacle."""
        v, hit = self.world.bump_stop(self.d, v)
        if hit and self.d.time - self.bump_note_t > 2.0:
            self.bump_note_t = self.d.time
            self.note("twin", "bump: obstacle in the way")
        return v

    def ground_tilt(self):
        """Roll, pitch of the ground under the feet (yaw frame), from the lower foot of each pair."""
        d = self.d
        fz = d.geom_xpos[self.legs.foot_geoms, 2]          # FR, FL, RR, RL
        if self.foot_hips is None:
            hx = np.array([self.legs.hip[l][0] for l in _LEGS])
            hy = np.array([self.legs.hip[l][1] for l in _LEGS])
            self.foot_hips = (hx[[0, 1]].mean() - hx[[2, 3]].mean(), hy[[1, 3]].mean() - hy[[0, 2]].mean())
        dx, dy = self.foot_hips
        front, rear = min(fz[0], fz[1]), min(fz[2], fz[3])
        left, right = min(fz[1], fz[3]), min(fz[0], fz[2])
        pitch = -math.atan2(front - rear, dx)              # nose up on an up-slope (MuJoCo: + pitch = nose down)
        roll = math.atan2(left - right, dy)                # + roll = left side up
        return np.array([roll, pitch])

    # ---------------- ball helpers ----------------
    def _ball_frame(self):
        """Ball position, dog position (xy) and the dog's heading unit vectors."""
        yaw = _quat_to_rpy(self.d.qpos[3:7])[2]
        fwd = np.array([math.cos(yaw), math.sin(yaw)])
        left = np.array([-fwd[1], fwd[0]])
        return self.d.qpos[self.ball_q:self.ball_q + 3], self.d.qpos[0:2].copy(), fwd, left

    def ball_drive(self):
        """Before each physics step: viewer drag (ball follows the mouse) or a panel roll."""
        d, dt, r_b = self.d, self.m.opt.timestep, BALL_DIAMETER_M / 2
        bq, bv = self.ball_q, self.ball_v
        body = self.m.body("ball").id
        if self.ball_hold is not None and (self.ball_drag is not None or self.ball_motion is not None
                                           or np.linalg.norm(d.qpos[bq:bq + 3] - self.ball_hold) > 0.05):
            self.ball_hold = None                            # dragged, rolled or moved elsewhere (b, reset)
            self.ball_key_v[:] = 0
        if self.ball_drag is None and self.ball_motion is None and \
                (self.ball_hold is not None or self.ball_key_v.any()):
            if d.time > self.ball_key_until:
                self.ball_key_v[:] = 0
            v = self.ball_key_v.copy()
            n = np.linalg.norm(v[:2])
            if BALL_KEY_DIAG_SAME_SPEED and n > 1:
                v[:2] /= n
            v *= (BALL_KEY_SPEED_MS, BALL_KEY_SPEED_MS, BALL_KEY_SPEED_Z_MS)
            if not BALL_KEY_HOLD and not v.any():
                self.ball_hold = None                        # keys released: physics again
                d.qfrc_applied[bv + 2] = 0.0
                return
            now = (self.ball_hold if self.ball_hold is not None else d.qpos[bq:bq + 3]).copy()
            new = now + v * dt
            new[2] = min(max(new[2], r_b), BALL_MAX_HEIGHT_M + r_b)
            self.ball_hold = new                             # where the step below takes it
            d.qpos[bq:bq + 3] = now
            d.qvel[bv:bv + 3] = (new - now) / dt
            d.qvel[bv + 3:bv + 6] = 0
            d.qfrc_applied[bv + 2] = self.m.body_mass[body] * -self.m.opt.gravity[2]   # float: cancel gravity
            return
        d.qfrc_applied[bv + 2] = 0.0
        if self.ball_drag is not None:
            tgt = np.array(self.ball_drag, float)
            tgt[2] = min(max(tgt[2], r_b), BALL_MAX_HEIGHT_M + r_b)
            step = tgt - d.qpos[bq:bq + 3]
            n = np.linalg.norm(step)
            if n > BALL_MAX_SPEED_MS * dt:                   # follow the mouse, but never faster than the cap
                step *= BALL_MAX_SPEED_MS * dt / n
            d.qpos[bq:bq + 3] += step
            d.qvel[bv:bv + 3] = step / dt
            d.qvel[bv + 3:bv + 6] = 0
            d.xfrc_applied[body] = 0                         # no spring
            self.ball_motion = None
        elif self.ball_motion is not None:
            pos, dog, fwd, left = self._ball_frame()
            rel = pos[:2] - dog
            dist = max(np.linalg.norm(rel), 1e-6)
            radial = rel / dist
            if self.ball_motion == "circle":
                v = np.array([-radial[1], radial[0]]) * BALL_ROLL_SPEED_MS
                v += radial * (self.ball_circle_r - dist) * 2.0     # hold the radius
            else:                                                     # "away"
                v = radial * BALL_ROLL_SPEED_MS
            d.qvel[bv:bv + 2] = v

    def ball_limits(self):
        """After each physics step: height, speed and area limits for the ball."""
        d, r_b = self.d, BALL_DIAMETER_M / 2
        bq, bv = self.ball_q, self.ball_v
        if d.qpos[bq + 2] > BALL_MAX_HEIGHT_M + r_b:
            d.qpos[bq + 2] = BALL_MAX_HEIGHT_M + r_b
            d.qvel[bv + 2] = min(d.qvel[bv + 2], 0.0)
        v = d.qvel[bv:bv + 3]
        n = np.linalg.norm(v)
        if n > BALL_MAX_SPEED_MS:
            d.qvel[bv:bv + 3] = v * BALL_MAX_SPEED_MS / n
        rel = d.qpos[bq:bq + 2] - d.qpos[0:2]
        dist = np.linalg.norm(rel)
        if dist > BALL_AREA_M:
            d.qpos[bq:bq + 2] = d.qpos[0:2] + rel * BALL_AREA_M / dist
            out = d.qvel[bv:bv + 2] @ (rel / dist)
            if out > 0:
                d.qvel[bv:bv + 2] -= out * rel / dist
            if self.ball_motion == "away":
                self.ball_motion = None
        if self.ball_hold is not None:                       # keys: stay in sync with the limits above
            self.ball_hold[:2] = d.qpos[bq:bq + 2]

    def ball_key(self, v=None, step=None):
        """Panel ball keys: v = held direction (x, y, z in -1..1, room frame), step = one tap."""
        if not (BALL_ON and BALL_KEYS_ON):
            return
        bq, bv, r_b = self.ball_q, self.ball_v, BALL_DIAMETER_M / 2
        self.ball_motion = None
        if step is not None:
            pos = (self.ball_hold if self.ball_hold is not None else self.d.qpos[bq:bq + 3]).copy()
            pos += np.clip(np.array(step, float), -1, 1) * BALL_KEY_STEP_M
            pos[2] = min(max(pos[2], r_b), BALL_MAX_HEIGHT_M + r_b)
            self.ball_hold = pos
            self.d.qpos[bq:bq + 3] = pos
            self.d.qvel[bv:bv + 6] = 0
        if v is not None:
            self.ball_key_v[:] = np.clip(np.array(v, float), -1, 1)
            self.ball_key_until = self.d.time + BALL_KEY_TIMEOUT_S
            if self.ball_hold is None and self.ball_key_v.any():
                self.ball_hold = self.d.qpos[bq:bq + 3].copy()

    def ball_cmd(self, name):
        """Panel ball pad: front, closer, farther, left, right (dog's view), circle, away, stop."""
        if not BALL_ON:
            return
        if name == "front":
            self.ball_motion = None
            self.ball_in_front()
            return
        pos, dog, fwd, left = self._ball_frame()
        if name in ("circle", "away"):
            self.ball_circle_r = float(np.linalg.norm(pos[:2] - dog))
            self.ball_motion = name
            return
        if name == "stop":
            self.ball_motion = None
            self.d.qvel[self.ball_v:self.ball_v + 6] = 0
            return
        rel = pos[:2] - dog
        dist = max(np.linalg.norm(rel), 1e-6)
        move = {"closer": -rel / dist, "farther": rel / dist, "left": left, "right": -left}.get(name)
        if move is None:
            return
        new = pos[:2] + move * BALL_STEP_M
        if name == "closer" and np.linalg.norm(new - dog) < 0.35:      # not into the dog
            return
        self.ball_motion = None
        self.d.qpos[self.ball_q:self.ball_q + 3] = (*new, BALL_DIAMETER_M / 2 + 0.001)
        self.d.qvel[self.ball_v:self.ball_v + 6] = 0

    def ball_in_front(self, dist=BALL_KEY_DIST_M):
        if not BALL_ON:
            return
        yaw = _quat_to_rpy(self.d.qpos[3:7])[2]
        x, y = self.d.qpos[0] + dist * math.cos(yaw), self.d.qpos[1] + dist * math.sin(yaw)
        self.d.qpos[self.ball_q:self.ball_q + 7] = (x, y, BALL_DIAMETER_M / 2 + 0.001, 1, 0, 0, 0)
        self.d.qvel[self.ball_v:self.ball_v + 6] = 0


# =============================================================================
# Network side: stands in for the dog's WebRTC connection (newline-JSON over TCP)
# =============================================================================
class Server:
    def __init__(self, twin):
        self.twin = twin
        self.clients = {}                 # writer -> {"subs": set, "video": bool, "q": asyncio.Queue}
        self.loop = asyncio.new_event_loop()

    def start(self):
        """Start the server thread; returns an error text if the port cannot be opened."""
        self.ready, self.error = threading.Event(), None
        threading.Thread(target=self._run, daemon=True).start()
        self.ready.wait(5)
        return self.error

    def _run(self):
        asyncio.set_event_loop(self.loop)
        try:
            self.loop.run_until_complete(asyncio.start_server(self._client, HOST, PORT, limit=2 ** 22))
        except OSError as e:
            self.error = (f"port {PORT} is already in use ({e.strerror}). Is another twin still running? "
                          f"Quit it first (q + Enter in its terminal, or close its viewer).")
            self.ready.set()
            return
        print(f"[twin] listening on {HOST}:{PORT} - start scripts with run_with_twin.sh", flush=True)
        self.ready.set()
        self.loop.run_forever()

    async def _client(self, reader, writer):
        c = {"subs": set(), "video": False, "q": asyncio.Queue(maxsize=64)}
        self.clients[writer] = c
        self.twin.note("net", "script connected")
        sender = asyncio.create_task(self._sender(writer, c))
        try:
            while True:
                line = await reader.readline()
                if not line:
                    break
                try:
                    msg = json.loads(line)
                except ValueError:
                    continue
                op = msg.get("op")
                if op == "pub":
                    self.twin.inbox.put((msg.get("topic", ""), msg.get("data") or {}))
                elif op == "req":
                    self.twin.inbox.put((msg.get("topic", ""), msg.get("data") or {}))
                    self._queue(c, {"type": "resp", "id": msg.get("id"), "topic": msg.get("topic"),
                                    "data": {"header": {"status": {"code": 0}}, "data": ""}})
                elif op == "sub":
                    c["subs"].add(msg.get("topic"))
                elif op == "unsub":
                    c["subs"].discard(msg.get("topic"))
                elif op == "video":
                    c["video"] = bool(msg.get("on"))
        except (ConnectionError, asyncio.IncompleteReadError):
            pass
        finally:
            sender.cancel()
            self.clients.pop(writer, None)
            self.twin.note("net", "script disconnected")
            # like the real dog's safety: a vanished client should not leave it walking
            self.twin.inbox.put(("rt/api/sport/request", {"api_id": 1003}))
            try:
                writer.close()
            except Exception:
                pass

    def _queue(self, c, item):
        try:
            c["q"].put_nowait(item)
        except asyncio.QueueFull:
            pass                                         # slow client: drop, like UDP video

    async def _sender(self, writer, c):
        try:
            while True:
                item = await c["q"].get()
                if isinstance(item, bytes):
                    writer.write(json.dumps({"type": "video", "len": len(item)}).encode() + b"\n" + item)
                else:
                    writer.write(json.dumps(item).encode() + b"\n")
                await writer.drain()
        except (ConnectionError, asyncio.CancelledError):
            pass

    # thread-safe publish helpers (called from the sim thread)
    def publish(self, topic, data):
        def go():
            for c in list(self.clients.values()):
                if topic in c["subs"]:
                    self._queue(c, {"type": "msg", "topic": topic, "data": data})
        self.loop.call_soon_threadsafe(go)

    def wants(self, topic):
        return any(topic in c["subs"] for c in self.clients.values())

    def wants_video(self):
        return any(c["video"] for c in self.clients.values())

    def publish_video(self, jpeg):
        def go():
            for c in list(self.clients.values()):
                if c["video"] and c["q"].qsize() < 8:
                    self._queue(c, jpeg)
        self.loop.call_soon_threadsafe(go)



# =============================================================================
# Browser control panel (stdlib http.server; buttons -> same inbox as scripts)
# =============================================================================
PANEL_ACTIONS = [("recover", "Stand up"), ("sit", "Sit"), ("lie", "Lie down"), ("damp", "E-STOP (damping)"),
                 ("shake_hands", "Shake hands"), ("greet", "Greet"), ("love", "Love"), ("stretch", "Stretch"),
                 ("content", "Content"), ("scrape", "Scrape"), ("wiggle", "Wiggle hips"), ("dance", "Dance"),
                 ("pounce", "Pounce"), ("jump", "Jump forward"), ("ball", "Ball in front"), ("course", "Obstacle course on/off"),
                 ("maze", "Maze on/off (new maze)"), ("hint", "Maze way-out arrows on/off"), ("follow", "Camera follow on/off"),
                 ("reset", "Reset twin to start")]

PANEL_HTML = """<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Go2 twin panel</title>
<style>
:root{--bg:#f6f7f9;--fg:#1d2330;--card:#fff;--line:#d9dde5;--acc:#2f6fdb;--stop:#c62828}
@media (prefers-color-scheme:dark){:root{--bg:#15181e;--fg:#e8ebf1;--card:#1f242c;--line:#323946;--acc:#5b8ff0;--stop:#e05252}}
body{margin:0;background:var(--bg);color:var(--fg);font:15px/1.4 -apple-system,system-ui,sans-serif}
main{max-width:720px;margin:0 auto;padding:16px}
h1{font-size:18px;margin:0 0 4px}.sub{opacity:.7;margin:0 0 14px}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:14px;margin-bottom:14px}
.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(130px,1fr));gap:8px}
button{font:inherit;padding:12px 8px;border-radius:9px;border:1px solid var(--line);background:var(--bg);color:var(--fg);cursor:pointer;user-select:none;-webkit-user-select:none;touch-action:none}
button:active,button.on{background:var(--acc);color:#fff;border-color:var(--acc)}
button.stop{background:var(--stop);color:#fff;border-color:var(--stop);font-weight:600}
.pad{display:grid;grid-template-columns:repeat(3,72px);grid-template-rows:repeat(3,56px);gap:8px;justify-content:center}
.pad button{font-size:22px;padding:0}
.row{display:flex;gap:16px;flex-wrap:wrap;align-items:center;justify-content:center;margin-top:12px}
label{display:flex;gap:8px;align-items:center}
#st{font-family:ui-monospace,Menlo,monospace;font-size:13px;white-space:pre-wrap}
</style></head><body><main>
<h1>Go2 digital twin</h1><p class="sub">Simulation only. Buttons act on the twin, never on the real dog.</p>
<div class="card"><div class="grid" id="acts"></div></div>
<div class="card">
 <div class="pad">
  <button data-m="0,0,1">&#8634;</button><button data-m="1,0,0">&#9650;</button><button data-m="0,0,-1">&#8635;</button>
  <button data-m="0,1,0">&#9664;</button><button class="stop" id="halt">STOP</button><button data-m="0,-1,0">&#9654;</button>
  <span></span><button data-m="-1,0,0">&#9660;</button><span></span>
 </div>
 <div class="row">
  <label>walk <input id="vx" type="range" min="0.1" max="1.5" step="0.1" value="VX"><span id="vxv"></span> m/s</label>
  <label>turn <input id="wz" type="range" min="0.2" max="2.5" step="0.1" value="WZ"><span id="wzv"></span> rad/s</label>
 </div>
 <p class="sub" style="text-align:center;margin:10px 0 0">Hold an arrow to walk or turn; release = stop. Keyboard: W A S D, Q E to turn, Space = STOP.</p>
</div>
<div class="card"><h1 style="font-size:15px">Ball <span class="sub">(left/right as the dog sees it)</span></h1>
 <div class="pad" id="bpad">
  <button data-b="circle" title="roll around the dog">&#10227;</button><button data-b="farther" title="farther">&#9650;</button><button data-b="away" title="roll away">&#8689;</button>
  <button data-b="left" title="dog's left">&#9664;</button><button data-b="front" title="1.5 m in front">&#9679;</button><button data-b="right" title="dog's right">&#9654;</button>
  <span></span><button data-b="closer" title="closer">&#9660;</button><button data-b="stop" title="stop the ball">&#9632;</button>
 </div>
 <p class="sub" style="text-align:center;margin:10px 0 0">&#9650;&#9660;&#9664;&#9654; move one step &middot; &#9679; in front &middot; &#10227; roll around the dog &middot; &#8689; roll away &middot; &#9632; stop</p>
 <p class="sub" style="text-align:center;margin:6px 0 0" id="bkeys">Keyboard (this tab active): hold the arrow keys to move the ball across the room (&#8593; = away from the start, two arrows = diagonal), Page Up / Page Down = up / down, a quick tap = one small step.</p>
</div>
<div class="card" id="racecard"><label>player <input id="pname" maxlength="20" placeholder="name or initials"
 style="font:inherit;padding:6px;border-radius:6px;border:1px solid var(--line);background:var(--bg);color:var(--fg)"></label>
 <div id="race" style="font-family:ui-monospace,Menlo,monospace;font-size:13px;white-space:pre-wrap;margin-top:8px"></div></div>
<div class="card"><div id="st">connecting...</div></div>
</main><script>
const ACTS=ACTIONS, VY=VYDEF;
const post=(o)=>fetch('/cmd',{method:'POST',body:JSON.stringify(o)}).catch(()=>{});
const g=document.getElementById('acts');
for(const [k,l] of ACTS){const b=document.createElement('button');b.textContent=l;if(k==='damp')b.className='stop';b.onclick=()=>post({act:k});g.appendChild(b);}
const vx=document.getElementById('vx'),wz=document.getElementById('wz');
const lab=()=>{vxv.textContent=vx.value;wzv.textContent=wz.value};vx.oninput=wz.oninput=lab;lab();
let dir=null,timer=null;
function send(){if(!dir)return;post({move:[dir[0]*vx.value,dir[1]*VY*vx.value/VXDEF,dir[2]*wz.value]});}
function start(d,btn){dir=d;send();clearInterval(timer);timer=setInterval(send,100);if(btn)btn.classList.add('on');}
function stop(){if(dir===null&&timer===null)return;dir=null;clearInterval(timer);timer=null;post({act:'stop_move'});document.querySelectorAll('.pad .on').forEach(b=>b.classList.remove('on'));}
document.querySelectorAll('[data-m]').forEach(b=>{const d=b.dataset.m.split(',').map(Number);
 b.addEventListener('pointerdown',e=>{e.preventDefault();b.setPointerCapture(e.pointerId);start(d,b)});
 ['pointerup','pointercancel','lostpointercapture'].forEach(ev=>b.addEventListener(ev,stop));});
document.querySelectorAll('[data-b]').forEach(b=>b.onclick=()=>post({ball:b.dataset.b}));
document.getElementById('halt').onclick=()=>{stop();post({act:'stop_move'})};
const K={w:[1,0,0],s:[-1,0,0],a:[0,1,0],d:[0,-1,0],q:[0,0,1],e:[0,0,-1]};let held=null;
addEventListener('keydown',e=>{if(e.repeat)return;const k=e.key.toLowerCase();if(k===' '){e.preventDefault();stop();post({act:'stop_move'});return}if(K[k]){held=k;start(K[k])}});
addEventListener('keyup',e=>{if(e.key.toLowerCase()===held){held=null;stop()}});
addEventListener('blur',stop);
const BK={ArrowUp:[1,0,0],ArrowDown:[-1,0,0],ArrowLeft:[0,1,0],ArrowRight:[0,-1,0],PageUp:[0,0,1],PageDown:[0,0,-1]};
const bheld=new Map();let btimer=null;
function bvel(){const v=[0,0,0],now=performance.now();for(const [k,t0] of bheld)if(now-t0>=TAP_MS)BK[k].forEach((c,i)=>v[i]+=c);return v.map(c=>Math.max(-1,Math.min(1,c)));}
function bsend(){post({ballkey:{v:bvel()}});if(!bheld.size){clearInterval(btimer);btimer=null;}}
if(BKEYS){addEventListener('keydown',e=>{if(!BK[e.key]||e.target===pname)return;e.preventDefault();if(e.repeat||bheld.has(e.key))return;
 bheld.set(e.key,performance.now());post({ballkey:{step:BK[e.key]}});if(!btimer)btimer=setInterval(bsend,100);});
 addEventListener('keyup',e=>{if(!bheld.has(e.key))return;bheld.delete(e.key);bsend();});
 addEventListener('blur',()=>{bheld.clear();bsend();});}else{bkeys.style.display='none';}
async function poll(){try{const r=await fetch('/state');const s=await r.json();
 st.textContent=`mode     ${s.mode}\naction   ${s.action}\nheight   ${s.height.toFixed(2)} m\nheading  ${s.yaw.toFixed(0)} deg\nposition x ${s.x.toFixed(2)}  y ${s.y.toFixed(2)} m\nLED      ${s.led}\nscripts  ${s.clients} connected`;
 const R=s.race||{};racecard.style.display=R.on?'':'none';
 if(R.on){if(document.activeElement!==pname)pname.value=R.player;const f=v=>{const m=Math.floor(v/60);return m+':'+(v%60).toFixed(1).padStart(4,'0')};
  let t=`world    ${R.world||'-'}\ntimer    ${R.time_s==null?'-':f(R.time_s)}`;
  if(R.state==='finished'){t+=`\n\nFINISHED, rank ${R.rank}`;for(const r of R.ranking)t+=`\n${r.you?'>':' '} ${String(r.rank).padStart(2)}. ${r.name.padEnd(12)} ${f(r.seconds)}`;}
  race.textContent=t;}}
 catch(e){st.textContent='twin not reachable (is go2_twin.py running?)'}setTimeout(poll,250)}
pname.addEventListener('change',()=>post({name:pname.value}));
pname.addEventListener('keydown',e=>{e.stopPropagation();if(e.key==='Enter')pname.blur()});
poll();
</script></body></html>"""


def start_panel(twin, server):
    page = (PANEL_HTML.replace("ACTIONS", json.dumps(PANEL_ACTIONS))
            .replace("TAP_MS", str(int(BALL_KEY_TAP_S * 1000))).replace("BKEYS", "true" if BALL_KEYS_ON and BALL_ON else "false")
            .replace("VYDEF", str(PANEL_SPEED[1])).replace("VXDEF", str(PANEL_SPEED[0]))
            .replace('value="VX"', f'value="{PANEL_SPEED[0]}"').replace('value="WZ"', f'value="{PANEL_SPEED[2]}"'))
    page_bytes = page.encode()

    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, code, body, ctype):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/state":
                rpy = _quat_to_rpy(twin.d.qpos[3:7])
                L = twin.led
                led = "off" if twin.d.time > L["until"] or L["rgba"] == (0.2, 0.2, 0.2) else \
                    next((n for n, c in LED_RGBA.items() if tuple(c) == tuple(L["rgba"])), "on")
                if L["flash_ms"] and led != "off":
                    led += f" (flashing {L['flash_ms']} ms)"
                st = {"mode": twin.mode, "action": twin.action["kind"] if twin.action else "-",
                      "height": float(twin.d.qpos[2]), "yaw": math.degrees(rpy[2]),
                      "x": float(twin.d.qpos[0]), "y": float(twin.d.qpos[1]), "led": led,
                      "clients": len(server.clients), "race": twin.world.status(twin.d.time)}
                self._send(200, json.dumps(st).encode(), "application/json")
            else:
                self._send(200, page_bytes, "text/html; charset=utf-8")

        def do_POST(self):
            try:
                msg = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0)) or 0) or b"{}")
            except ValueError:
                msg = {}
            if "move" in msg:
                vx, vy, wz = (float(v) for v in msg["move"])
                twin.inbox.put(("rt/api/sport/request", {"api_id": 1008, "parameter": {"x": vx, "y": vy, "z": wz}}))
            elif "act" in msg:
                twin.inbox.put(("twin/panel", {"act": str(msg["act"])}))
            elif "name" in msg:
                twin.inbox.put(("twin/key", {"k": "name", "name": str(msg["name"])}))
            elif "ball" in msg:
                twin.inbox.put(("twin/panel", {"act": "ball:" + str(msg["ball"])}))
            elif "ballkey" in msg:
                k = msg["ballkey"]
                twin.inbox.put(("twin/ballkey", {"v": k.get("v"), "step": k.get("step")}))
            self._send(204, b"", "text/plain")

    httpd = http.server.ThreadingHTTPServer((HOST, PANEL_PORT), Handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    print(f"[twin] control panel: http://{HOST}:{PANEL_PORT}", flush=True)
    return httpd

# =============================================================================
# Main loop
# =============================================================================
def overlay(twin):
    """Two text columns for the viewer: labels and values."""
    rpy = _quat_to_rpy(twin.d.qpos[3:7])
    act = twin.action["kind"] if twin.action else "-"
    keys = "  ".join(f"{k} {({'1': 'stand', '2': 'sit', '0': 'e-stop', 'b': 'ball'})[v]}"
                     for k, v in VIEWER_KEYS.items())
    keys += f"  {WORLD_VIEWER_KEY} world  Return hint"
    left = f"DIGITAL TWIN {WINDOW_LABEL}".strip() + "\nmode\naction\nwalking\nheight\nyaw\nworld\nkeys"
    right = (f"(simulation)\n{twin.mode}\n{act}\n{'unlocked' if twin.walk_unlocked else 'locked'}\n"
             f"{twin.d.qpos[2]:.2f} m\n{math.degrees(rpy[2]):+.0f} deg\n{(twin.world.shown or '-') + (' + way-out hint' if twin.world.shown == 'maze' and getattr(twin.world, 'hint_on', False) else '')}\n{keys}")
    st = twin.world.status(twin.d.time)
    if st.get("on"):
        left += "\nplayer\ntimer"
        right += f"\n{st['player']}\n" + (twin_world.fmt_time(st["time_s"]) if st["time_s"] is not None else "-")
    return left, right


def ranking_lines(st):
    """Text lines for the ranking box after a finish (None when there is nothing to show)."""
    if st.get("state") != "finished":
        return None
    lines = [f"FINISHED {st['world']}: {twin_world.fmt_time(st['time_s'])}  (rank {st['rank']})"]
    for r in st["ranking"]:
        lines.append(f"{'>' if r['you'] else ' '} {r['rank']:>2}. {r['name'][:12]:<12} {twin_world.fmt_time(r['seconds'])}")
    return lines


def draw_competition(img, st):
    """Timer (top right) or ranking box (centre) drawn into a BGR camera image, in place."""
    if not st.get("on") or cv2 is None:
        return img
    h, w = img.shape[:2]
    k = h / 720
    font = cv2.FONT_HERSHEY_DUPLEX
    lines = ranking_lines(st)
    if lines:
        sc = 0.9 * k
        th = max(1, int(2 * k))
        lh = int(42 * k)
        bw = int(max(cv2.getTextSize(l, font, sc, th)[0][0] for l in lines) + 40 * k)
        bh = lh * len(lines) + int(24 * k)
        x0, y0 = (w - bw) // 2, int(h * 0.12)
        roi = img[y0:y0 + bh, x0:x0 + bw]
        roi[:] = (roi * 0.35).astype(img.dtype)
        for i, l in enumerate(lines):
            col = (40, 200, 255) if i == 0 else ((80, 255, 120) if l.startswith(">") else (255, 255, 255))
            cv2.putText(img, l, (x0 + int(20 * k), y0 + lh * (i + 1)), font, sc, col, th, cv2.LINE_AA)
    elif st["time_s"] is not None:
        txt = twin_world.fmt_time(st["time_s"])
        sc, th = 1.1 * k, max(1, int(2 * k))
        (tw, tht), _ = cv2.getTextSize(txt, font, sc, th)
        x0, y0 = w - tw - int(30 * k), int(20 * k)
        img[y0:y0 + tht + int(20 * k), x0 - int(10 * k):w - int(10 * k)] //= 3
        cv2.putText(img, txt, (x0, y0 + tht + int(8 * k)), font, sc, (255, 255, 255), th, cv2.LINE_AA)
    return img


def main():
    global SHOW_VIEWER
    if "--headless" in sys.argv:
        SHOW_VIEWER = False
    twin = Twin()
    if twin_world.COMPETITION and ASK_PLAYER_NAME and sys.stdin.isatty():
        try:
            print(twin.world.set_player(input("[twin] player name or initials (Enter = "
                                              f"{twin_world.DEFAULT_PLAYER}): ")), flush=True)
        except EOFError:
            pass
    server = Server(twin)
    err = server.start()
    if err:
        sys.exit(f"[twin] ERROR: {err}")
    log_path = log_fh = None
    if LOG_ON:
        os.makedirs(_LOG_DIR, exist_ok=True)
        log_path = os.path.join(_LOG_DIR, f"go2_twin_{datetime.now():%Y%m%d_%H%M%S}.csv")
        log_fh = open(log_path, "w", newline="")
        log = csv.writer(log_fh)
        log.writerow(["sim_time_s", "mode", "x", "y", "z", "roll", "pitch", "yaw", "vx_cmd", "vy_cmd", "wz_cmd", "event"])

    if PANEL_ON:
        try:
            start_panel(twin, server)
        except OSError as e:
            print(f"[twin] control panel off: port {PANEL_PORT} busy ({e.strerror})", flush=True)

    renderer = None
    if CAMERA_ON:
        try:
            if cv2 is None:
                raise RuntimeError("opencv-python is not installed")
            renderer = mujoco.Renderer(twin.m, _CAM_H, _CAM_W)
        except Exception as e:
            print(f"[twin] camera off: {e}", flush=True)
    chase = None
    if CHASE_CAM and cv2 is not None:
        try:
            chase = mujoco.Renderer(twin.m, CHASE_SIZE[1], CHASE_SIZE[0])
            chase_cam = mujoco.MjvCamera()
            chase_cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            chase_cam.elevation = -math.degrees(math.atan2(CHASE_HEIGHT_M - 0.25, CHASE_DIST_M))
            chase_cam.distance = math.hypot(CHASE_DIST_M, CHASE_HEIGHT_M - 0.25)
        except Exception as e:
            chase = None
            print(f"[twin] chase camera off: {e}", flush=True)
    next_chase = 0.0

    stop = threading.Event()
    def terminal():
        print("[twin] terminal keys (then Enter): 1 = stand up, 2 = sit, 0 = damping/e-stop, "
              "r = reset, b = ball in front, s = status, q = quit, n NAME = new player, "
              + ", ".join(f"{k} = " + ("reset to start" if v == "reset" else f"{v} on/off")
                          for k, v in WORLD_KEYS.items()) + f", {MAZE_HINT_KEY} = maze way-out arrows on/off"
              + f", {FOLLOW_KEY} = camera follows the dog on/off",
              flush=True)
        while not stop.is_set():
            try:
                raw = input().strip()
            except EOFError:
                return
            k = raw.lower()
            if k.startswith("n ") or k == "n":
                twin.inbox.put(("twin/key", {"k": "name", "name": raw[1:].strip()}))
            elif k == "q":
                stop.set()
            elif k == MAZE_HINT_KEY:
                twin.inbox.put(("twin/key", {"k": "hint"}))
            elif k == FOLLOW_KEY:
                twin.inbox.put(("twin/key", {"k": "follow"}))
            elif k in ("r", "b", "s", "0", "1", "2") or k in WORLD_KEYS:
                twin.inbox.put(("twin/key", {"k": k}))
    threading.Thread(target=terminal, daemon=True).start()

    # terminal keys arrive through the same inbox as script messages
    orig_handle = twin.handle
    def handle(topic, data):
        if topic == "twin/ballkey":
            twin.ball_key(data.get("v"), data.get("step"))
            return
        if topic == "twin/panel":
            a = data["act"]
            if a == "ball":
                twin.ball_in_front(); twin.note("panel", "ball in front")
            elif a.startswith("ball:"):
                twin.ball_cmd(a[5:]); twin.note("panel", f"ball {a[5:]}")
            elif a == "reset":
                twin.reset("stand"); twin.note("panel", "reset")
            elif a == "stop_move":
                twin.do("stop_move", {})
            elif a in ("course", "maze"):
                twin.show_world(a)
            elif a == "hint":
                twin.toggle_hint()
            elif a == "follow":
                handle("twin/key", {"k": "follow"})
            else:
                twin.note("panel", a); twin.do(a, {})
            return
        if topic == "twin/key":
            k = data["k"]
            if k == "r":
                twin.reset("stand"); twin.note("key", "reset")
            elif k == "b":
                twin.ball_in_front(); twin.note("key", f"ball placed {BALL_KEY_DIST_M} m in front")
            elif k == "0":
                twin.note("key", "0 -> damping (soft e-stop)"); twin.do("damp", {})
            elif k == "1":
                twin.note("key", "1 -> stand up"); twin.do("recover", {})
            elif k == "2":
                twin.note("key", "2 -> sit"); twin.do("sit", {})
            elif k == "name":
                twin.note("key", twin.world.set_player(data.get("name", "")))
            elif k in WORLD_KEYS and WORLD_KEYS[k] == "reset":
                twin.reset("stand"); twin.note("key", f"{k} -> reset to start")
            elif k in WORLD_KEYS:
                twin.show_world(WORLD_KEYS[k])
            elif k == "world_cycle":
                twin.show_world("cycle")
            elif k == "hint":
                twin.toggle_hint()
            elif k == "follow":
                follow[0], follow[1] = not follow[0], True
                twin.note("key", f"camera follows the dog: {'on' if follow[0] else 'off'}")
            elif k == "s":
                twin.note("key", json.dumps({kk: v for kk, v in twin.sport_state().items() if kk in ("mode", "position", "twin")}))
            return
        orig_handle(topic, data)
    twin.handle = handle

    follow = [VIEWER_FOLLOW, True]                    # [on, changed]: applied in the viewer loop below
    # viewer ball keys (GLFW codes): right, left, down, up, page up, page down -> room direction
    _VKEY_DIR = {262: (0, -1, 0), 263: (0, 1, 0), 264: (-1, 0, 0), 265: (1, 0, 0), 266: (0, 0, 1), 267: (0, 0, -1)}
    vkeys = {"on": VIEWER_BALL_KEYS and BALL_KEYS_ON and BALL_ON, "win": None, "press": [], "t0": {},
             "next": 0.0, "moving": False}

    def viewer_ball_keys():
        """Taps from on_key, holds read from the window (MuJoCo reports presses only, no releases)."""
        now = time.perf_counter()
        while vkeys["press"]:
            k = vkeys["press"].pop(0)
            vkeys["t0"][k] = now
            twin.inbox.put(("twin/ballkey", {"step": _VKEY_DIR[k]}))
        if vkeys["win"] is None or now < vkeys["next"]:
            return
        vkeys["next"] = now + 0.1
        import glfw
        held = [k for k in _VKEY_DIR if glfw.get_key(vkeys["win"], k) == glfw.PRESS]
        for k in list(vkeys["t0"]):
            if k not in held:
                del vkeys["t0"][k]
        v = [0, 0, 0]
        for k in held:
            if now - vkeys["t0"].setdefault(k, now - BALL_KEY_TAP_S) >= BALL_KEY_TAP_S:
                v = [a + b for a, b in zip(v, _VKEY_DIR[k])]
        if any(v) or vkeys["moving"]:
            twin.inbox.put(("twin/ballkey", {"v": v}))
            vkeys["moving"] = any(v)
    viewer = None
    if SHOW_VIEWER:
        from mujoco import viewer as mj_viewer

        def on_key(keycode):                          # runs in the viewer thread
            ch = chr(keycode) if 32 <= keycode < 127 else ""
            if vkeys["on"] and vkeys["win"] is None:  # the viewer's GLFW window (context is current here)
                try:
                    import glfw
                    vkeys["win"] = glfw.get_current_context() or None
                except Exception:
                    vkeys["on"] = False
            if vkeys["on"] and keycode in _VKEY_DIR:
                vkeys["press"].append(keycode)
            if ch in VIEWER_KEYS:
                twin.inbox.put(("twin/key", {"k": VIEWER_KEYS[ch]}))
            elif ch == WORLD_VIEWER_KEY:
                twin.inbox.put(("twin/key", {"k": "world_cycle"}))
            elif keycode == MAZE_HINT_VIEWER_KEY:
                twin.inbox.put(("twin/key", {"k": "hint"}))
        pos = os.environ.get("GO2_VIEWER_POS", "").replace(" ", "")
        if pos:                                       # open the window at x,y instead of MuJoCo's default
            try:
                import glfw
                x, y = (int(float(v)) for v in pos.split(",")[:2])
                glfw.init()                           # no-op if mjpython already did it; hints survive
                glfw.window_hint(glfw.POSITION_X, x)
                glfw.window_hint(glfw.POSITION_Y, y)
            except Exception as e:                    # bad value or GLFW < 3.4: default position
                print(f"[twin] GO2_VIEWER_POS ignored ({e})", flush=True)
        viewer = mj_viewer.launch_passive(twin.m, twin.d, key_callback=on_key,
                                          show_left_ui=SHOW_VIEWER_UI, show_right_ui=SHOW_VIEWER_UI)
    ball_body = twin.m.body("ball").id if BALL_ON else -1
    t_wall0, t_sim0 = time.perf_counter(), twin.d.time
    next_state = next_cam = next_view = next_log = 0.0
    t_prev = 0.0
    n_events = 0
    lag_drops, next_rtf = 0, time.perf_counter() + 10
    next_text = 0.0
    try:
        while not stop.is_set() and (viewer is None or viewer.is_running()):
            if viewer is not None and vkeys["on"]:
                try:
                    viewer_ball_keys()
                except Exception as e:                    # never let key reading stop the twin
                    vkeys["on"] = False
                    twin.note("twin", f"viewer ball keys off: {e!r}")
            if viewer is not None and follow[1]:
                follow[1] = False
                with viewer.lock():
                    cam = viewer.cam
                    if follow[0]:
                        cam.type, cam.trackbodyid = mujoco.mjtCamera.mjCAMERA_TRACKING, twin.base_id
                        cam.distance, cam.elevation = FOLLOW_VIEW
                    else:
                        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            target = t_sim0 + (time.perf_counter() - t_wall0) * REAL_TIME_FACTOR
            n = 0
            with (viewer.lock() if viewer is not None else contextlib.nullcontext()):
                if viewer is not None and BALL_ON and BALL_DRAG_DIRECT:
                    pert = viewer.perturb
                    if pert.select == ball_body and pert.active & int(mujoco.mjtPertBit.mjPERT_TRANSLATE):
                        xm = twin.d.xmat[ball_body].reshape(3, 3)
                        twin.ball_drag = np.array(pert.refselpos) - xm @ np.array(pert.localpos)
                    else:
                        twin.ball_drag = None
                while twin.d.time < target and n < 50:
                    twin.step()
                    n += 1
            t = twin.d.time
            if t + 1e-9 < t_prev:                        # reset / teleport: sim time restarted at 0 (v1.10.1 fix:
                next_state = next_cam = next_chase = next_log = 0.0   # state + video stopped until it caught up)
            t_prev = t
            if t >= next_state:
                next_state = t + _STATE_DT
                server.publish("rt/lf/sportmodestate", twin.sport_state())
                server.publish("rt/lf/lowstate", twin.low_state())
                if twin_world.COMPETITION:
                    server.publish("rt/twin/timer", twin.world.status(t))
            if renderer is not None and t >= next_cam and server.wants_video():
                next_cam = t + _CAM_DT
                renderer.update_scene(twin.d, camera="front_cam")
                bgr = np.ascontiguousarray(renderer.render()[:, :, ::-1])
                if COMPETITION_ON_VIDEO:
                    draw_competition(bgr, twin.world.status(t))
                ok, jpg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
                if ok:
                    server.publish_video(jpg.tobytes())
            if chase is not None and t >= next_chase and server.wants("rt/twin/chase_cam"):
                next_chase = t + 1.0 / CHASE_FPS
                yaw = _quat_to_rpy(twin.d.qpos[3:7])[2]          # heading only, not roll/pitch
                chase_cam.lookat[:] = (twin.d.qpos[0], twin.d.qpos[1], 0.25)
                chase_cam.azimuth = math.degrees(yaw)
                chase.update_scene(twin.d, camera=chase_cam)
                bgr = np.ascontiguousarray(chase.render()[:, :, ::-1])
                if COMPETITION_ON_VIDEO:
                    draw_competition(bgr, twin.world.status(t))
                ok, jpg = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, CHASE_JPEG_QUALITY])
                if ok:
                    server.publish("rt/twin/chase_cam", {"jpg": base64.b64encode(jpg.tobytes()).decode("ascii")})
            if viewer is not None and time.perf_counter() >= next_view:
                next_view = time.perf_counter() + 1 / 60
                viewer.sync()
                if SHOW_OVERLAY and time.perf_counter() >= next_text:
                    next_text = time.perf_counter() + 0.2
                    texts = [(None, mujoco.mjtGridPos.mjGRID_TOPLEFT, *overlay(twin))]
                    lines = ranking_lines(twin.world.status(twin.d.time))
                    if lines:
                        texts.append((None, mujoco.mjtGridPos.mjGRID_TOPRIGHT, "\n".join(lines), ""))
                    viewer.set_texts(texts)
            if log_fh is not None and t >= next_log:
                next_log = t + 0.01                       # 100 Hz
                rpy = _quat_to_rpy(twin.d.qpos[3:7])
                ev = " | ".join(f"{s}: {x}" for _, s, x in twin.events[n_events:])
                n_events = len(twin.events)
                log.writerow([f"{t:.3f}", twin.mode, *[f"{v:.4f}" for v in twin.d.qpos[0:3]],
                              *[f"{v:.4f}" for v in rpy], *[f"{v:.3f}" for v in twin.cmd], ev])
            lag = target - twin.d.time
            if lag > 0.25:                               # computer too slow: drop time, report it
                t_wall0, t_sim0 = time.perf_counter(), twin.d.time
                lag_drops += 1
            if time.perf_counter() >= next_rtf:
                if lag_drops:
                    print(f"[twin] WARNING: simulation slower than real time ({lag_drops} catch-ups in 10 s). "
                          f"Lower CAMERA_SIZE / CAMERA_FPS or close other apps.", flush=True)
                lag_drops, next_rtf = 0, time.perf_counter() + 10
            if n == 0:
                time.sleep(0.0005)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        if log_fh is not None:
            log_fh.close()
        if viewer is not None:
            viewer.close()
        print("[twin] stopped." + (f" Log: {log_path}" if log_path else ""), flush=True)


if __name__ == "__main__":
    main()
