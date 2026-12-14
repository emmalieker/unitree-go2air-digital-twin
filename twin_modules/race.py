"""
twin_modules/race.py - Race track for the Quest race (digital twin): an oval for multi-lap races.

What it does
  One shared race track. The player's own robot runs on it; the opponent (the other
  player live, or a recorded run) is a see-through "ghost" robot on the SAME track that
  the race script moves (topic rt/twin/ghost). The ghost never collides and fades out
  when it comes close to your robot or to the 3rd-person camera, so it does not block the view.
  TRACK "oval" (default): a narrow stadium shape, two long straights joined by half circles,
  turning left (counterclockwise):
    long side 1: START line -> slalom (traffic cones) -> seesaw -> curve with a chicane
                 (brick walls from alternate sides)
    long side 2: split beam (one ramp up, then two beams with an open gap: steer left or
                 right) -> turning tube in the middle -> FINISH line -> curve back to the start
  LAPS > 1 = several rounds: lap 1 runs from the start line to the finish line, every
  further lap is a full round from the finish line to the finish line.
  TRACK "straight": the same obstacles in one straight line (start -> finish).
  The race script imports layout() and to_track() from here (pure Python, no MuJoCo):
  stations are given as distances s along the track's centre line, d = sideways offset
  (positive = towards the inside of the oval).

Inputs   : the twin's MjSpec (build), MjModel/MjData (World), a robot description;
           rt/twin/ghost {"x","y","z","quat":[w,x,y,z],"q":[12 joints] or null,"show"} in track
           coordinates (= the twin's world: the robot starts at (0, 0) facing +x);
           environment GO2_RACE_LANE (1 or 2: which player's colour the ghost gets).
Outputs  : geoms w_race_* ; ghost bodies ghost_*.
Requires : mujoco >= 3.2 and numpy (twin side only); opencv-python for the gate lettering.
Limits   : the ghost is a picture (no collisions). Real dogs on one physical track can bump
           into each other, and only one fits on a beam at a time.

v2.1.0: chicane in the curve after the seesaw (3 staggered brick walls, user's choice).
v2.0.0: oval track with laps, one shared course (no second lane), split beam, ghost fades near
        the robot / camera. v1.1.0: GHOST_STYLE "simple" (light to render).

Author: Emma L. D. Lieker, 2026-12-07, Version 2.1.0
"""
import math
import os
import time

from . import common as C

try:
    import numpy as np
    import mujoco
except ImportError:                          # race script on a computer without MuJoCo
    np = mujoco = None

# =============================================================================
# MASTER VALUES - edit these; everything below is derived from them.
# =============================================================================
# Track
TRACK            = "oval"                   # "oval" (laps) | "straight" (start -> finish in a line)
LAPS             = 1                        # rounds per race (oval only)
TRACK_WIDTH_M    = 3.0                      # clear width of the track
CURVE_RADIUS_M   = 3.0                      # oval: radius of the curves along the centre line (infield = 2 x this - width)
TURN             = "left"                   # oval: "left" = counterclockwise, "right" = clockwise
START_LINE_X_M   = 0.6                      # start line in front of the start position
STATION_GAP_M    = 2.0                      # free floor between the lines and the obstacles
FINISH_STRIP_M   = 0.5                      # chequered finish strip (the finish line is its near edge)
WALL_H_M         = 0.25                     # low walls along the track (you see over them)
WALL_T_M         = 0.05
WALL_BRICKS      = True                     # walls with the maze's brick texture
WALL_SEG_M       = 1.0                      # walls are built from pieces about this long
WALL_RGB         = (0.92, 0.92, 0.90)       # used when WALL_BRICKS is False
RUN_IN_M         = 1.5                      # straight track only: floor behind the start
RUN_OUT_M        = 3.0                      # straight track only: floor after the finish
GATE_HEIGHT_M    = 1.4                      # start / finish gate (spans the whole track)
GATE_RGB         = ((40, 150, 70), (30, 30, 30))   # START board, FINISH board (RGB 0-255)
PATH_MARKS       = True                     # small discs along the centre line (through the chicane gaps)
PATH_MARK_STEP_M = 0.6

# Obstacles
SLALOM_CONES     = 6
SLALOM_STEP_M    = 1.4
CONE_HEIGHT_M    = 0.30
CONE_RADIUS_M    = 0.09
CONE_BASE_M      = 0.25
SEESAW_BOARD_M   = (3.6, 0.80, 0.03)        # length, width, thickness
SEESAW_PIVOT_M   = 0.30
SEESAW_MASS_KG   = 8.0
SEESAW_DAMPING   = 4.0
SEESAW_RETURN_KG = 1.5
BEAM_STYLE       = "split"                  # "split" = one ramp up, two beams with a gap | "single"
RAMP_LENGTH_M    = 2.0                      # each ramp, along the slope
BEAM_LENGTH_M    = 2.5
BEAM_HEIGHT_M    = 0.30
BEAM_WIDTH_M     = 0.80                     # "single" beam width
SPLIT_RAMP_W_M   = 1.80                     # "split": shared up-ramp + fork platform width
SPLIT_FORK_M     = 0.6                      # "split": platform where the ramp divides
SPLIT_BEAM_W_M   = 0.60                     # "split": width of each of the two beams (and their down-ramps)
SPLIT_GAP_M      = 0.60                     # "split": open gap between the two beams
CHICANE_ON       = True                     # oval: staggered brick walls in the curve after the seesaw
CHICANE_WALLS    = 3                        # walls from alternate sides (S-bends)
CHICANE_FIRST    = "outside"                # first wall from the "outside" or "inside" track wall
CHICANE_GAP_M    = 1.2                      # opening left beside each wall
CHICANE_SPACING_M = 3.0                     # between walls, along the centre line (centred in the curve)
CHICANE_T_M      = 0.10                     # wall thickness (height = WALL_H_M)
TUBE_LENGTH_M    = 2.0
TUBE_INNER_D_M   = 0.90
TUBE_WALL_M      = 0.03
TUBE_SINK_M      = 0.12
TUBE_SPIN_RAD_S  = 0.2
TUBE_PANELS      = (24, 16)
TUBE_STRIPES     = 4
TUBE_TWIST_DEG   = 200

# Players and ghost
PLAYER_RGB       = ((0.18, 0.55, 1.00), (1.00, 0.55, 0.10))   # player 1 (blue), player 2 (orange)
GHOST_ALPHA      = 0.25                     # see-through ghost (0 = invisible, 1 = solid colour)
GHOST_ALPHA_NEAR = 0.08                     # ... when it is close to your robot or the 3rd-person camera
GHOST_FADE_NEAR_M = 1.5                     # fades between this distance and 0.5 m
GHOST_STYLE      = "simple"                 # "simple" = collision shapes (light to render) | "mesh" = detailed (heavy)
GHOST_SMOOTH     = True                     # interpolate between ghost messages (~20 per second)
CHASE_BACK_M     = 1.5                      # where the twin's 3rd-person camera sits behind the robot (for the fade)
START_SIDE_OFFSET_M = 0.6                   # real dogs, live race: P1 starts this far left, P2 this far right

# =============================================================================
# Derived (pure Python: the race script imports these without MuJoCo)
# =============================================================================
NAME = "race"
_OVAL = TRACK == "oval"
_SIGN = -1.0 if TURN == "right" else 1.0
_SPLIT = BEAM_STYLE == "split"
_RAMP_ANG = math.asin(BEAM_HEIGHT_M / RAMP_LENGTH_M)
_RAMP_RUN = RAMP_LENGTH_M * math.cos(_RAMP_ANG)
_BEAM_SPAN = 2 * _RAMP_RUN + BEAM_LENGTH_M + (SPLIT_FORK_M if _SPLIT else 0.0)
_SEESAW_TILT = math.asin(SEESAW_PIVOT_M / (SEESAW_BOARD_M[0] / 2))
_SEESAW_SPAN = SEESAW_BOARD_M[0] * math.cos(_SEESAW_TILT)
_TUBE_R = TUBE_INNER_D_M / 2
_SPLIT_OFF = (SPLIT_GAP_M + SPLIT_BEAM_W_M) / 2     # centre of each split beam from the centre line
_HW = TRACK_WIDTH_M / 2
NOSE_M = 0.35                               # base centre -> front of the robot (race script)
LANE_WIDTH_M = TRACK_WIDTH_M                # (old name, kept for the race script)
_LEG_ORDER = ["FR", "FL", "RR", "RL"]       # Unitree motor order (lowstate)
_PARTS = ("hip", "thigh", "calf")


def _plan():
    """Station positions s (m along the centre line from the start position), straight length."""
    g = STATION_GAP_M
    s = START_LINE_X_M + g
    cones = [s + i * SLALOM_STEP_M for i in range(SLALOM_CONES)]
    s = cones[-1] + g
    seesaw = (s, s + _SEESAW_SPAN / 2, s + _SEESAW_SPAN)
    s = seesaw[2] + g
    if _OVAL:
        need2 = g + _BEAM_SPAN + g + TUBE_LENGTH_M + g + FINISH_STRIP_M
        S = max(s, need2)
        s = S + math.pi * CURVE_RADIUS_M + g                 # long side 2 starts after curve 1
    else:
        S = None
    b_mid = s + (_RAMP_RUN + SPLIT_FORK_M + BEAM_LENGTH_M / 2 if _SPLIT else _BEAM_SPAN / 2)
    beam = (s, b_mid, s + _BEAM_SPAN)
    s = beam[2] + g
    tube = (s, s + TUBE_LENGTH_M / 2, s + TUBE_LENGTH_M)
    if _OVAL:
        finish = 2 * S + math.pi * CURVE_RADIUS_M - FINISH_STRIP_M   # strip ends where curve 2 begins
        lap = 2 * S + 2 * math.pi * CURVE_RADIUS_M
    else:
        finish, lap = tube[2] + g, None
    return cones, seesaw, beam, tube, finish, lap, S


_CONES, _SEESAW, _BEAM, _TUBE, _FINISH, _LAP, _STRAIGHT = _plan()


def _chicane():
    """[(s, side)] of the chicane walls, side +1 = from the inside wall, -1 = from the outside wall."""
    if not (_OVAL and CHICANE_ON and CHICANE_WALLS > 0):
        return []
    mid = _STRAIGHT + math.pi * CURVE_RADIUS_M / 2
    first = 1 if CHICANE_FIRST == "inside" else -1
    out = [(mid + (k - (CHICANE_WALLS - 1) / 2) * CHICANE_SPACING_M, first * (-1) ** k)
           for k in range(CHICANE_WALLS)]
    if out[0][0] < _STRAIGHT or out[-1][0] > _STRAIGHT + math.pi * CURVE_RADIUS_M:
        raise ValueError("chicane does not fit in the curve: fewer CHICANE_WALLS or smaller CHICANE_SPACING_M")
    if not 0.5 < CHICANE_GAP_M < TRACK_WIDTH_M:
        raise ValueError("CHICANE_GAP_M must be between 0.5 m and TRACK_WIDTH_M")
    return out


_CHICANE = _chicane()


def chicane_line(s):
    """Sideways offset d of a line through the chicane gaps (path marks; 0 elsewhere)."""
    if not _CHICANE:
        return 0.0
    pts = [(_CHICANE[0][0] - CHICANE_SPACING_M / 2, 0.0)]
    pts += [(sw, -side * (_HW - CHICANE_GAP_M / 2)) for sw, side in _CHICANE]
    pts += [(_CHICANE[-1][0] + CHICANE_SPACING_M / 2, 0.0)]
    for (s0, d0), (s1, d1) in zip(pts, pts[1:]):
        if s0 <= s <= s1:
            f = (1 - math.cos(math.pi * (s - s0) / (s1 - s0))) / 2      # smooth S between gap centres
            return d0 + (d1 - d0) * f
    return 0.0
_LAPS = max(1, int(LAPS)) if _OVAL else 1


def layout():
    """Everything the race script needs to judge a run (pure Python)."""
    race_m = _FINISH + (_LAPS - 1) * (_LAP or 0.0)
    if _OVAL:
        course = f"oval {_LAP:.0f} m x{_LAPS}" + (" split beam" if _SPLIT else "") + \
            (f" chicane {len(_CHICANE)}" if _CHICANE else "")
    else:
        course = f"straight {_FINISH:.1f} m" + (" split beam" if _SPLIT else "")
    return {"track": TRACK, "laps": _LAPS, "lap_m": _LAP, "straight_m": _STRAIGHT, "radius_m": CURVE_RADIUS_M,
            "start_x": START_LINE_X_M, "start_s": START_LINE_X_M, "finish_s": _FINISH, "finish_x": _FINISH,
            "race_m": race_m, "cones": _CONES, "seesaw": _SEESAW, "beam": _BEAM, "tube": _TUBE,
            "half_width": _HW, "seesaw_half_w": SEESAW_BOARD_M[1] / 2,
            "beam_lanes": [_SPLIT_OFF, -_SPLIT_OFF] if _SPLIT else [0.0],
            "beam_half_w": (SPLIT_BEAM_W_M if _SPLIT else BEAM_WIDTH_M) / 2,
            "tube_r": _TUBE_R, "chicane": _CHICANE, "chicane_gap": CHICANE_GAP_M, "course": course}


def to_track(x, y):
    """World (= track) x, y -> (s along the centre line, 0 <= s < lap; d sideways, + = inside)."""
    if not _OVAL:
        return x, y
    S, R = _STRAIGHT, CURVE_RADIUS_M
    yy = y * _SIGN
    best = None
    if 0.0 <= x <= S:
        best = min(best or (1e9,), (abs(yy), x, yy))                                  # long side 1
        best = min(best, (abs(2 * R - yy), S + math.pi * R + (S - x), 2 * R - yy))     # long side 2
    if x > S:
        r = math.hypot(x - S, yy - R)
        best = min(best or (1e9,), (abs(r - R), S + R * math.atan2(x - S, R - yy), R - r))
    if x < 0.0:
        r = math.hypot(x, yy - R)
        best = min(best or (1e9,), (abs(r - R), 2 * S + math.pi * R + R * math.atan2(-x, yy - R), R - r))
    return best[1] % _LAP, best[2]


def pose_at(s, d=0.0):
    """Track (s, d) -> world (x, y, heading)."""
    if not _OVAL:
        return s, d, 0.0
    S, R = _STRAIGHT, CURVE_RADIUS_M
    s %= _LAP
    if s <= S:
        x, y, yaw = s, d, 0.0
    elif s <= S + math.pi * R:
        th = (s - S) / R
        x, y, yaw = S + (R - d) * math.sin(th), R - (R - d) * math.cos(th), th
    elif s <= 2 * S + math.pi * R:
        x, y, yaw = S - (s - S - math.pi * R), 2 * R - d, math.pi
    else:
        th = (s - 2 * S - math.pi * R) / R
        x, y, yaw = -(R - d) * math.sin(th), R + (R - d) * math.cos(th), math.pi + th
    return x, y * _SIGN, yaw * _SIGN


def own_lane():
    lane = int(os.environ.get("GO2_RACE_LANE", "1") or 1)
    return 2 if lane == 2 else 1


def other_offset(lane=None):
    """One shared track since v2.0.0: the opponent runs on your track (no sideways offset)."""
    return 0.0


# =============================================================================
# Build
# =============================================================================
def build(spec, robot, lane=None):
    lane = lane or own_lane()
    b = C.Builder(spec, f"w_{NAME}_")

    b.tex("wood", C.wood_tex())
    b.tex("metal", C.metal_tex())
    b.tex("checker", C.checker_tex())
    b.mat("wood", texture="wood", repeat=(0.6, 2.5), uniform=True, specular=0.15)
    b.mat("metal", texture="metal", repeat=(2, 2), uniform=True, specular=0.8, shininess=0.7,
          reflectance=0.15)
    b.mat("checker", texture="checker", specular=0.1)
    b.mat("orange", (*C.ORANGE, 1), specular=0.4, shininess=0.5)
    b.mat("purple", (*C.PURPLE, 1), specular=0.4, shininess=0.5)
    b.mat("reflect", (*C.WHITE_REFLECT, 1), specular=1.0, shininess=0.9, emission=0.35)
    b.mat("black", (0.08, 0.08, 0.08, 1), specular=0.1)
    b.mat("white", (0.95, 0.95, 0.95, 1), specular=0.3, emission=0.1)
    b.mat("mark", (*C.MARK_COLOR, 1), emission=0.2)
    if WALL_BRICKS:                           # one texture tile = 2 bricks long, 8 rows high
        b.tex("brick", C.brick_tex())
        b.mat("wall", texture="brick",
              repeat=(WALL_SEG_M / (2 * C.BRICK_M[0]), WALL_H_M / (8 * C.BRICK_M[1])), specular=0.05)
    else:
        b.mat("wall", (*WALL_RGB, 1), specular=0.2)
    for k, (word, board) in enumerate((("START", GATE_RGB[0]), ("FINISH", GATE_RGB[1]))):
        img = C.sign_tex(word, board, (255, 255, 255))
        b.tex(f"sign_{word}", img[:, ::-1].copy())                    # reads right on a box's -x face
        b.tex(f"sign_{word}_back", img)
        b.mat(f"sign_{word}", texture=f"sign_{word}", specular=0.1, emission=0.2)
        b.mat(f"sign_{word}_back", texture=f"sign_{word}_back", specular=0.1, emission=0.2)
        b.mat(f"gate_{word}", (*[c / 255 for c in board], 1), emission=0.2)

    def at(s0, lx, ly, lz):
        """Point in a station's local frame (x along the travel direction from s0, y to the left)."""
        x0, y0, yaw = pose_at(s0, 0.0)
        c, sn = math.cos(yaw), math.sin(yaw)
        return (x0 + c * lx - sn * ly, y0 + sn * lx + c * ly, lz), C.qyaw(yaw)

    # ---- walls ----
    seg_i = [0]

    def wall_line(x0, y0, x1, y1, t=WALL_T_M, name="wall"):
        length = math.hypot(x1 - x0, y1 - y0)
        n = max(1, round(length / WALL_SEG_M))
        yaw = math.atan2(y1 - y0, x1 - x0)
        for i in range(n):
            f = (i + 0.5) / n
            b.geom(None, f"{name}{seg_i[0]}", b.BOX, (length / n / 2 + 0.01, t / 2, WALL_H_M / 2),
                   (x0 + (x1 - x0) * f, y0 + (y1 - y0) * f, WALL_H_M / 2), quat=C.qyaw(yaw), material="wall")
            seg_i[0] += 1

    def wall_arc(cx, cy, r, a0, a1):
        n = max(4, round(abs(a1 - a0) * r / WALL_SEG_M))
        for i in range(n):
            t0, t1 = a0 + (a1 - a0) * i / n, a0 + (a1 - a0) * (i + 1) / n
            wall_line(cx + r * math.cos(t0), cy + r * math.sin(t0), cx + r * math.cos(t1), cy + r * math.sin(t1))

    off = _HW + WALL_T_M / 2
    if _OVAL:
        S, R, sg = _STRAIGHT, CURVE_RADIUS_M, _SIGN
        for yv in (-off, off, 2 * R - off, 2 * R + off):          # outer / inner sides of both straights
            wall_line(0.0, yv * sg, S, yv * sg)
        for r in (R - off, R + off):                              # curves: around (S, R) and (0, R)
            wall_arc(S, R * sg, r, -math.pi / 2 * sg, math.pi / 2 * sg)
            wall_arc(0.0, R * sg, r, math.pi / 2 * sg, 3 * math.pi / 2 * sg)
    else:
        x_back, x_end = -RUN_IN_M, _FINISH + FINISH_STRIP_M + RUN_OUT_M
        for side in (-1, 1):
            wall_line(x_back, side * off, x_end, side * off)
        for x in (x_back, x_end):
            wall_line(x, -off, x, off)

    # ---- chicane: walls across the curve from alternate sides, CHICANE_GAP_M left open ----
    for s_w, side in _CHICANE:
        d0 = side * (_HW + WALL_T_M / 2)                          # from the track wall ...
        d1 = side * (_HW - (TRACK_WIDTH_M - CHICANE_GAP_M))       # ... to the gap
        xa, ya, _ = pose_at(s_w, d0)
        xb, yb, _ = pose_at(s_w, d1)
        wall_line(xa, ya, xb, yb, t=CHICANE_T_M, name="chicane")

    # ---- start line, finish strip, gates ----
    p, q = at(START_LINE_X_M, 0, 0, 0.002)
    b.geom(None, "start_line", b.BOX, (0.04, _HW, 0.002), p, quat=q, material="white", solid=False)
    p, q = at(_FINISH, FINISH_STRIP_M / 2, 0, 0.002)
    b.geom(None, "finish_line", b.BOX, (FINISH_STRIP_M / 2, _HW, 0.002), p, quat=q, material="checker", solid=False)
    for word, sg0 in (("START", START_LINE_X_M), ("FINISH", _FINISH)):
        for k, side in enumerate((-1, 1)):
            p, q = at(sg0, 0, side * (off + 0.12), GATE_HEIGHT_M / 2)
            b.geom(None, f"{word.lower()}_post{k}", b.BOX, (0.05, 0.05, GATE_HEIGHT_M / 2), p, quat=q,
                   material=f"gate_{word}", solid=False)
        sw = off + 0.17
        sh = min(0.35, sw / 5)
        for k, (dx, suffix) in enumerate(((-0.008, ""), (0.008, "_back"))):
            p, q = at(sg0, dx, 0, GATE_HEIGHT_M + sh)
            b.geom(None, f"{word.lower()}_sign{k}", b.BOX, (0.007, sw, sh), p, quat=q,
                   material=f"sign_{word}{suffix}", solid=False)

    # ---- path marks along the centre line, away from the stations and lines ----
    lt = (SEESAW_PIVOT_M - SEESAW_BOARD_M[0] / 2 * math.sin(_SEESAW_TILT)
          + (0.005 + SEESAW_BOARD_M[2]) * math.cos(_SEESAW_TILT)) / math.sin(_SEESAW_TILT)
    if PATH_MARKS:
        busy = [(_CONES[0] - 0.4, _CONES[-1] + 0.4), (_SEESAW[0] - lt, _SEESAW[2] + lt),
                (_BEAM[0] - 0.2, _BEAM[2] + 0.2), (_TUBE[0] - 0.2, _TUBE[2] + 0.2),
                (_FINISH - 0.3, _FINISH + FINISH_STRIP_M + 0.3), (-1.0, START_LINE_X_M + 0.3)]
        if _OVAL:
            busy.append((_LAP - 0.3, _LAP + 1.0))
        end = (_LAP - 0.2) if _OVAL else (_FINISH - 0.2)
        s, k = START_LINE_X_M + 0.4, 0
        while s < end:
            if not any(a <= s <= z for a, z in busy):
                x, y, _ = pose_at(s, chicane_line(s))
                b.geom(None, f"mark{k}", b.CYL, (0.06, 0.002), (x, y, 0.002), material="mark", solid=False)
                k += 1
            s += PATH_MARK_STEP_M

    # ---- slalom ----
    bands = [(0.00, 0.16, "orange"), (0.16, 0.23, "reflect"), (0.23, 0.30, "orange"),
             (0.30, 0.36, "reflect"), (0.36, 1.00, "orange")]
    r_top, n = 0.025, 24
    for i, (f0, f1, _) in enumerate(bands):
        vert = []
        for f in (f0, min(f1, 1.0)):
            z, r = f * CONE_HEIGHT_M, CONE_RADIUS_M + (r_top - CONE_RADIUS_M) * f
            for k in range(n):
                a = 2 * math.pi * k / n
                vert += [r * math.cos(a), r * math.sin(a), z]
        b.mesh(f"cone_band{i}", vert)
    base_h = 0.03
    for i, cs in enumerate(_CONES):
        x, y, _ = pose_at(cs, 0.0)
        b.geom(None, f"cone{i}_base", b.BOX, (CONE_BASE_M / 2, CONE_BASE_M / 2, base_h / 2), (x, y, base_h / 2),
               material="black")
        for k, (_, _, mname) in enumerate(bands):
            b.geom(None, f"cone{i}_b{k}", b.MESH, (), (x, y, base_h), meshname=f"cone_band{k}", material=mname)

    # ---- seesaw: metal A-frame + wooden board on a hinge ----
    W, T = SEESAW_BOARD_M[1], SEESAW_BOARD_M[2]
    z_bot, z_top = 0.005, 0.005 + T
    sa, ca = math.sin(_SEESAW_TILT), math.cos(_SEESAW_TILT)
    for k, e in enumerate((-1, 1)):
        x0, x1 = e * SEESAW_BOARD_M[0] / 2, e * (SEESAW_BOARD_M[0] / 2 + lt)
        vert = []
        for y in (-W / 2, W / 2):
            vert += [x0, y, z_top, x0, y, z_bot, x1, y, z_top - 0.002]
        b.mesh(f"seesaw_lip{k}", vert)
    mid = _SEESAW[1]
    fw = 0.03
    for k, side in enumerate((-1, 1)):
        oy = side * (W / 2 + 0.06)
        for j, lean in enumerate((-1, 1)):
            ln = math.hypot(0.30, SEESAW_PIVOT_M)
            ang = math.atan2(0.30, SEESAW_PIVOT_M) * lean
            p, q = at(mid, lean * 0.15, oy, SEESAW_PIVOT_M / 2)
            b.geom(None, f"seesaw_leg{k}{j}", b.BOX, (fw, fw, ln / 2), p, quat=C.qmul(q, C.qaxis((0, 1, 0), -ang)),
                   material="metal")
        p, q = at(mid, 0, oy, 0.015)
        b.geom(None, f"seesaw_foot{k}", b.BOX, (0.34, fw, 0.015), p, quat=q, material="metal")
    p, q = at(mid, 0, 0, SEESAW_PIVOT_M)
    b.geom(None, "seesaw_axle", b.CYL, (0.025, W / 2 + 0.09), p, quat=C.qmul(q, C.qaxis((1, 0, 0), math.pi / 2)),
           material="metal", solid=False)
    board = b.body("seesaw", p, q)
    b.joint(board, "seesaw_hinge", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 1, 0],
            range=[-_SEESAW_TILT - 0.05, _SEESAW_TILT + 0.05],
            limited=mujoco.mjtLimited.mjLIMITED_TRUE, damping=SEESAW_DAMPING)
    b.geom(board, "seesaw_board_walk", b.BOX, (SEESAW_BOARD_M[0] / 2, W / 2, T / 2), (0, 0, (z_bot + z_top) / 2),
           material="wood", mass=SEESAW_MASS_KG, friction=[1.0, 0.02, 0.01])
    if SEESAW_RETURN_KG > 0:
        b.geom(board, "seesaw_weight", b.BOX, (0.05, W / 4, 0.01), (-SEESAW_BOARD_M[0] / 2 + 0.1, 0, z_bot),
               mass=SEESAW_RETURN_KG, solid=False, rgba=[0, 0, 0, 0])
    for k in range(2):
        b.geom(board, f"seesaw_lip{k}_walk", b.MESH, (), (0, 0, 0), meshname=f"seesaw_lip{k}",
               material="wood", mass=0.3, friction=[1.0, 0.02, 0.01])

    # ---- beam: ramp up -> (fork -> two beams with a gap -> two ramps down) or one beam ----
    s0, bt = _BEAM[0], 0.04
    zc = BEAM_HEIGHT_M / 2 - bt / 2 * math.cos(_RAMP_ANG)
    up_w = SPLIT_RAMP_W_M if _SPLIT else BEAM_WIDTH_M
    lanes = [_SPLIT_OFF, -_SPLIT_OFF] if _SPLIT else [0.0]
    lane_w = SPLIT_BEAM_W_M if _SPLIT else BEAM_WIDTH_M
    fork = SPLIT_FORK_M if _SPLIT else 0.0
    x_beam = _RAMP_RUN + fork                               # where the beam(s) start (local x)
    p, q = at(s0, _RAMP_RUN / 2, 0, zc)
    b.geom(None, "ramp_up_walk", b.BOX, (RAMP_LENGTH_M / 2, up_w / 2, bt / 2), p,
           quat=C.qmul(q, C.qaxis((0, 1, 0), -_RAMP_ANG)), material="wood", friction=[1.0, 0.02, 0.01])
    if _SPLIT:
        p, q = at(s0, _RAMP_RUN + fork / 2, 0, BEAM_HEIGHT_M - bt / 2 - 0.003)   # 3 mm low: no flicker where it meets ramp/beams
        b.geom(None, "fork_walk", b.BOX, (fork / 2 + 0.01, up_w / 2, bt / 2), p, quat=q, material="wood",
               friction=[1.0, 0.02, 0.01])
        p, q = at(s0, _RAMP_RUN + fork / 2, 0, (BEAM_HEIGHT_M - bt) / 2)
        b.geom(None, "fork_leg", b.BOX, (0.04, up_w / 2 - 0.02, (BEAM_HEIGHT_M - bt) / 2), p, quat=q,
               material="metal")
    for k, ly in enumerate(lanes):
        p, q = at(s0, x_beam + BEAM_LENGTH_M / 2, ly, BEAM_HEIGHT_M - bt / 2)
        b.geom(None, f"beam{k}_walk", b.BOX, (BEAM_LENGTH_M / 2 + 0.01, lane_w / 2, bt / 2), p, quat=q,
               material="wood", friction=[1.0, 0.02, 0.01])
        p, q = at(s0, x_beam + BEAM_LENGTH_M + _RAMP_RUN / 2, ly, zc)
        b.geom(None, f"ramp_down{k}_walk", b.BOX, (RAMP_LENGTH_M / 2, lane_w / 2, bt / 2), p,
               quat=C.qmul(q, C.qaxis((0, 1, 0), _RAMP_ANG)), material="wood", friction=[1.0, 0.02, 0.01])
        for j, dx in enumerate((0.15, BEAM_LENGTH_M - 0.15)):
            p, q = at(s0, x_beam + dx, ly, (BEAM_HEIGHT_M - bt) / 2)
            b.geom(None, f"beam{k}_leg{j}", b.BOX, (0.04, lane_w / 2 - 0.02, (BEAM_HEIGHT_M - bt) / 2), p, quat=q,
                   material="metal")

    # ---- turning tube ----
    p, q = at(_TUBE[1], 0, 0, _TUBE_R + 0.005 - TUBE_SINK_M)
    na, nl = TUBE_PANELS
    tube = b.body("tube", p, q)
    b.joint(tube, "tube_spin", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[1, 0, 0], damping=0.5, armature=5.0)
    r_mid = _TUBE_R + TUBE_WALL_M / 2
    half_w = math.pi * r_mid / na * 1.04
    per = max(1, na // (2 * TUBE_STRIPES))
    twist = math.radians(TUBE_TWIST_DEG) / max(1, nl - 1)
    for j in range(nl):
        x = -TUBE_LENGTH_M / 2 + (j + 0.5) * TUBE_LENGTH_M / nl
        for k in range(na):
            phi = 2 * math.pi * k / na + j * twist
            b.geom(tube, f"tube_p{j}_{k}", b.BOX, (TUBE_LENGTH_M / nl / 2, half_w, TUBE_WALL_M / 2),
                   (x, r_mid * math.cos(phi), r_mid * math.sin(phi)), quat=C.qaxis((1, 0, 0), phi - math.pi / 2),
                   material="purple" if (k // per) % 2 == 0 else "orange", mass=0.6, friction=[0.9, 0.02, 0.01])
    b.exclude("tube")

    _add_ghost(spec, robot, PLAYER_RGB[(3 - lane) - 1])


def _add_ghost(spec, robot, rgb):
    """A second robot (same model file): no motors, no contacts, see-through, moved by messages."""
    path = os.path.join(spec.modelfiledir or "", robot.get("model", "go2.xml"))
    child = mujoco.MjSpec.from_file(path)
    for item in list(child.keys) + list(child.actuators) + list(child.sensors):
        child.delete(item)
    frame = spec.worldbody.add_frame(pos=[0, 0, 0])
    base = frame.attach_body(child.body(robot.get("body", "base")), "ghost_", "")
    base.pos = [0, 0, -3.0]
    for bod in [base] + list(base.find_all(mujoco.mjtObj.mjOBJ_BODY)):
        bod.gravcomp = 1.0
    show_group = 2 if GHOST_STYLE == "mesh" else 3   # Menagerie: group 2 = visual meshes, 3 = collision shapes
    for g in base.find_all(mujoco.mjtObj.mjOBJ_GEOM):
        g.contype, g.conaffinity = 0, 0
        if g.group == show_group:                    # the ghost's look -> one see-through colour
            g.material = ""
            g.rgba = [*rgb, GHOST_ALPHA]
            g.group = 2                              # drawn by default in the viewer
        else:
            g.rgba = [0, 0, 0, 0]
            g.group = 5


# =============================================================================
# Run time
# =============================================================================
class World(C.Module):
    NAME = NAME
    COMPETE = False                               # the race script does the timing

    def __init__(self, m, robot, collide=True):
        super().__init__(m, robot, collide)
        head = f"w_{NAME}_"

        def jq(name):
            return m.jnt_qposadr[m.joint(name).id]

        def jv(name):
            return m.jnt_dofadr[m.joint(name).id]
        self.see_q, self.see_v = jq(head + "seesaw_hinge"), jv(head + "seesaw_hinge")
        self.tube_q, self.tube_v = jq(head + "tube_spin"), jv(head + "tube_spin")
        gb = m.body("ghost_base").id
        self.g_q = m.jnt_qposadr[m.body_jntadr[gb]]
        self.g_v = m.jnt_dofadr[m.body_jntadr[gb]]
        self.g_j = [jq(f"ghost_{leg}_{part}_joint") for leg in _LEG_ORDER for part in _PARTS]
        self.g_jv = [jv(f"ghost_{leg}_{part}_joint") for leg in _LEG_ORDER for part in _PARTS]
        self.g_geoms = np.array([g for g in range(m.ngeom) if m.body_rootid[m.geom_bodyid[g]] == gb
                                 and m.geom_group[g] == 2], int)
        stand = [0.0, 0.9, -1.8] * 4                      # Menagerie "home" pose
        self.frames = [None, {"t": 0.0, "x": 0.0, "y": 0.0, "z": 0.27, "quat": [1, 0, 0, 0], "q": stand}]
        self.q_last = stand
        self.want_ghost = True
        self.alpha = None

    # ---- show / hide (the ghost goes with the track) ----
    def show(self, d=None):
        note = super().show(d)
        self.alpha = None
        return note

    def hide(self):
        super().hide()
        self._ghost_alpha(0.0)

    def _ghost_alpha(self, a):
        if self.alpha is None or abs(a - self.alpha) > 0.005:
            self.m.geom_rgba[self.g_geoms, 3] = a
            self.alpha = a

    def reset(self, d):
        d.qpos[self.see_q] = -_SEESAW_TILT
        d.qvel[self.see_v] = 0.0
        d.qpos[self.tube_q] = 0.0
        d.qvel[self.tube_v] = 0.0

    # ---- ghost ----
    def handle(self, topic, data, d):
        if topic != "rt/twin/ghost" or not isinstance(data, dict):
            return
        try:
            f = {"t": time.monotonic(), "x": float(data["x"]), "y": float(data["y"]),
                 "z": float(data.get("z", 0.32)),
                 "quat": [float(v) for v in data.get("quat", [1, 0, 0, 0])]}
            q = data.get("q")
            f["q"] = [float(v) for v in q] if q and len(q) == 12 else self.q_last
        except (KeyError, TypeError, ValueError):
            return
        self.q_last = f["q"]
        self.frames = [self.frames[1], f]
        self.want_ghost = bool(data.get("show", True))

    def _ghost_pose(self):
        a, b = self.frames
        if a is None or not GHOST_SMOOTH:
            return b
        dt = max(1e-3, b["t"] - a["t"])
        s = min(1.0, (time.monotonic() - b["t"]) / dt)    # play the last step over one message interval
        if dt > 0.5:
            s = 1.0
        mix = lambda u, v: [u_ + (v_ - u_) * s for u_, v_ in zip(u, v)]
        qa, qb = np.array(a["quat"]), np.array(b["quat"])
        if qa @ qb < 0:
            qb = -qb
        quat = qa + (qb - qa) * s
        return {"x": a["x"] + (b["x"] - a["x"]) * s, "y": a["y"] + (b["y"] - a["y"]) * s,
                "z": a["z"] + (b["z"] - a["z"]) * s, "quat": list(quat / np.linalg.norm(quat)),
                "q": mix(a["q"], b["q"])}

    def before_step(self, d):
        d.qvel[self.tube_v] = TUBE_SPIN_RAD_S
        p = self._ghost_pose()
        shown = self.visible and self.want_ghost
        if shown:
            d.qpos[self.g_q:self.g_q + 3] = (p["x"], p["y"], p["z"])
            d.qpos[self.g_q + 3:self.g_q + 7] = p["quat"]
        else:
            d.qpos[self.g_q:self.g_q + 3] = (0.0, 0.0, -3.0)      # parked below the floor
        d.qpos[self.g_j] = p["q"]
        d.qvel[self.g_v:self.g_v + 6] = 0.0
        d.qvel[self.g_jv] = 0.0
        if not shown:
            self._ghost_alpha(0.0)
            return
        # fade near your robot and near the 3rd-person camera (CHASE_BACK_M behind it)
        rx, ry = float(d.qpos[0]), float(d.qpos[1])
        w, qz = float(d.qpos[3]), float(d.qpos[6])
        yaw = 2 * math.atan2(qz, w)
        cx, cy = rx - CHASE_BACK_M * math.cos(yaw), ry - CHASE_BACK_M * math.sin(yaw)
        near = min(math.hypot(p["x"] - rx, p["y"] - ry), math.hypot(p["x"] - cx, p["y"] - cy))
        f = min(1.0, max(0.0, (near - 0.5) / max(1e-3, GHOST_FADE_NEAR_M - 0.5)))
        self._ghost_alpha(GHOST_ALPHA_NEAR + (GHOST_ALPHA - GHOST_ALPHA_NEAR) * f)
