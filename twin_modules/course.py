"""
twin_modules/course.py - Obstacle course (a loop) for the digital twin.

What it does
  An obstacle loop that starts and ends at a labelled doorway in front of the robot's
  start position, counterclockwise (turn right after the doorway):
    slalom with traffic cones -> seesaw (wooden board on a metal frame, tips by physics)
    -> ramp up to a balance beam and down -> turning tube (sunk into the ground, so the
    robot walks on the flat floor inside; TUBE_SPIN_RAD_S > 0 turns its walls).
  Hidden when another module is shown: invisible and not solid.
  With the twin's competition on, the clock starts when the robot walks in through the
  doorway and stops when it comes back out, having gone round (not just stepped back).

Inputs   : the twin's MjSpec (build), MjModel/MjData (World), a robot description.
Outputs  : geoms named w_course_* ; World.timer tells twin_world when to start/stop the clock.
Requires : mujoco >= 3.2, numpy; opencv-python for the sign lettering (optional).
Limits   : the twin's walk is a scripted trot, so slopes are approximate (the body follows
           the ground tilt and the feet keep a flat-ground step). No stairs.

Author: Emma L. D. Lieker, 2026-12-07, Version 1.0.0
"""
import math

from . import common as C

try:
    import numpy as np
    import mujoco
except ImportError:
    np = mujoco = None

# =============================================================================
# MASTER VALUES - edit these; everything below is derived from them.
# =============================================================================
SIGN_TEXT        = "OBSTACLE COURSE"
SIGN_COLORS      = ((240, 120, 20), (30, 20, 50))   # board, letters (RGB 0-255)
DOOR_X_M         = 4.0                      # doorway distance in front of the start (signs visible from the start)
DOOR_OPENING_M   = 1.4                      # clear width (a Go2 is ~0.31 m wide)
DOOR_HEIGHT_M    = 1.2
POST_M           = 0.06                     # doorway post half size

COURSE_RADIUS_M  = 6.0                      # the loop
COURSE_LEADIN_M  = 1.0                      # doorway -> loop
PATH_MARKS       = True                     # small discs on the ground along the loop
PATH_MARK_STEP_M = 0.6
# stations: arc distance (m) along the loop where each one starts
SLALOM_AT_M      = 2.5
SLALOM_CONES     = 6
SLALOM_STEP_M    = 1.4
CONE_HEIGHT_M    = 0.30
CONE_RADIUS_M    = 0.09                     # at the bottom
CONE_BASE_M      = 0.25                     # square black base, side length
SEESAW_AT_M      = 12.0
SEESAW_BOARD_M   = (3.6, 0.80, 0.03)        # length, width, thickness
SEESAW_PIVOT_M   = 0.30                     # pivot height
SEESAW_MASS_KG   = 8.0
SEESAW_DAMPING   = 4.0                      # N*m*s/rad (slows the tip)
SEESAW_RETURN_KG = 1.5                      # hidden weight under the start-side end (0 = board stays put)
BEAM_AT_M        = 18.5
RAMP_LENGTH_M    = 2.0                      # each ramp (up and down), along the slope
BEAM_LENGTH_M    = 2.5
BEAM_WIDTH_M     = 0.80
BEAM_HEIGHT_M    = 0.30                     # the ramp angle follows: asin(height / ramp length)
TUBE_AT_M        = 28.0
TUBE_LENGTH_M    = 2.0
TUBE_INNER_D_M   = 0.90                     # a Go2 is ~0.40 m tall
TUBE_WALL_M      = 0.03
TUBE_SINK_M      = 0.12                     # how deep the tube sits in the ground
TUBE_SPIN_RAD_S  = 0.2                      # walls turn around the robot; 0 = still
TUBE_PANELS      = (24, 16)                 # around, along
TUBE_STRIPES     = 4                        # purple + orange stripe pairs around
TUBE_TWIST_DEG   = 200                      # how far the spiral winds from one end to the other

# =============================================================================
# Derived
# =============================================================================
NAME = "course"
_C = None                                   # loop centre, set below
_LOOP_M = 2 * math.pi * COURSE_RADIUS_M
_RAMP_ANG = math.asin(BEAM_HEIGHT_M / RAMP_LENGTH_M)
_RAMP_RUN = RAMP_LENGTH_M * math.cos(_RAMP_ANG)
_BEAM_CHORD = 2 * _RAMP_RUN + BEAM_LENGTH_M
_SEESAW_TILT = math.asin(SEESAW_PIVOT_M / (SEESAW_BOARD_M[0] / 2))
_TUBE_R = TUBE_INNER_D_M / 2
_CX = DOOR_X_M + COURSE_LEADIN_M + COURSE_RADIUS_M      # loop centre x (y = 0)


def _loop_point(s):
    """Point on the loop at arc distance s (counterclockwise from the west point)."""
    th = math.pi + s / COURSE_RADIUS_M
    return np.array([_CX + COURSE_RADIUS_M * math.cos(th), COURSE_RADIUS_M * math.sin(th)])


def _chord(s0, length):
    """Straight station starting on the loop at arc s0: (midpoint xy, yaw, arc length used)."""
    dth = 2 * math.asin(min(1.0, length / (2 * COURSE_RADIUS_M)))
    p0, p1 = _loop_point(s0), _loop_point(s0 + dth * COURSE_RADIUS_M)
    v = p1 - p0
    return (p0 + p1) / 2, math.atan2(v[1], v[0]), dth * COURSE_RADIUS_M


# =============================================================================
# Build
# =============================================================================
def build(spec, robot):
    b = C.Builder(spec, f"w_{NAME}_")

    b.tex("wood", C.wood_tex())
    b.tex("metal", C.metal_tex())
    b.mat("wood", texture="wood", repeat=(0.6, 2.5), uniform=True, specular=0.15)
    b.mat("metal", texture="metal", repeat=(2, 2), uniform=True, specular=0.8, shininess=0.7,
          reflectance=0.15)
    b.mat("orange", (*C.ORANGE, 1), specular=0.4, shininess=0.5)
    b.mat("purple", (*C.PURPLE, 1), specular=0.4, shininess=0.5)
    b.mat("reflect", (*C.WHITE_REFLECT, 1), specular=1.0, shininess=0.9, emission=0.35)
    b.mat("black", (0.08, 0.08, 0.08, 1), specular=0.1)
    b.mat("mark", (*C.MARK_COLOR, 1), emission=0.2)
    C.add_doorway(b, DOOR_X_M, DOOR_OPENING_M, DOOR_HEIGHT_M, POST_M, SIGN_TEXT, *SIGN_COLORS)

    # ---- path marks ----
    used = [(SLALOM_AT_M - 0.4, SLALOM_AT_M + SLALOM_CONES * SLALOM_STEP_M),
            (SEESAW_AT_M - 0.3, SEESAW_AT_M + _chord(SEESAW_AT_M, SEESAW_BOARD_M[0])[2] + 0.3),
            (BEAM_AT_M - 0.3, BEAM_AT_M + _chord(BEAM_AT_M, _BEAM_CHORD)[2] + 0.3),
            (TUBE_AT_M - 0.3, TUBE_AT_M + _chord(TUBE_AT_M, TUBE_LENGTH_M)[2] + 0.3)]
    if PATH_MARKS:
        k = 0
        x = DOOR_X_M + 0.5
        while x < DOOR_X_M + COURSE_LEADIN_M - 0.1:
            b.geom(None, f"mark{k}", b.CYL, (0.06, 0.002), (x, 0, 0.002), material="mark", solid=False)
            x += PATH_MARK_STEP_M
            k += 1
        s = 0.0
        while s < _LOOP_M - 0.2:
            if not any(a <= s <= z for a, z in used):
                p = _loop_point(s)
                b.geom(None, f"mark{k}", b.CYL, (0.06, 0.002), (p[0], p[1], 0.002),
                       material="mark", solid=False)
                k += 1
            s += PATH_MARK_STEP_M

    # ---- slalom: traffic cones (bands = frustum meshes, shared) ----
    bands = [(0.00, 0.16, "orange"), (0.16, 0.23, "reflect"), (0.23, 0.30, "orange"),
             (0.30, 0.36, "reflect"), (0.36, 1.00, "orange")]
    base_h, r_top, n = 0.03, 0.025, 24
    for i, (f0, f1, _) in enumerate(bands):
        vert = []
        for f in (f0, min(f1, 1.0)):
            z, r = f * CONE_HEIGHT_M, CONE_RADIUS_M + (r_top - CONE_RADIUS_M) * f
            for k in range(n):
                a = 2 * math.pi * k / n
                vert += [r * math.cos(a), r * math.sin(a), z]
        b.mesh(f"cone_band{i}", vert)
    for i in range(SLALOM_CONES):
        p = _loop_point(SLALOM_AT_M + i * SLALOM_STEP_M)
        b.geom(None, f"cone{i}_base", b.BOX, (CONE_BASE_M / 2, CONE_BASE_M / 2, base_h / 2),
               (p[0], p[1], base_h / 2), material="black")
        for k, (_, _, mname) in enumerate(bands):
            b.geom(None, f"cone{i}_b{k}", b.MESH, (), (p[0], p[1], base_h),
                   meshname=f"cone_band{k}", material=mname)

    # ---- seesaw: metal A-frame (static) + wooden board on a hinge ----
    L, W, T = SEESAW_BOARD_M
    mid, yaw, _ = _chord(SEESAW_AT_M, L)
    q = C.qyaw(yaw)
    c, s_ = math.cos(yaw), math.sin(yaw)
    fw = 0.03                                            # frame tube half size
    for k, side in enumerate((-1, 1)):
        oy = side * (W / 2 + 0.06)
        for j, lean in enumerate((-1, 1)):
            foot = np.array([lean * 0.30, oy])
            top = np.array([0.0, oy])
            ln = math.hypot(0.30, SEESAW_PIVOT_M)
            ang = math.atan2(0.30, SEESAW_PIVOT_M) * lean
            cx, cy = (foot + top) / 2
            pos = (mid[0] + c * cx - s_ * cy, mid[1] + s_ * cx + c * cy, SEESAW_PIVOT_M / 2)
            b.geom(None, f"seesaw_leg{k}{j}", b.BOX, (fw, fw, ln / 2), pos,
                   quat=C.qmul(q, C.qaxis((0, 1, 0), -ang)), material="metal")
        b.geom(None, f"seesaw_foot{k}", b.BOX, (0.34, fw, 0.015),
               (mid[0] - s_ * oy, mid[1] + c * oy, 0.015), quat=q, material="metal")
    b.geom(None, "seesaw_axle", b.CYL, (0.025, W / 2 + 0.09), (mid[0], mid[1], SEESAW_PIVOT_M),
           quat=C.qmul(q, C.qaxis((1, 0, 0), math.pi / 2)), material="metal", solid=False)
    board = b.body("seesaw", [mid[0], mid[1], SEESAW_PIVOT_M], q)
    b.joint(board, "seesaw_hinge", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 1, 0],
            range=[-_SEESAW_TILT - 0.05, _SEESAW_TILT + 0.05],
            limited=mujoco.mjtLimited.mjLIMITED_TRUE, damping=SEESAW_DAMPING)
    z_bot, z_top = 0.005, 0.005 + T
    b.geom(board, "seesaw_board_walk", b.BOX, (L / 2, W / 2, T / 2), (0, 0, (z_bot + z_top) / 2),
           material="wood", mass=SEESAW_MASS_KG, friction=[1.0, 0.02, 0.01])
    if SEESAW_RETURN_KG > 0:                  # counterweight under the start-side end (not visible, not solid)
        b.geom(board, "seesaw_weight", b.BOX, (0.05, W / 4, 0.01), (-L / 2 + 0.1, 0, z_bot),
               mass=SEESAW_RETURN_KG, solid=False, rgba=[0, 0, 0, 0])
    # thin wedges at both ends: the top surface runs on to the ground, so there is no step onto the board
    sa, ca = math.sin(_SEESAW_TILT), math.cos(_SEESAW_TILT)
    lt = (SEESAW_PIVOT_M - L / 2 * sa + z_top * ca) / sa
    for k, e in enumerate((-1, 1)):
        x0, x1 = e * L / 2, e * (L / 2 + lt)
        vert = []
        for y in (-W / 2, W / 2):
            vert += [x0, y, z_top, x0, y, z_bot, x1, y, z_top - 0.002]
        b.mesh(f"seesaw_lip{k}", vert)
        b.geom(board, f"seesaw_lip{k}_walk", b.MESH, (), (0, 0, 0), meshname=f"seesaw_lip{k}",
               material="wood", mass=0.3, friction=[1.0, 0.02, 0.01])

    # ---- ramp up, balance beam, ramp down (wood on metal trestles) ----
    mid, yaw, _ = _chord(BEAM_AT_M, _BEAM_CHORD)
    q = C.qyaw(yaw)
    c, s_ = math.cos(yaw), math.sin(yaw)
    bt = 0.04

    def local(x, y, z):
        return (mid[0] + c * x - s_ * y, mid[1] + s_ * x + c * y, z)

    for k, sign in enumerate((-1, 1)):                   # -1 = up ramp (entry), +1 = down ramp
        xc = sign * (BEAM_LENGTH_M / 2 + _RAMP_RUN / 2)
        zc = BEAM_HEIGHT_M / 2 - bt / 2 * math.cos(_RAMP_ANG)
        b.geom(None, f"ramp{k}_walk", b.BOX, (RAMP_LENGTH_M / 2, BEAM_WIDTH_M / 2, bt / 2),
               local(xc, 0, zc), quat=C.qmul(q, C.qaxis((0, 1, 0), sign * _RAMP_ANG)),
               material="wood", friction=[1.0, 0.02, 0.01])
    b.geom(None, "beam_walk", b.BOX, (BEAM_LENGTH_M / 2, BEAM_WIDTH_M / 2, bt / 2),
           local(0, 0, BEAM_HEIGHT_M - bt / 2), quat=q, material="wood", friction=[1.0, 0.02, 0.01])
    for k, x in enumerate((-BEAM_LENGTH_M / 2 + 0.15, BEAM_LENGTH_M / 2 - 0.15)):
        b.geom(None, f"beam_leg{k}", b.BOX, (0.04, BEAM_WIDTH_M / 2 - 0.02, (BEAM_HEIGHT_M - bt) / 2),
               local(x, 0, (BEAM_HEIGHT_M - bt) / 2), quat=q, material="metal")

    # ---- turning tube: panels on a spinning hinge, spiral stripes ----
    mid, yaw, _ = _chord(TUBE_AT_M, TUBE_LENGTH_M)
    na, nl = TUBE_PANELS
    tube = b.body("tube", [mid[0], mid[1], _TUBE_R + 0.005 - TUBE_SINK_M], C.qyaw(yaw))
    b.joint(tube, "tube_spin", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[1, 0, 0], damping=0.5,
            armature=5.0)
    r_mid = _TUBE_R + TUBE_WALL_M / 2
    half_w = math.pi * r_mid / na * 1.04
    per = max(1, na // (2 * TUBE_STRIPES))
    twist = math.radians(TUBE_TWIST_DEG) / max(1, nl - 1)          # each ring is turned a bit more
    for j in range(nl):
        x = -TUBE_LENGTH_M / 2 + (j + 0.5) * TUBE_LENGTH_M / nl
        for k in range(na):
            phi = 2 * math.pi * k / na + j * twist
            b.geom(tube, f"tube_p{j}_{k}", b.BOX, (TUBE_LENGTH_M / nl / 2, half_w, TUBE_WALL_M / 2),
                   (x, r_mid * math.cos(phi), r_mid * math.sin(phi)),
                   quat=C.qaxis((1, 0, 0), phi - math.pi / 2),
                   material="purple" if (k // per) % 2 == 0 else "orange", mass=0.6,
                   friction=[0.9, 0.02, 0.01])
    b.exclude("tube")


# =============================================================================
# Run time
# =============================================================================
class World(C.Module):
    NAME = NAME
    COMPETE = True

    def __init__(self, m, robot, collide=True):
        super().__init__(m, robot, collide)
        self.see_q = m.jnt_qposadr[m.joint(f"w_{NAME}_seesaw_hinge").id]
        self.see_v = m.jnt_dofadr[m.joint(f"w_{NAME}_seesaw_hinge").id]
        self.tube_q = m.jnt_qposadr[m.joint(f"w_{NAME}_tube_spin").id]
        self.tube_v = m.jnt_dofadr[m.joint(f"w_{NAME}_tube_spin").id]
        self.prev_x = None
        self.far = False

    def reset(self, d):
        """Seesaw back down on the entry side, tube still; a running time is cancelled."""
        self.prev_x = None
        self.far = False
        d.qpos[self.see_q] = -_SEESAW_TILT
        d.qvel[self.see_v] = 0.0
        d.qpos[self.tube_q] = 0.0
        d.qvel[self.tube_v] = 0.0

    def before_step(self, d):
        d.qvel[self.tube_v] = TUBE_SPIN_RAD_S

    def timer(self, d, heading, running):
        """In through the doorway = start; out again after going round = finish."""
        x, y = float(d.qpos[0]), float(d.qpos[1])
        in_door = abs(y) < DOOR_OPENING_M / 2 + 0.1
        px = self.prev_x
        self.prev_x = x
        if px is None:
            return None
        if not running:
            self.far = False
            return "start" if (px < DOOR_X_M <= x and in_door) else None
        if math.hypot(x - DOOR_X_M, y) > COURSE_RADIUS_M:
            self.far = True                              # went round, not just stepped back
        if self.far and px > DOOR_X_M >= x and in_door:
            self.far = False
            return "finish"
        return None
