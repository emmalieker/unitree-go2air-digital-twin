"""
twin_modules/maze.py - Brick-walled maze for the digital twin.

What it does
  A maze of MAZE_CELLS cells with exactly one path from a labelled doorway (straight in
  front of the robot's start position) to an exit in the same front wall, mirrored around
  the wall's centre (EXIT_SIDE, DOOR_OFFSET_CELLS), marked by a flat green floor arrow
  outside it, pointing out, with EXIT_TEXT written inside (hidden by the walls from inside).
  MAZE_SEED None = a new layout every time the maze is shown. Every layout has a way out
  of exactly PATH_CELLS cells with about the same number of turns and branch points (random
  mazes are made until one matches), so times compare.
  Way-out hint (off at the start, toggle with World.toggle_hint): small floor arrows from
  the robot's cell along the shortest way out, plus arrows in the open cells around it,
  each pointing along its own way out, so facing the wrong way shows an arrow pointing back.
  Outside the maze, a line of arrows leads from the robot to the doorway (HINT_LEADIN).
  Hint arrows are named w_hint* (not w_maze_*), so showing or hiding the maze leaves them alone.
  With the twin's competition on, the clock starts at the doorway and stops when the robot
  walks out through the exit. Mazes of different sizes or path lengths are ranked separately; a run with the hint on is saved with
  hint = yes and, with MAZE_HINT_RANKED False, gets no rank.

Inputs   : the twin's MjSpec (build), MjModel/MjData (World), a robot description.
Outputs  : geoms named w_maze_* and w_hint* ; World.timer tells twin_world when to start/stop.
Requires : mujoco >= 3.2, numpy; opencv-python for the sign lettering (optional).

v1.1.0: hint also works from outside (arrows lead to the doorway); bigger, glowing arrows.
v1.2.0: exit next to the entrance in the front wall; fixed way-out length (PATH_CELLS) and
        matched difficulty (turns and branch points within TURN_TOL / BRANCH_TOL).
v1.3.0: green exit pillar replaced by a flat green floor arrow with "Exit" inside.

Author: Emma L. D. Lieker, 2026-12-11, Version 1.3.0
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
SIGN_TEXT        = "MAZE"
SIGN_COLORS      = ((110, 50, 160), (255, 255, 255))   # board, letters (RGB 0-255)
DOOR_X_M         = 4.0                      # doorway distance in front of the start (= the maze's near side)
DOOR_HEIGHT_M    = 1.2
POST_M           = 0.06                     # doorway post half size

MAZE_CELLS       = (15, 15)                 # maze size in cells: x (away from the robot), y
MAZE_CELL_M      = 1.0
MAZE_WALL_M      = (0.6, 0.05)              # height (above the robot's camera), half thickness
MAZE_SEED        = None                     # None = new maze each time it is shown; int = always the same
EXIT_SIDE        = "right"                  # exit side of the front wall, seen from the robot; the entrance
                                            # (straight ahead of the start) is the mirror opening
DOOR_OFFSET_CELLS = 2                       # entrance and exit are this many cells from the wall's centre
PATH_CELLS       = None                     # cells on the way out; None = about a third of all cells;
                                            # 0 = any length (old behaviour); rounded to a reachable value
MATCH_DIFFICULTY = True                     # also match turns and branch points on the way out
TURN_SHARE       = 0.62                     # target turns per way-out cell (75 cells -> 47 turns)
BRANCH_SHARE     = 0.08                     # target branch points (wrong choice possible) per way-out cell
TURN_TOL         = 2                        # allowed difference from the turn target
BRANCH_TOL       = 2                        # allowed difference from the branch target
MAX_TRIES        = 20000                    # mazes tried per layout; the closest is used if none matches
EXIT_TEXT        = "Exit"                   # written inside the exit arrow
EXIT_ARROW_M     = (1.0, 0.5, 0.8, 0.35)    # floor arrow: length, shaft width, head width, head length
EXIT_ARROW_GAP_M = 0.15                     # gap between the front wall and the arrow's tail

# Way-out hint (floor arrows)
HINT_ON_START    = False                    # arrows shown when the twin starts
HINT_PER_CELL    = 2                        # arrows per cell along its way out (2 = every 0.5 m with 1 m cells)
HINT_SIZE_M      = (0.22, 0.16)             # arrow length, width (v1.0.0: 0.14 x 0.10 was hard to see from afar)
HINT_GLOW        = 0.6                      # arrow glow (emission 0..1) so they stand out on the floor
HINT_LEADIN      = True                     # outside the maze: arrows from the robot to the doorway
HINT_LEADIN_STEP_M = 0.5                    # spacing of the lead-in arrows
HINT_LEADIN_MAX  = 40                       # most lead-in arrows (40 x 0.5 m = 20 m)
HINT_AHEAD       = None                     # None = whole way out; N = only the next N cells
HINT_NEAR_CELLS  = 1                        # arrows in open cells up to this many steps around the robot (0 = route only)
HINT_RANKED      = True                     # False: maze times with the hint on are saved (hint = yes) but not ranked

# =============================================================================
# Derived
# =============================================================================
NAME = "maze"
_X0 = DOOR_X_M
_SIDE = {"right": 1, "left": -1}[EXIT_SIDE]  # robot's right = -y, so the entrance row sits above the exit row
_DOOR_J = MAZE_CELLS[1] // 2 + (DOOR_OFFSET_CELLS if _SIDE > 0 else -DOOR_OFFSET_CELLS
                                - (1 - MAZE_CELLS[1] % 2))
_EXIT_J = MAZE_CELLS[1] - 1 - _DOOR_J        # mirror row around the wall's centre
assert 0 <= min(_DOOR_J, _EXIT_J) and _DOOR_J != _EXIT_J, "DOOR_OFFSET_CELLS too big or 0 for MAZE_CELLS"
_Y0 = -(_DOOR_J + 0.5) * MAZE_CELL_M         # entrance row centred on the doorway (robot's start line)
_EXIT_Y = _Y0 + (_EXIT_J + 0.5) * MAZE_CELL_M
EXIT_TEXT_QUAT = (0.7071068, 0, 0, 0.7071068)   # texture x runs along -y: reads left to right when walking out
_PATH_MIN = abs(_DOOR_J - _EXIT_J) + 1       # shortest possible way out (cells), sets the parity
_PATH_T = (round(MAZE_CELLS[0] * MAZE_CELLS[1] / 3) if PATH_CELLS is None else PATH_CELLS)
if _PATH_T:
    _PATH_T = max(_PATH_MIN, _PATH_T)
    _PATH_T += (_PATH_T - _PATH_MIN) % 2     # only lengths of the same parity as the shortest exist
_MATCH = bool(_PATH_T) and MATCH_DIFFICULTY
_TURN_T = round(TURN_SHARE * _PATH_T)
_BRANCH_T = round(BRANCH_SHARE * _PATH_T)
_HINT_SLOTS = HINT_PER_CELL * (MAZE_CELLS[0] * MAZE_CELLS[1] + 1) + (HINT_LEADIN_MAX if HINT_LEADIN else 0)
_DOOR_OPENING_M = MAZE_CELL_M - 2 * POST_M   # the doorway is as wide as a corridor


def path_stats(v, hw):
    """(cells, turns, branch points) of the only path from the entrance cell to the exit cell.
    A branch point is a path cell with a third (or fourth) opening: a wrong choice is possible."""
    nx, ny = MAZE_CELLS

    def nbrs(i, j):
        return [(a, b) for a, b in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1))
                if 0 <= a < nx and 0 <= b < ny and not (v[max(i, a), j] if a != i else hw[i, max(j, b)])]
    prev, queue = {(0, _DOOR_J): None}, [(0, _DOOR_J)]
    for c in queue:
        for n in nbrs(*c):
            if n not in prev:
                prev[n] = c
                queue.append(n)
    p = [(0, _EXIT_J)]
    while prev[p[-1]] is not None:
        p.append(prev[p[-1]])
    p = [(-1, _DOOR_J)] + p[::-1] + [(-1, _EXIT_J)]      # walk in and out through the front wall
    turns = sum((p[k][0] - p[k - 1][0], p[k][1] - p[k - 1][1]) != (p[k + 1][0] - p[k][0], p[k + 1][1] - p[k][1])
                for k in range(1, len(p) - 1))
    branches = sum(len(nbrs(*c)) > 2 for c in p[2:-2])
    return len(p) - 2, turns, branches


def _miss(st):
    """How far a layout is from the targets (0 = accepted)."""
    n, t, b = st
    m = abs(n - _PATH_T) * 100
    if _MATCH:
        m += max(0, abs(t - _TURN_T) - TURN_TOL) + max(0, abs(b - _BRANCH_T) - BRANCH_TOL)
    return m


def make_maze(rng):
    """Random mazes until the way out has _PATH_T cells (and, with MATCH_DIFFICULTY, turns and
    branch points within tolerance); the closest after MAX_TRIES. Returns (v, hw, exit_row, stats)."""
    best = None
    for _ in range(MAX_TRIES if _PATH_T else 1):
        v, hw = _one_maze(rng)
        st = path_stats(v, hw)
        if best is None or _miss(st) < _miss(best[2]):
            best = (v, hw, st)
        if not _PATH_T or _miss(st) == 0:
            break
    else:
        print(f"maze: no layout matched in {MAX_TRIES} tries; using cells/turns/branches {best[2]}")
    v, hw, n = best
    v[0, _DOOR_J] = False                               # entrance (doorway)
    v[0, _EXIT_J] = False                               # exit, same front wall
    return v, hw, _EXIT_J, n


def _one_maze(rng):
    """Recursive backtracker (one path between any two cells). Returns (v_wall, h_wall)."""
    nx, ny = MAZE_CELLS
    seen = np.zeros((nx, ny), bool)
    v = np.ones((nx + 1, ny), bool)                     # v[i, j]: wall on the x = i line, row j
    hw = np.ones((nx, ny + 1), bool)                    # hw[i, j]: wall on the y = j line, column i
    start = (0, _DOOR_J)
    stack, seen[start] = [start], True
    while stack:
        i, j = stack[-1]
        nb = [(i + a, j + b) for a, b in ((1, 0), (-1, 0), (0, 1), (0, -1))
              if 0 <= i + a < nx and 0 <= j + b < ny and not seen[i + a, j + b]]
        if not nb:
            stack.pop()
            continue
        a, b = nb[rng.integers(len(nb))]
        if a != i:
            v[max(i, a), j] = False
        else:
            hw[i, max(j, b)] = False
        seen[a, b] = True
        stack.append((a, b))
    return v, hw


# =============================================================================
# Build
# =============================================================================
def build(spec, robot):
    b = C.Builder(spec, f"w_{NAME}_")
    nx, ny = MAZE_CELLS
    h, t = MAZE_WALL_M

    b.tex("brick", C.brick_tex())
    seg = MAZE_CELL_M - 2 * t                           # every wall piece has the same size (between corner posts)
    b.mat("brick", texture="brick",
          repeat=(seg / (2 * C.BRICK_M[0]), h / (8 * C.BRICK_M[1])), specular=0.05)
    b.mat("post", (0.62, 0.30, 0.24, 1), specular=0.05)
    b.mat("green", (*C.EXIT_GREEN, 1), emission=0.25)
    C.add_doorway(b, DOOR_X_M, _DOOR_OPENING_M, DOOR_HEIGHT_M, POST_M, SIGN_TEXT, *SIGN_COLORS)

    # every possible wall piece (each maze switches a subset on)
    for i in range(nx + 1):
        for j in range(ny):
            b.geom(None, f"v{i}_{j}", b.BOX, (t, MAZE_CELL_M / 2 - t, h / 2),
                   (_X0 + i * MAZE_CELL_M, _Y0 + (j + 0.5) * MAZE_CELL_M, h / 2), material="brick")
    for i in range(nx):
        for j in range(ny + 1):
            b.geom(None, f"h{i}_{j}", b.BOX, (MAZE_CELL_M / 2 - t, t, h / 2),
                   (_X0 + (i + 0.5) * MAZE_CELL_M, _Y0 + j * MAZE_CELL_M, h / 2), material="brick")
    # corner posts: the walls stop short of each grid corner and a slightly bigger post fills it,
    # so no two faces lie in the same plane (that caused flicker)
    for i in range(nx + 1):
        for j in range(ny + 1):
            b.geom(None, f"c{i}_{j}", b.BOX, (t + 0.006, t + 0.006, h / 2 + 0.006),
                   (_X0 + i * MAZE_CELL_M, _Y0 + j * MAZE_CELL_M, h / 2 + 0.006), material="post")
    # exit: flat green floor arrow outside the exit, pointing out (-x), lettered on the shaft.
    # Walkable (_walk) and not solid; a mesh is drawn as its convex hull, so shaft and head are separate.
    al, sw_, hw_, hl = EXIT_ARROW_M
    tail = _X0 - EXIT_ARROW_GAP_M
    sl = al - hl                                        # shaft length
    b.geom(None, "exit_walk", b.BOX, (sl / 2, sw_ / 2, 0.002), (tail - sl / 2, _EXIT_Y, 0.003),
           material="green", solid=False)
    b.mesh("exit_head", [c for z in (0.001, 0.005) for x, y in
                         ((tail - sl, hw_ / 2), (tail - sl, -hw_ / 2), (tail - al, 0.0)) for c in (x, _EXIT_Y + y, z)])
    b.geom(None, "exit_head_walk", b.MESH, (), (0, 0, 0), meshname="exit_head", material="green", solid=False)
    tw_ = 0.9 * sw_                                     # lettering across the shaft, read when walking out
    th_ = min(0.8 * sl, tw_ / 3)
    green = tuple(int(255 * c) for c in C.EXIT_GREEN)
    img = C.sign_tex(EXIT_TEXT, green, (255, 255, 255), h=128, w=int(128 * tw_ / th_))
    img[:8], img[-8:], img[:, :8], img[:, -8:] = green, green, green, green   # no frame, just the word
    b.tex("exit_text", img)
    b.mat("exit_text", texture="exit_text", specular=0.3, emission=0.25)  # same look as "green"
    b.geom(None, "exit_text_walk", b.BOX, (tw_ / 2, th_ / 2, 0.002), (tail - sl / 2, _EXIT_Y, 0.0045),
           quat=EXIT_TEXT_QUAT, material="exit_text", solid=False)

    # way-out hint arrows: named w_hint*, outside the w_maze_ group, so show/hide leaves them alone
    L, W = HINT_SIZE_M
    tri = [(0.6 * L, 0.0), (-0.4 * L, W / 2), (-0.4 * L, -W / 2)]
    spec.add_mesh(name="w_hint_tri",
                  uservert=[c for z in (0.001, 0.005) for x, y in tri for c in (x, y, z)])
    spec.add_material(name="w_hint_mat", emission=HINT_GLOW, specular=0.2)
    for k in range(_HINT_SLOTS):
        g = spec.worldbody.add_geom(name=f"w_hint{k}", type=mujoco.mjtGeom.mjGEOM_MESH,
                                    meshname="w_hint_tri", pos=[0, 0, 0], rgba=[*C.MARK_COLOR, 0])
        g.material = "w_hint_mat"
        g.contype, g.conaffinity = 0, 0


# =============================================================================
# Run time
# =============================================================================
class World(C.Module):
    NAME = NAME
    COMPETE = True

    def __init__(self, m, robot, collide=True):
        super().__init__(m, robot, collide)
        nx, ny = MAZE_CELLS
        self.vwall = np.full((nx + 1, ny), -1)
        self.hwall = np.full((nx, ny + 1), -1)
        self.corner = np.full((nx + 1, ny + 1), -1)
        head = f"w_{NAME}_"
        for g in self.geoms:
            nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
            rest = nm[len(head):]
            if rest and rest[0] in "vhc" and "_" in rest[1:]:
                try:
                    i, j = (int(x) for x in rest[1:].split("_"))
                except ValueError:
                    continue
                {"v": self.vwall, "h": self.hwall, "c": self.corner}[rest[0]][i, j] = g
        self.rng = np.random.default_rng(MAZE_SEED)
        self.maze = None
        self.hint_g = np.array([m.geom(f"w_hint{k}").id for k in range(_HINT_SLOTS)])
        self.hint_p0 = m.geom_pos[self.hint_g].copy()     # compile offsets (mesh centred / aligned)
        self.hint_q0 = m.geom_quat[self.hint_g].copy()
        self.hint_on = HINT_ON_START
        self.hint_dir = None                              # per cell: way-out step (di, dj)
        self.hint_key = None
        self._hide_hint()
        self.prev_x = None

    # ---- show / hide ----
    def show(self, d=None):
        note = super().show(d)
        self._layout()
        n, t, b = self.stats
        return note + (" (new layout)" if MAZE_SEED is None else "") + f" way out {n} cells, {t} turns, {b} branches"

    def hide(self):
        super().hide()
        self.hint_key = None
        self._hide_hint()

    def _layout(self):
        if MAZE_SEED is not None:
            self.rng = np.random.default_rng(MAZE_SEED)
        v, hw, row, self.stats = make_maze(self.rng)
        self.maze = (v, hw, row)
        self.set_geoms(self.vwall.ravel(), v.ravel())
        self.set_geoms(self.hwall.ravel(), hw.ravel())
        nx, ny = MAZE_CELLS
        c = np.zeros((nx + 1, ny + 1), bool)              # a post wherever a wall touches the corner
        c[:, :-1] |= v
        c[:, 1:] |= v
        c[:-1, :] |= hw
        c[1:, :] |= hw
        self.set_geoms(self.corner.ravel(), c.ravel())
        self.hint_dir = self._way_out(v, hw, row)
        self.hint_key = None

    def reset(self, d):
        self.prev_x = None

    def label(self):
        lab = f"maze {MAZE_CELLS[0]}x{MAZE_CELLS[1]}"
        return f"{lab} path {_PATH_T}" if _PATH_T else lab

    def ranked(self):
        return HINT_RANKED

    def update(self, d, heading):
        self._hint(d)
        return []

    def timer(self, d, heading, running):
        x, y = float(d.qpos[0]), float(d.qpos[1])
        in_door = abs(y) < MAZE_CELL_M / 2 + 0.1
        px = self.prev_x
        self.prev_x = x
        if px is None:
            return None
        if not running:
            return "start" if (px < DOOR_X_M <= x and in_door) else None
        out_exit = abs(y - _EXIT_Y) < MAZE_CELL_M / 2 + 0.1   # walked out through the exit opening
        return "finish" if (px >= DOOR_X_M > x and out_exit) else None

    def hint_used(self):
        return self.hint_on

    # ---- way-out hint ----
    def toggle_hint(self, on=None):
        """Arrows on/off (on=None flips). Returns a short note."""
        self.hint_on = (not self.hint_on) if on is None else bool(on)
        self.hint_key = None
        if not self.hint_on:
            self._hide_hint()
        return f"maze way-out hint: {'on' if self.hint_on else 'off'}"

    def _hide_hint(self):
        self.m.geom_rgba[self.hint_g, 3] = 0.0
        self.m.geom_pos[self.hint_g] = self.hint_p0 + (0, 0, -1)

    @staticmethod
    def _open(v, hw, a, b):
        """True if cells a and b (neighbours; i = -1 is the square in front of the doorway) connect."""
        nx, ny = MAZE_CELLS
        (i, j), (k, l) = a, b
        if not (-1 <= k < nx and 0 <= l < ny) or (k == -1 and l != _DOOR_J):
            return False
        if i == -1 or k == -1:
            return j == l == _DOOR_J and {i, k} == {-1, 0}
        return not v[max(i, k), j] if i != k else not hw[i, max(j, l)]

    def _way_out(self, v, hw, row):
        """Breadth-first search from the exit cell: each cell's step towards the exit."""
        nx, ny = MAZE_CELLS
        dirs = {(0, row): (-1, 0)}                        # the exit cell points out through the front wall
        queue = [(0, row)]
        for c in queue:
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nb = (c[0] + di, c[1] + dj)
                if nb not in dirs and self._open(v, hw, c, nb):
                    dirs[nb] = (-di, -dj)
                    queue.append(nb)
        return dirs

    def _hint(self, d):
        if not self.hint_on or not self.visible or self.hint_dir is None:
            return
        nx, ny = MAZE_CELLS
        x, y = float(d.qpos[0]), float(d.qpos[1])
        i = math.floor((x - _X0) / MAZE_CELL_M)
        j = min(ny - 1, max(0, math.floor((y - _Y0) / MAZE_CELL_M)))
        inside = 0 <= i < nx and _Y0 <= y <= _Y0 + ny * MAZE_CELL_M
        lead = []                                         # (x, y, yaw) arrows from the robot to the doorway
        near_exit = not inside and x < _X0 and abs(y - _EXIT_Y) < MAZE_CELL_M and x > _X0 - 1.5 * MAZE_CELL_M
        if near_exit or i >= nx:
            cur = None                                    # just out through the exit
        elif inside:
            cur = (i, j)
        else:
            cur = (-1, _DOOR_J)                           # outside: the square in front of the doorway
            gx, gy = _X0 - 0.5 * MAZE_CELL_M, _Y0 + (_DOOR_J + 0.5) * MAZE_CELL_M
            dist = math.hypot(gx - x, gy - y)
            if HINT_LEADIN and dist > 0.6 * MAZE_CELL_M:
                yaw = math.atan2(gy - y, gx - x)
                n = min(HINT_LEADIN_MAX, int(dist / HINT_LEADIN_STEP_M))
                for s_ in range(1, n + 1):
                    t = s_ * HINT_LEADIN_STEP_M
                    if t > dist - 0.5 * MAZE_CELL_M:
                        break
                    lead.append((x + t * math.cos(yaw), y + t * math.sin(yaw), yaw))
        key = (cur, round(x / 0.25), round(y / 0.25)) if lead else cur
        if key == self.hint_key:
            return
        self.hint_key = key
        if cur is None:
            self._hide_hint()
            return
        v, hw, _ = self.maze
        cells, c, n = [], cur, 0                           # the way out from the robot's cell
        while c in self.hint_dir and c not in cells:
            cells.append(c)
            if HINT_AHEAD is not None and n >= HINT_AHEAD:
                break
            c = (c[0] + self.hint_dir[c][0], c[1] + self.hint_dir[c][1])
            n += 1
        ring = [cur]                                      # open cells around the robot
        for _ in range(HINT_NEAR_CELLS):
            ring = ring + [(a + di, b + dj) for a, b in ring for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1))
                           if self._open(v, hw, (a, b), (a + di, b + dj))]
        for c in ring:
            if c not in cells and c in self.hint_dir:
                cells.append(c)
        k = 0
        for (ax, ay, yaw) in lead:
            k = self._put(k, ax, ay, yaw)
        for (a, b) in cells:
            di, dj = self.hint_dir[(a, b)]
            yaw = math.atan2(dj, di)
            cx0 = _X0 + (a + 0.5) * MAZE_CELL_M
            cy0 = _Y0 + (b + 0.5) * MAZE_CELL_M
            for s in range(HINT_PER_CELL):
                f = ((s + 0.5) / HINT_PER_CELL - 0.5) * MAZE_CELL_M
                k = self._put(k, cx0 + f * di, cy0 + f * dj, yaw)
        rest = self.hint_g[k:]
        self.m.geom_rgba[rest, 3] = 0.0
        self.m.geom_pos[rest] = self.hint_p0[k:] + (0, 0, -1)

    def _put(self, k, x, y, yaw):
        """Place arrow slot k at (x, y) pointing along yaw. Returns the next free slot."""
        if k >= _HINT_SLOTS:
            return k
        g, p0 = self.hint_g[k], self.hint_p0[k]
        cy, sy = math.cos(yaw), math.sin(yaw)
        self.m.geom_pos[g] = (x + cy * p0[0] - sy * p0[1], y + sy * p0[0] + cy * p0[1], p0[2])
        qq = np.zeros(4)
        mujoco.mju_mulQuat(qq, np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]), self.hint_q0[k])
        self.m.geom_quat[g] = qq
        self.m.geom_rgba[g, 3] = 1.0
        return k + 1

    def status_hint(self):
        return {"on": self.hint_on}
