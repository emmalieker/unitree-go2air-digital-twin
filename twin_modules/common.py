"""
twin_modules/common.py - Shared pieces for the twin's world modules (course, maze, race).

What it does
  Everything the world modules have in common, so each module file holds only its
  own layout and master values:
    - procedural textures (wood, brick, brushed metal, checker) and sign lettering,
    - small quaternion helpers,
    - Builder: adds textures, materials, meshes and geoms to the twin's MjSpec,
    - Module: the base class of every module (show / hide / solid / bump_stop),
    - Competition: timer, ranking CSV, confetti, screen status (shared by all modules),
    - ROBOTS: what a module needs to know about the robot it is built for, so the same
      module works in another twin (e.g. a Unitree R1 humanoid): base body name, nose
      distance, body width and height, and the model file used for a ghost copy.
  Not run on its own: twin_world.py loads the modules, go2_twin.py loads twin_world.py.

Inputs   : MjSpec (build time), MjModel/MjData (run time), a robot description (ROBOTS).
Outputs  : geoms named w_<module>_* ; the ranking CSV (Competition).
Requires : mujoco >= 3.2, numpy; opencv-python for the sign lettering (optional).

Author: Emma L. D. Lieker, 2026-12-07, Version 1.0.0
"""
import csv
import math
import os
from datetime import datetime

try:
    import numpy as np
    import mujoco
except ImportError:                             # pure-Python use (a module's layout only)
    np = mujoco = None

try:
    import cv2
except ImportError:
    cv2 = None

# =============================================================================
# MASTER VALUES - edit these; everything below is derived from them.
# =============================================================================
# The robot a module is built for. Add an entry to use the modules with another twin.
ROBOTS = {
    "go2": {"body": "base", "nose_m": 0.35, "width_m": 0.31, "height_m": 0.40, "model": "go2.xml"},
    "r1":  {"body": "base", "nose_m": 0.25, "width_m": 0.45, "height_m": 1.20, "model": "r1.xml"},
}
DEFAULT_ROBOT    = "go2"                    # environment GO2_TWIN_ROBOT overrides it

# Competition (timer + ranking + confetti); each module says whether it takes part
RANKING_FILE     = "data/rankings.csv"      # relative = next to the twin; plain CSV, edit or delete rows freely
RANKING_TOP_N    = 5                        # rows shown on screen after a finish
RANKING_SHOW_S   = 12.0                     # how long the ranking stays on screen
DEFAULT_PLAYER   = "player"
CONFETTI         = True
CONFETTI_PIECES  = 80
CONFETTI_S       = 4.0                      # seconds until the confetti disappears

# Colours used by more than one module (RGB 0-1)
ORANGE           = (1.00, 0.42, 0.05)
PURPLE           = (0.48, 0.20, 0.72)
WHITE_REFLECT    = (0.97, 0.97, 0.97)
METAL            = (0.62, 0.64, 0.67)
EXIT_GREEN       = (0.15, 0.80, 0.30)
MARK_COLOR       = (0.95, 0.90, 0.55)
BRICK_M          = (0.22, 0.07)             # brick length, height (texture scale: maze + race walls)

# =============================================================================
# Derived
# =============================================================================
_HERE = os.path.dirname(os.path.abspath(__file__))
_RANK_PATH = RANKING_FILE if os.path.isabs(RANKING_FILE) else os.path.join(
    os.path.dirname(_HERE), RANKING_FILE)             # next to twin_world.py / go2_twin.py
RANK_COLS = ["rank", "world", "name", "time", "seconds", "date_time", "hint"]


def robot_info(name=None):
    """The robot description a module builds for (a ROBOTS entry; falls back to the Go2)."""
    key = str(name or os.environ.get("GO2_TWIN_ROBOT") or DEFAULT_ROBOT).lower()
    if key not in ROBOTS:
        key = DEFAULT_ROBOT
    info = dict(ROBOTS[key])
    info["name"] = key
    return info


# ---------------- quaternions ----------------
def qyaw(yaw):
    return [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]


def qmul(a, b):
    q = np.zeros(4)
    mujoco.mju_mulQuat(q, np.array(a, float), np.array(b, float))
    return list(q)


def qaxis(axis, ang):
    s = math.sin(ang / 2)
    return [math.cos(ang / 2), axis[0] * s, axis[1] * s, axis[2] * s]


# ---------------- procedural textures (no image files) ----------------
def wood_tex(h=256, w=512, seed=1):
    rng = np.random.default_rng(seed)
    y = np.arange(h)[:, None]
    x = np.arange(w)[None, :]
    wob = 6 * np.sin(x / 47.0 + rng.uniform(0, 6)) + 3 * np.sin(x / 13.0)
    grain = 0.5 + 0.5 * np.sin((y + wob) / 3.1)
    grain = grain ** 3 * 0.35 + 0.15 * rng.random((h, w))
    img = np.array([178, 130, 82], float)[None, None, :] * (0.78 + 0.25 * (1 - grain))[..., None]
    for k in range(1, 4):                                  # plank seams
        img[int(h * k / 4) - 1:int(h * k / 4) + 1] *= 0.55
    return np.clip(img, 0, 255).astype(np.uint8)


def brick_tex(h=256, w=256, seed=2):
    """One tile = 2 bricks long, 8 rows high (maze walls and race lane walls)."""
    rng = np.random.default_rng(seed)
    img = np.empty((h, w, 3), float)
    img[:] = (185, 180, 170)                               # mortar
    rows, cols, m = 8, 2, 6
    bh, bw = h // rows, w // cols
    for r in range(rows):
        off = 0 if r % 2 == 0 else bw // 2
        for c in range(-1, cols + 1):
            x0 = c * bw + off
            col = np.array([150, 62, 45]) * rng.uniform(0.8, 1.15) + rng.uniform(-10, 10, 3)
            ys = slice(r * bh + m // 2, (r + 1) * bh - m // 2)
            xs = slice(max(0, x0 + m // 2), min(w, x0 + bw - m // 2))
            if xs.start < xs.stop:
                img[ys, xs] = col
    img += rng.normal(0, 7, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


def metal_tex(h=128, w=256, seed=3):
    rng = np.random.default_rng(seed)
    row = rng.normal(0, 1, (h, 1)) * 10 + rng.normal(0, 4, (h, w))
    return np.clip(np.array(METAL)[None, None, :] * 255 + row[..., None], 0, 255).astype(np.uint8)


def checker_tex(h=64, w=512, n=4):
    img = np.zeros((h, w, 3), np.uint8)
    s = h // n
    for r in range(n):
        for c in range(w // s):
            if (r + c) % 2 == 0:
                img[r * s:(r + 1) * s, c * s:(c + 1) * s] = 245
    return img


def sign_tex(text, board, letters, h=128, w=640):
    """A lettered plate, 5:1. Without opencv the plate is blank (the module still works)."""
    img = np.empty((h, w, 3), np.uint8)
    img[:] = board
    img[:6], img[-6:], img[:, :6], img[:, -6:] = letters, letters, letters, letters
    if cv2 is not None:
        font, th, scale = cv2.FONT_HERSHEY_DUPLEX, 4, 1.0
        (tw, tht), _ = cv2.getTextSize(text, font, scale, th)
        scale = min((w - 60) / tw, (h - 40) / tht)
        (tw, tht), _ = cv2.getTextSize(text, font, scale, th)
        cv2.putText(img, text, ((w - tw) // 2, (h + tht) // 2), font, scale,
                    tuple(int(c) for c in letters), th, cv2.LINE_AA)
    return img


# =============================================================================
# Builder: textures, materials, meshes and geoms on the twin's MjSpec
# =============================================================================
class Builder:
    """Thin wrapper around MjSpec. Every name a module adds starts with its own prefix
    (w_course_, w_maze_, w_race_), so two modules in one model never clash."""

    def __init__(self, spec, prefix):
        self.spec = spec
        self.prefix = prefix
        self.wb = spec.worldbody
        self.BOX = mujoco.mjtGeom.mjGEOM_BOX
        self.CYL = mujoco.mjtGeom.mjGEOM_CYLINDER
        self.MESH = mujoco.mjtGeom.mjGEOM_MESH

    def name(self, rest):
        return f"{self.prefix}{rest}"

    def tex(self, name, img):
        t = self.spec.add_texture(name=self.name(name), type=mujoco.mjtTexture.mjTEXTURE_2D,
                                  width=img.shape[1], height=img.shape[0], nchannel=3)
        t.data = img.tobytes()

    def mat(self, name, rgba=(1, 1, 1, 1), texture=None, repeat=(1, 1), uniform=False,
            specular=0.3, shininess=0.3, reflectance=0.0, emission=0.0):
        mt = self.spec.add_material(name=self.name(name), rgba=list(rgba), specular=specular,
                                    shininess=shininess, reflectance=reflectance, emission=emission)
        if texture:
            mt.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = self.name(texture)
            mt.texrepeat = list(repeat)
            mt.texuniform = uniform

    def mesh(self, name, uservert):
        self.spec.add_mesh(name=self.name(name), uservert=list(uservert))

    def body(self, name, pos, quat=(1, 0, 0, 0), gravcomp=0.0):
        b = self.wb.add_body(name=self.name(name), pos=list(pos), quat=list(quat))
        if gravcomp:
            b.gravcomp = gravcomp
        return b

    def joint(self, body, name, **kw):
        return body.add_joint(name=self.name(name), **kw)

    def geom(self, body, name, typ, size, pos, quat=(1, 0, 0, 0), material=None, solid=True,
             meshname=None, **kw):
        if meshname:
            kw["meshname"] = self.name(meshname)
        g = (body if body is not None else self.wb).add_geom(
            name=self.name(name), type=typ, size=list(size) + [0] * (3 - len(size)),
            pos=list(pos), quat=list(quat), **kw)
        if material:
            g.material = self.name(material)
        if not solid:
            g.contype, g.conaffinity = 0, 0
        return g

    def exclude(self, body_name):
        self.spec.add_exclude(bodyname1="world", bodyname2=self.name(body_name))


# =============================================================================
# Module: the base class of every world module
# =============================================================================
class Module:
    """One world (course, maze, race...). twin_world.py holds one instance per loaded module.

    A module file provides build(builder, robot) and a World subclass of this. Showing,
    hiding and solidity come from the geom name prefix and are handled here.
    """
    NAME = "?"
    COMPETE = False                 # takes part in the twin's timer / ranking
    ALWAYS_ON = False               # cannot be hidden (the race lanes)
    EXTRA_PREFIXES = ()             # further geom name prefixes that belong to this module

    def __init__(self, m, robot, collide=True):
        self.m = m
        self.robot = robot
        self.collide = collide
        self.prefix = f"w_{self.NAME}_"
        self.geoms = []
        self.rgba0 = m.geom_rgba.copy()
        self.solid0 = np.zeros(m.ngeom, bool)
        self.block = np.zeros(m.ngeom, bool)              # blocking geoms, for bump_stop
        heads = (self.prefix,) + tuple(self.EXTRA_PREFIXES)
        for g in range(m.ngeom):
            nm = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
            if nm.startswith(heads):
                self.geoms.append(g)
                self.solid0[g] = m.geom_contype[g] != 0 or m.geom_conaffinity[g] != 0
                self.block[g] = self.solid0[g] and not nm.endswith("_walk")
        self.visible = False

    # ---- visibility ----
    def set_geoms(self, geoms, on):
        g = np.array(list(geoms), int)
        if g.size == 0:
            return
        self.m.geom_rgba[g, 3] = np.where(on, self.rgba0[g, 3], 0.0)
        solid = on & self.solid0[g] & self.collide
        self.m.geom_contype[g] = solid.astype(int)
        self.m.geom_conaffinity[g] = solid.astype(int)

    def show(self, d=None):
        self.set_geoms(self.geoms, True)
        self.visible = True
        return f"world: {self.NAME} shown"

    def hide(self):
        self.set_geoms(self.geoms, False)
        self.visible = False

    # ---- the rest is optional ----
    def reset(self, d):
        pass

    def before_step(self, d):
        pass

    def update(self, d, heading):
        return []

    def label(self):
        return self.NAME

    def ranked(self):
        """False = this finish is saved but gets no rank (e.g. a maze run with the hint on)."""
        return True

    def timer(self, d, heading, running):
        """None, "start" or "finish". Only called while the module is shown and COMPETE."""
        return None

    def handle(self, topic, data, d):
        pass

    def bump_stop(self, d, v, robot_geoms):
        """Remove the part of the walking velocity v (world xy) that pushes into a blocking geom."""
        hit = False
        for i in range(d.ncon):
            c = d.contact[i]
            g1, g2 = c.geom1, c.geom2
            if self.block[g1] and robot_geoms[g2]:
                n = np.array(c.frame[:2])                 # normal points from geom1 to geom2
            elif self.block[g2] and robot_geoms[g1]:
                n = -np.array(c.frame[:2])
            else:
                continue
            nn = np.linalg.norm(n)
            if nn < 0.3:                                  # mostly vertical (standing on it): ignore
                continue
            n /= nn
            into = v @ n
            if into < 0:
                v = v - into * n
                hit = True
        return v, hit


# =============================================================================
# Competition: timer, ranking CSV, confetti
# =============================================================================
def fmt_time(secs):
    m, s = divmod(max(0.0, float(secs)), 60)
    return f"{int(m)}:{s:04.1f}"


def read_ranking(path=None):
    """Rows from the ranking CSV (rows edited or deleted by hand are kept; bad rows skipped)."""
    rows = []
    try:
        with open(path or _RANK_PATH, newline="") as fh:
            for r in csv.DictReader(fh):
                try:
                    rows.append({"world": r["world"].strip(), "name": r["name"].strip(),
                                 "seconds": float(r["seconds"]),
                                 "date_time": (r.get("date_time") or "").strip(),
                                 "hint": (r.get("hint") or "no").strip().lower() or "no"})
                except (KeyError, ValueError, AttributeError):
                    continue
    except FileNotFoundError:
        pass
    return rows


def add_confetti(spec, pieces=CONFETTI_PIECES):
    """Visual-only flakes named w_fx_confetti*, parked below the floor until a finish."""
    cols = [ORANGE, PURPLE, EXIT_GREEN, (0.95, 0.85, 0.15), (0.2, 0.55, 0.95), (0.95, 0.3, 0.55)]
    for k in range(pieces):
        g = spec.worldbody.add_geom(name=f"w_fx_confetti{k}", type=mujoco.mjtGeom.mjGEOM_BOX,
                                    size=[0.045, 0.028, 0.002], pos=[0, 0, -1],
                                    rgba=[*cols[k % len(cols)], 0])
        g.contype, g.conaffinity = 0, 0


class Competition:
    """The twin's timer and ranking, shared by every module that takes part."""

    def __init__(self, m, on=True, confetti=True, rank_path=None):
        self.m = m
        self.on = on
        self.path = rank_path or _RANK_PATH
        self.player = DEFAULT_PLAYER
        self.race = None                                  # dict(world, t0, hint) while running
        self.last = None                                  # dict(world, time_s, rank, top, until)
        self.fx = None
        self.confetti = []
        if on and confetti and CONFETTI:
            for k in range(CONFETTI_PIECES):
                try:
                    self.confetti.append(m.geom(f"w_fx_confetti{k}").id)
                except (KeyError, ValueError):
                    break

    def set_player(self, name):
        name = " ".join(str(name).replace(",", " ").split())[:20]
        self.player = name or DEFAULT_PLAYER
        return f"player: {self.player}"

    def cancel(self):
        self.race = None

    def start(self, world, t):
        self.race = {"world": world, "t0": t, "hint": False}
        self.last = None
        return f"{world}: GO! ({self.player})"

    def mark_hint(self):
        if self.race:
            self.race["hint"] = True

    def finish(self, world, t, hint_ranked=True):
        """Stop the clock, save, remember for the screen. Returns (note, seconds).
        hint_ranked False: runs with the way-out hint are saved (hint = yes) but get no rank."""
        secs = t - self.race["t0"]
        hint = self.race["hint"]
        self.race = None
        rank, top, best = self.save_result(world, secs, hint, hint_ranked)
        self.last = {"world": world, "time_s": secs, "rank": rank, "top": top,
                     "until": t + RANKING_SHOW_S}
        return (f"{world} finished by {self.player} in {fmt_time(secs)} "
                f"(rank {rank}, best {fmt_time(best) if best is not None else '-'})"
                + (" with way-out hint" if hint else "")), secs

    def save_result(self, world, secs, hint=False, hint_ranked=True):
        """Append to the ranking CSV, re-sort (per world, fastest first), rewrite.
        Returns rank, top rows, best. hint_ranked False: every hint = yes row gets rank "-"
        (also rows saved earlier), like twin_world v1.4.0 with MAZE_HINT_RANKED False."""
        rows = read_ranking(self.path)
        now = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        mine = {"world": world, "name": self.player, "seconds": round(secs, 2), "date_time": now,
                "hint": "yes" if hint else "no"}
        rows.append(mine)
        rows.sort(key=lambda r: (r["world"], r["seconds"]))
        out, rank, n = [], "-", {}
        for r in rows:
            if r["hint"] == "yes" and not hint_ranked:
                r["rank"] = "-"
            else:
                n[r["world"]] = n.get(r["world"], 0) + 1
                r["rank"] = n[r["world"]]
            if r is mine:
                rank = r["rank"]
            out.append(r)
        try:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            with open(self.path, "w", newline="") as fh:
                w = csv.writer(fh)
                w.writerow(RANK_COLS)
                for r in out:
                    w.writerow([r["rank"], r["world"], r["name"], fmt_time(r["seconds"]),
                                f"{r['seconds']:.2f}", r["date_time"], r["hint"]])
        except OSError as e:
            print(f"[twin] ranking not saved: {e}", flush=True)
        top = [r for r in out if r["world"] == world and r["rank"] != "-"][:RANKING_TOP_N]
        best = top[0]["seconds"] if top else None
        if mine not in top:
            top.append(mine)
        return rank, [(r["rank"], r["name"] + (" (hint)" if r["hint"] == "yes" else ""),
                       r["seconds"], r is mine) for r in top], best

    def status(self, t, world=None):
        """Short dict for the overlays, the panel and rt/twin/timer."""
        if not self.on:
            return {"on": False}
        st = {"on": True, "player": self.player, "world": world,
              "state": "running" if self.race else "idle",
              "time_s": t - self.race["t0"] if self.race else None}
        if self.last and t < self.last["until"]:
            st.update(state="finished", time_s=self.last["time_s"], rank=self.last["rank"],
                      ranking=[{"rank": a, "name": b, "seconds": c, "you": e}
                               for a, b, c, e in self.last["top"]])
        return st

    # ---- confetti ----
    def start_confetti(self, d):
        if not self.confetti:
            return
        rng = np.random.default_rng()
        n = len(self.confetti)
        c = d.qpos[0:3].copy()
        pos = c + np.column_stack([rng.normal(0, 0.15, n), rng.normal(0, 0.15, n),
                                   0.4 + rng.random(n) * 0.3])
        ang = rng.uniform(0, 2 * math.pi, n)
        sp = rng.uniform(0.6, 1.8, n)
        vel = np.column_stack([np.cos(ang) * sp, np.sin(ang) * sp, rng.uniform(1.8, 3.2, n)])
        self.fx = {"t0": d.time, "t": d.time, "pos": pos, "vel": vel,
                   "spin": rng.uniform(-12, 12, (n, 3))}
        self.m.geom_rgba[self.confetti, 3] = 1.0

    def step_confetti(self, d):
        fx = self.fx
        if fx is None:
            return
        dt = d.time - fx["t"]
        fx["t"] = d.time
        if d.time - fx["t0"] > CONFETTI_S or dt < 0:
            self.m.geom_rgba[self.confetti, 3] = 0.0
            self.m.geom_pos[self.confetti] = (0, 0, -1)
            self.fx = None
            return
        v = fx["vel"]
        v[:, 2] -= 9.81 * dt * 0.35                       # paper: falls slowly
        v *= max(0.0, 1 - 1.5 * dt)                       # air drag
        v[:, 2] = np.maximum(v[:, 2], -0.6)
        fx["pos"] += v * dt
        fx["pos"][:, 2] = np.maximum(fx["pos"][:, 2], 0.003)
        self.m.geom_pos[self.confetti] = fx["pos"]
        a = (d.time - fx["t0"]) * fx["spin"]
        for k, g in enumerate(self.confetti):
            q = np.zeros(4)
            mujoco.mju_euler2Quat(q, a[k], "xyz")
            self.m.geom_quat[g] = q


# =============================================================================
# Doorway with a lettered sign (course and maze start behind one)
# =============================================================================
def add_doorway(b, x, opening, height, post, text, board_rgb, letter_rgb):
    """Two posts, a lintel and a double sign plate (reads right from both sides)."""
    b.tex("sign", sign_tex(text, board_rgb, letter_rgb))
    b.tex("sign_front", sign_tex(text, board_rgb, letter_rgb)[:, ::-1].copy())
    b.mat("sign", texture="sign", specular=0.1, emission=0.15)
    b.mat("sign_front", texture="sign_front", specular=0.1, emission=0.15)
    b.mat("door_white", (0.93, 0.93, 0.93, 1), specular=0.3)
    for k, side in enumerate((-1, 1)):
        b.geom(None, f"door_post{k}", b.BOX, (post, post, height / 2),
               (x, side * (opening / 2 + post), height / 2), material="door_white")
    b.geom(None, "door_top", b.BOX, (post, opening / 2 + 2 * post, post),
           (x, 0, height + post), material="door_white")
    sw = opening / 2 + 2 * post                       # as wide as the doorway frame
    sh = sw / 5                                       # keeps the 5:1 lettering undistorted
    for k, (dx, mname) in enumerate(((-0.008, "sign_front"), (0.008, "sign"))):
        b.geom(None, f"door_sign{k}", b.BOX, (0.007, sw, sh), (x + dx, 0, height + 2 * post + sh),
               material=mname)
