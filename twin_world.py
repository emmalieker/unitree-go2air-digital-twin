"""
twin_world.py - Loads the twin's world modules and switches between them.

What it does
  Picks the world modules the twin builds (WORLD_MODULES) and gives go2_twin.py one
  object that stands for all of them: show one, hide the rest, reset, step, time a run.
  Each world lives in its own file under twin_modules/, so a lean twin loads only what
  it needs and another robot's twin (e.g. a Unitree R1 humanoid) can use the same worlds:
    course  an obstacle loop (cones, seesaw, ramp/beam, turning tube) behind a doorway
    maze    a brick maze with a way-out hint, behind a doorway
    race    two straight obstacle lanes side by side with a ghost robot (Quest race)
  Only one module is shown at a time; the others are invisible and not solid. All the
  modules named in WORLD_MODULES are built into the model at start: MuJoCo compiles the
  model once, so a module that is not listed is never built and costs nothing, while
  switching between the listed ones is instant.
  Competition (COMPETITION True): the timer starts and stops where the shown module says
  (course: in and out through the doorway, having gone round; maze: at the exit pillar).
  Each finish goes to data/rankings.csv with the player's name, sorted per world; the top
  rows are shown on screen with confetti. The race module does its own timing.

Inputs   : the twin's MjSpec (build), MjModel/MjData (World); rt/twin/* messages (handle).
Outputs  : geoms w_<module>_* ; World.show/toggle/cycle/reset/before_step/update/status/
           set_player/label/bump_stop/handle/toggle_hint - what go2_twin.py calls.
Requires : mujoco >= 3.2, numpy; opencv-python for the sign lettering (optional).

v2.0.0: the single twin_world.py (course + maze) was split into twin_modules/{common,
  course, maze, race}.py and this loader. Master values for a world now live in its own
  module file. The race lanes, previously the race repo's race_world.py, are a module too,
  so the normal twin can switch to them with the same key.

Author: Emma L. D. Lieker, 2026-12-07, Version 2.0.0
"""
import importlib
import os

# =============================================================================
# MASTER VALUES - edit these; everything below is derived from them.
# =============================================================================
WORLD_MODULES    = ("course", "maze", "race")   # the worlds this twin builds, in cycling order
                                                # (drop one for a leaner twin; () = no world at all;
                                                #  environment GO2_TWIN_MODULES="race" overrides it)
COLLIDE          = True                     # shown modules are solid (the robot bumps, cannot walk through)
ROBOT            = None                     # None = the Go2 (environment GO2_TWIN_ROBOT, see twin_modules/common.ROBOTS)
COMPETITION      = True                     # timer, player name, ranking file, ranking on screen, confetti

# =============================================================================
# Derived
# =============================================================================
from twin_modules import common as _C        # noqa: E402  (master values first)

fmt_time = _C.fmt_time
DEFAULT_PLAYER = _C.DEFAULT_PLAYER
read_ranking = _C.read_ranking

_env = os.environ.get("GO2_TWIN_MODULES")
if _env is not None:                         # e.g. the race repo: only the race lanes
    WORLD_MODULES = tuple(n for n in _env.replace(" ", "").split(",") if n)

_MODS = {}                                   # name -> module file
for _name in WORLD_MODULES:
    _MODS[_name] = importlib.import_module(f"twin_modules.{_name}")
MODULES = tuple(_MODS)                       # the names, in cycling order
_ROBOT = _C.robot_info(ROBOT)


def build(spec, robot=None):
    """Build every loaded module into the model (called by go2_twin.build_model)."""
    info = _C.robot_info(robot) if robot else _ROBOT
    for name in MODULES:
        _MODS[name].build(spec, info)
    if COMPETITION:
        _C.add_confetti(spec)


class World:
    """One object standing for all the loaded modules; this is what go2_twin.py talks to."""

    def __init__(self, m, robot_geoms):
        self.m = m
        self.robot_mask = _C.np.zeros(m.ngeom, bool)
        self.robot_mask[list(robot_geoms)] = True
        self.mods = {name: _MODS[name].World(m, _ROBOT, COLLIDE) for name in MODULES}
        self.comp = _C.Competition(m, on=COMPETITION)
        self.shown = None
        for mod in self.mods.values():
            mod.hide()
        for name, mod in self.mods.items():   # a module that cannot be hidden is shown at once
            if mod.ALWAYS_ON:
                self.show(name)
                break

    # ---------------- switching ----------------
    @property
    def current(self):
        return self.mods.get(self.shown)

    @property
    def player(self):
        return self.comp.player

    def show(self, mod, d=None):
        """Show one module (None = none); the others are hidden. Returns a short note."""
        if mod is not None and mod not in self.mods:
            return f"world: {mod} is not loaded (WORLD_MODULES = {', '.join(MODULES) or 'none'})"
        for name, m_ in self.mods.items():
            if name != mod:
                m_.hide()
        self.shown = mod
        self.comp.cancel()
        if mod is None:
            return "world: nothing shown"
        note = self.mods[mod].show(d)
        if d is not None:
            self.reset(d)
        return note

    def toggle(self, mod, d=None):
        return self.show(None if self.shown == mod else mod, d)

    def cycle(self, d=None):
        order = [None, *MODULES]
        return self.show(order[(order.index(self.shown) + 1) % len(order)], d)

    def reset(self, d):
        """Back to the start: a running time is cancelled, the shown module resets its parts."""
        self.comp.cancel()
        for mod in self.mods.values():
            mod.reset(d)

    def before_step(self, d):
        if self.current:
            self.current.before_step(d)

    # ---------------- run time ----------------
    def label(self):
        return self.current.label() if self.current else str(self.shown)

    def set_player(self, name):
        return self.comp.set_player(name)

    def update(self, d, heading):
        """Call often (e.g. 50 Hz). Runs the timer and the confetti. Returns notes (strings)."""
        notes = []
        mod = self.current
        if mod:
            notes += mod.update(d, heading)
        if not COMPETITION:
            return notes
        self.comp.step_confetti(d)
        if mod is None or not mod.COMPETE:
            return notes
        if getattr(mod, "hint_used", lambda: False)():
            self.comp.mark_hint()
        ev = mod.timer(d, heading, self.comp.race is not None)
        if ev == "start":
            notes.append(self.comp.start(mod.label(), d.time))
        elif ev == "finish" and self.comp.race is not None:
            note, _ = self.comp.finish(mod.label(), d.time, mod.ranked())
            notes.append(note)
            self.comp.start_confetti(d)
        return notes

    def status(self, t):
        """Short dict for the overlays, the panel and rt/twin/timer."""
        return self.comp.status(t, self.label() if self.shown else None)

    def handle(self, topic, data, d):
        """rt/twin/<topic> messages a module answers itself (e.g. the race ghost)."""
        for mod in self.mods.values():
            mod.handle(topic, data, d)

    def bump_stop(self, d, v):
        """Walking: remove the part of the velocity v (world xy) that pushes into an obstacle."""
        if self.current is None:
            return v, False
        return self.current.bump_stop(d, v, self.robot_mask)

    # ---------------- maze way-out hint ----------------
    @property
    def hint_on(self):
        mod = self.mods.get("maze")
        return bool(mod and mod.hint_on)

    def toggle_hint(self, on=None):
        mod = self.mods.get("maze")
        if mod is None:
            return "this twin has no maze"
        return mod.toggle_hint(on)
