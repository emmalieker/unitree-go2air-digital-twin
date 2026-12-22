# Unitree Go2 Air digital twin (MuJoCo)

A simulated Go2 Air that your existing scripts (action menu / keyboard, gestures, voice,
follow-ball) **connect to just as they connect to the real dog**, without any changes to
the scripts. The twin runs the Google DeepMind [MuJoCo Menagerie Go2 model](https://github.com/google-deepmind/mujoco_menagerie/tree/main/unitree_go2)
(pinned at commit `79a68d4`, original files untouched) in full physics.

## Install from GitHub

The Menagerie Go2 model is not stored in this repo (the Go2 model is Unitree's, BSD-3-Clause; see its own LICENSE): clone it into the twin folder at the pinned commit.
```bash
git clone https://github.com/emmalieker/unitree-go2air-digital-twin
cd unitree-go2air-digital-twin
git clone https://github.com/google-deepmind/mujoco_menagerie
git -C mujoco_menagerie checkout 79a68d43c43bf2a2b281495be4c0fe7759506db2
```
Python 3.13 is recommended (3.12 to 3.14 have wheels for every package on macOS, Windows and Linux). Packages: `pip install -r requirements.txt` (pinned versions the twin was tested with).
`data/actions/` holds the real-dog recordings the twin replays; your own twin logs (`data/recordings/`) are not versioned.

## Quick start (Windows)

Prepared, **not yet tested on Windows**. Install Python 3.13 (python.org) and Git for Windows, then in the folder that holds the repos (`Robotics\`):
```bat
py -3.13 -m venv .venv
.venv\Scripts\python -m pip install -r unitree-go2air-digital-twin\requirements.txt
cd unitree-go2air-digital-twin
..\.venv\Scripts\python go2_twin.py
```
Windows needs no `mjpython`: plain Python opens the MuJoCo viewer. `..\.venv\Scripts\python run_with_twin.py ..\unitree-go2air-control-keyboard\go2_keyboard.py` runs a script against the twin (it starts the twin in its own minimised window if none is running). Every control repo has its own `run_with_twin.py` too.

## Quick start (macOS)

Terminal 1, the twin:
```bash
cd ~/Projects/Robotics/unitree-go2air-digital-twin
~/.venvs/go2/bin/mjpython go2_twin.py   # viewer opens; dog boots lying down
```
One venv for the twin and all Go2 scripts, `~/.venvs/go2` (set up once:
`python3.14 -m venv ~/.venvs/go2`, then
`~/.venvs/go2/bin/python -m pip install mujoco numpy opencv-python unitree_webrtc_connect aiohttp mediapipe vosk sounddevice`).

`run_with_twin.py` (here and in every control repo) starts this twin by itself when none is running and leaves it open afterwards, so Terminal 1 is optional. Close the viewer window to stop it. `TWIN_AUTOSTART=0` turns the auto-start off.

Terminal 2, any of your scripts, in the environment you normally run them in:
```bash
cd ~/Projects/Robotics/unitree-go2air-digital-twin
~/.venvs/go2/bin/python run_with_twin.py ../unitree-go2air-control-keyboard/go2_keyboard.py
```
Same for `../unitree-go2air-control-gestures/go2_gesture.py`, `../unitree-go2air-control-voice/go2_voice.py`
and `../unitree-go2air-control-follow-ball/go2_follow_ball.py`. Start it with the Python that has your
scripts' packages (OpenCV, MediaPipe, Vosk); the script runs with that same Python, the twin with its `mjpython` (macOS) or plain `python` (Windows).
`run_with_twin.py` puts `twin_shim/` first on `PYTHONPATH`, so `import unitree_webrtc_connect`
loads the twin stand-in instead of the real library. Without the launcher, the scripts talk
to the real dog as before. The script's terminal prints `[twin shim] ... DIGITAL TWIN` so you
always know which one you are driving.

Twin terminal keys (type, then Enter): `1` stand up, `2` sit, `0` damping (soft e-stop), `r` or `x` reset to start, `b` ball 1.5 m in front of the dog, `,` course, `.` maze, `;` race track, `s` status, `q` quit. Like the real dog, the twin boots lying down and stands up by itself after 2 s (`BOOT_STAND_UP`, `BOOT_DELAY_S`).
**Control panel:** open <http://127.0.0.1:8766> in your browser while the twin runs. One button per
action (stand up, sit, lie down, lock posture, e-stop, shake hands, greet, love, stretch, content, scrape, wiggle,
dance, pounce, jump, ball, course, maze, race, reset), a hold-to-walk pad (arrows walk/strafe, ↺ ↻ turn, release = stop;
keyboard W A S D, Q E, Space = stop) with speed sliders, and a live status box. It only ever talks to the twin.
**Ball keys** (panel tab active): hold the arrow keys to move the ball across the room (↑ = away from the start,
← = left of the start, two arrows = diagonal) at `BALL_KEY_SPEED_MS` (0.6 m/s); Page Up / Page Down (Mac: fn + ↑ / ↓)
move it up / down at `BALL_KEY_SPEED_Z_MS` (0.4 m/s), up to `BALL_MAX_HEIGHT_M`; a quick tap moves it `BALL_KEY_STEP_M`
(10 cm). The ball stays where you leave it, even in the air (`BALL_KEY_HOLD`), so with the follow-ball script you can lead
the twin through the course. Mouse drag, key `b` or the ball pad hand it back to physics.

**World modules** (`twin_modules/`, hidden at start, only one shown at a time). `WORLD_MODULES` at the top of
`twin_world.py` says which ones this twin builds: `("course", "maze", "race")` by default. Drop a name for a
leaner twin (the model is compiled once, so a world that is not listed costs nothing), or set the environment
variable `GO2_TWIN_MODULES` for one run. Every module uses the same interface and a robot description
(`twin_modules/common.ROBOTS`), so another robot's twin, e.g. a Unitree R1 humanoid, can use the same worlds.
The course and the maze start at a labelled doorway 4 m in front of the dog's start position.
- **Obstacle course** (key `,`): a 4 m radius loop that starts and ends at the doorway (turn right after it).
  Traffic-cone slalom, then a seesaw (wooden board on a metal frame that tips under the dog), a ramp up to a
  0.40 m wide balance beam and down again, and a turning tube with a purple and orange spiral.
- **Race track** (key `;`): the oval obstacle track of the Quest race
  (`unitree-go2air-race-metaquest3`), turning left: START line, slalom, seesaw, curve with a 3-wall chicane, split beam (one ramp up,
  two beams with a gap, two ramps down), turning tube, FINISH line, curve. `LAPS` for multi-lap races,
  `TRACK` "straight" for the old straight layout. A see-through ghost dog on the same track (fades when close)
  is moved by the race script (topic `rt/twin/ghost`). `GO2_RACE_LANE` (1 or 2) picks the ghost's colour. The race script does its own timing, so this world is not ranked here.
- **Maze** (key `.`): 15 × 15 m, brick walls 0.6 m high (higher than the dog's camera), one path from the
  doorway (straight ahead of the dog) to the exit in the same front wall, 4 m to the dog's right, marked by a flat green
  floor arrow with "Exit" inside, pointing out (`EXIT_SIDE`, `DOOR_OFFSET_CELLS`, `EXIT_TEXT`, `EXIT_ARROW_M`). `MAZE_SEED = None` makes a new maze every time it is shown. Every layout
  has a way out of exactly `PATH_CELLS` cells (default: a third of all cells, 75) with about the same number of turns
  and branch points (`MATCH_DIFFICULTY`, `TURN_SHARE`, `BRANCH_SHARE`, ±`TURN_TOL`/`BRANCH_TOL`), so times compare.
  **Way-out hint** (off at start, `MAZE_HINT_ON_START`): terminal key `h`, viewer key Return, panel button,
  `rt/twin/cmd {"cmd": "hint"}` or Quest Y hold. Small floor arrows show the shortest way out from the dog's cell,
  plus arrows in the open cells around the dog (`MAZE_HINT_NEAR_CELLS`), each pointing along its own way out, so
  an arrow pointing at the dog means "turn around". Maze times with the hint are saved with `hint = yes`
  (`MAZE_HINT_RANKED = True` ranks them normally; `False` keeps them unranked).

Keys in the twin terminal (then Enter): `,` course on/off, `.` maze on/off, `;` race track on/off, `x` (or `r`)
reset the dog to the start. In the viewer window `.` cycles none and each loaded world in turn (`,`, `/` and
letters are the viewer's own keys). The panel has the same buttons. Scripts can send the topic `rt/twin/cmd`
with `{"cmd": "reset" | "course" | "maze" | "race" | "none" | "cycle" | "hint"}` (for example a controller
button that resets the twin).
Shown obstacles are solid: when the dog's body or legs touch a wall, cone, post or the tube's rim, the walk
stops in that direction. Ramps, the beam, the seesaw board and the tube floor are walkable. Hidden modules are
invisible and not solid. Layout, sizes and colours are master values at the top of each module file
(`twin_modules/course.py`, `maze.py`, `race.py`); what they share is in `twin_modules/common.py`.
**Competition** (`COMPETITION = True` in `twin_world.py`): the twin asks for a player name or initials at start
(change it later with `n NAME` in the terminal or the panel's name field). A timer starts when the dog walks in
through the doorway and stops when it comes back out (course) or walks out through the exit (maze). The time is shown
in the viewer, on the panel, in the dog and chase camera images (`COMPETITION_ON_VIDEO`) and on the topic
`rt/twin/timer`. After a finish the top 5 for that world is shown for 12 s, with confetti. Every finish is saved to
`data/rankings.csv` (rank, world, name, time, seconds, date_time, hint), sorted from fastest to slowest per world. Each maze
size and path length ranks separately. It's a plain CSV: delete or edit rows by hand, and the rank column is rebuilt at the next finish.
A reset cancels a running time.

Stairs are left out on purpose: the twin's walk is a scripted flat-ground trot, so stair-climbing could not be
shown accurately. On ramps and the seesaw the body tilts with the ground (`TERRAIN_TILT`), but the steps are
still the flat-ground ones, so treat those as approximate.

![World modules: obstacle course and maze, overview and the dog's camera view](docs/world_modules.png)

Viewer window keys: `7` stand up, `8` sit, `9` damping (e-stop), `6` ball. Keys `0`-`5` belong to the
viewer itself (they hide/show shape groups; `2` hides the dog's normal look). The dog's mode, action,
height and heading are written in the top-left corner of the view.
In the viewer, double-click a body and **Ctrl + right-drag** it. The **ball follows the mouse directly**
(`BALL_DRAG_DIRECT`); the dog is pushed by MuJoCo's spring. The ball never goes higher than
`BALL_MAX_HEIGHT_M` (1.8 m), faster than `BALL_MAX_SPEED_MS` (3 m/s) or farther than `BALL_AREA_M` (5 m) from the dog.
**Ball pad** on the control panel: ▲▼◀▶ move the ball one step (`BALL_STEP_M`, 0.25 m; left/right as the dog sees it),
● puts it 1.5 m in front, ⟳ rolls it around the dog, ⇱ rolls it away (`BALL_ROLL_SPEED_MS`, 0.3 m/s), ■ stops it.

## What the twin understands

| Your scripts send | Twin does |
|---|---|
| Remote combos on `rt/wirelesscontroller` (controller card) | L2+B damping (legs go limp), L2+X stand up / recover from fall, R1+B sit, L2+A lock posture, R2+B shake hands, L1+A greet, R2+Y love, R2+A stretch, L1+B dance, R1+X pounce, R1+A jump, Start unlocks walking with the sticks, L2+Select headlight |
| Sport API on `rt/api/sport/request` | Damp, BalanceStand, StopMove, StandUp, StandDown, RecoveryStand, Euler (body tilt), Move (walk/turn), Sit, RiseSit, BodyHeight, Hello, Stretch, Content, Dance1/2, Scrape, FrontJump, FrontPounce, WiggleHips, FingerHeart |
| `rt/api/vui/request` | LED colour + flashing (sphere on the head), brightness (head light) |
| Subscriptions | `rt/lf/sportmodestate` (mode, body height, position, velocity, IMU rpy/quaternion/gyro/accel, foot force) and `rt/lf/lowstate` (12 motors in Unitree order FR, FL, RR, RL) at 20 Hz |
| Video | Front camera rendered at 1280x720, 15 fps; tennis ball in the scene for follow-ball |

Anything else is logged in the twin terminal as "not simulated" and ignored.

### What the actions look like

Rendered in a MuJoCo digital twin of the Go2 from joint motions recorded on a real Go2 Air.

<table>
<tr><td align="center"><img src="docs/actions/damping.gif" height="120" alt="Damping (soft e-stop)"><br><code>L2+B</code> Damping (soft e-stop)</td><td align="center"><img src="docs/actions/stand_up.gif" height="120" alt="Stand up / reset"><br><code>L2+X</code> Stand up / reset</td><td align="center"><img src="docs/actions/sit_down.gif" height="120" alt="Sit Down"><br><code>R1+B</code> Sit Down</td><td align="center"><img src="docs/actions/stretch.gif" height="120" alt="Stretch"><br><code>R2+A</code> Stretch</td></tr>
<tr><td align="center"><img src="docs/actions/shake_hands.gif" height="120" alt="Shake Hands"><br><code>R2+B</code> Shake Hands</td><td align="center"><img src="docs/actions/greet.gif" height="120" alt="Greet"><br><code>L1+A</code> Greet</td><td align="center"><img src="docs/actions/love.gif" height="120" alt="Love"><br><code>R2+Y</code> Love</td><td align="center"><img src="docs/actions/reset_from_sit.gif" height="120" alt="Reset from sitting"><br><code>L2+X</code> Reset from sitting</td></tr>
<tr><td align="center"><img src="docs/actions/pounce.gif" height="120" alt="Pounce"><br><code>R1+X</code> Pounce</td><td align="center"><img src="docs/actions/jump_forward.gif" height="120" alt="Jump Forward"><br><code>R1+A</code> Jump Forward</td><td align="center"><img src="docs/actions/dance.gif" height="120" alt="Dance"><br><code>L1+B</code> Dance</td></tr>
<tr><td align="center"><img src="docs/actions/wiggle_hips.gif" height="120" alt="Wiggle hips"><br><code>API 1033</code> Wiggle hips</td><td align="center"><img src="docs/actions/scrape.gif" height="120" alt="Scrape"><br><code>API 1029</code> Scrape</td><td align="center"><img src="docs/actions/roll_over.gif" height="120" alt="Roll over"><br><code>API 1021</code> Roll over</td><td align="center"><img src="docs/actions/front_flip.gif" height="120" alt="Front flip"><br><code>API 1030</code> Front flip</td></tr>
</table>

## How realistic it is

- **Physics:** body, legs, contacts, falls and pushes are real MuJoCo physics. Joints are held
  by PD control with Unitree's own stand gains (kp 50, kd 3.5, from
  [unitree_mujoco stand_go2.py](https://github.com/unitreerobotics/unitree_mujoco/blob/main/example/python/stand_go2.py)),
  plus weight-carrying feed-forward torques.
- **Tricks recorded on your dog are replayed from the recordings** (`data/actions/`, made with
  `go2_record_actions.py`; mapping in `REAL_MAP`, take in `REAL_TRIAL`): sit, shake hands, greet, love,
  stretch, lock posture (L2+A), dance, jump, pounce, and standing up. Joint angles come from the dog's
  20 Hz foot positions (they match the dog's own joint readings to 0.1° RMS), and the trunk follows the
  recorded height and tilt through a body assist, while contacts stay physical. In the twin's own test
  the joints follow the recording within about 4 to 5° on average. Content, scrape, wiggle and lie down
  (Sport API StandDown) are still hand-made. Re-record an action and the twin picks it up at the next start.
- **Walking is a stand-in.** Unitree's walking controller is closed source. The legs trot with
  a scripted gait while the body's horizontal speed and turn rate are enforced to follow the
  command (time constant 0.15 s). Tested: Move 0.5 m/s for 4 s gives 1.93 m, turning 0.8 rad/s
  for 4 s gives 178°. Height, roll and pitch remain physical. Foot slip is not realistic.
- **Camera** is a 78° pinhole camera (the real one is wide-angle), so the ground is only
  visible from about 0.7 m in front of the dog.
- **Not simulated:** dog microphone (use your laptop mic), LiDAR, obstacle avoidance, flips,
  handstand, sounds, buzzer, speed levels and gait modes.
- **Get-up after a fall** rights the body kinematically (a shortcut), then stands up.
- **Rates and noise** (20 Hz state, IMU noise) are estimates; measure them on the real dog to calibrate.

## Files

| File | Purpose |
|---|---|
| `go2_twin.py` | The twin: physics, stand-in controller, camera, local server. All settings in its master-value header. |
| `twin_world.py` | Loads the world modules (`WORLD_MODULES`) and switches between them. |
| `twin_modules/common.py` | What the worlds share: textures, doorways, timer and ranking, confetti, bump-stop, robot descriptions. |
| `twin_modules/course.py` | The obstacle loop. Layout, sizes and colours in its master-value header. |
| `twin_modules/maze.py` | The brick maze and the way-out hint. |
| `twin_modules/race.py` | The two straight race lanes and the ghost robot (also used by the Quest race repo). |
| `twin_shim/unitree_webrtc_connect/` | Stand-in for the real library (same names and calls your scripts use). |
| `run_with_twin.py` | Runs a script against the twin, starting the twin if none is running (macOS, Windows, Linux). |
| `run_with_twin.sh` / `.bat`, `twin_autostart.sh` / `.bat` | Older shell launchers, kept for now. |
| `data/actions/` | Real-dog action recordings the twin replays. |
| `go2_inspect_model.py` | Writes joints, actuators, masses, inertias, sensors and collision geometry to `data/results/model_inspection/`. |
| `data/recordings/` | Twin log CSV per run (100 Hz pose, mode, commands, events). |

## Acknowledgements

Thanks to ARAYA Inc., Tokyo, Japan, for letting me use their Unitree Go2 Air to develop and test these scripts.

## Safety

The twin is for testing logic. Behaviour on the real dog can differ. Keep the independent
e-stop (key 0 = Damping) and test only in a clear, safe area.

Author: Emma L. D. Lieker, 2026-12-05, Version 1.6.0
