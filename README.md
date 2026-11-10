# nova2-davinci-scots

SCOTS-driven collaborative motion for two Dobot Nova 2 arms carrying da Vinci-style instruments
(right: knife, left: gripper): the two instrument tips move autonomously and together under controllers
synthesized with SCOTS / pFaces, with a supervisor and runtime monitors as the safety layer.

**Status:** Block 1 (instrument kinematics from the PDF), Block 2 (simulation scene and viewer) and Block 3
(simulation of task a, the side swap, through the safety runtime and the fake Nova 2 controllers) are built and
tested. Nothing commands a robot:
dry run is the default, and the real-robot path (later blocks) refuses to run without `--hardware` and a
typed confirmation. Private repository; the upstream projects below are private and unlicensed.

## Sources and credits

| source | author | what we use | link |
|---|---|---|---|
| dual_franka_bridge_latest | Malak Mansour | the SCOTS/pFaces -> Franka pipeline: synthesize, plan offline, retime, validate, replay both arms on one clock | https://github.com/Malak-Mansour/dual_franka_bridge_latest |
| nova2-dual-arm-teleop | Omar Abdelshafi Mohamed | Nova 2 + instrument stack (robot I/O, instrument CAN drive, manual control) | https://github.com/omar8ahmed9/nova2-dual-arm-teleop |
| nova2-dual-arm-teleop (fork, branch `in_progress`) | giakhuyendihoc | kinematics/IK, ServoJ streaming, fake robot, calibration tools, `instrument_state.py` (measured instrument joints), force sensor, head interlock, pedal watchdog | https://github.com/giakhuyendihoc/nova2-dual-arm-teleop/tree/in_progress |
| Forward Kinematics of the Dual-Arm Surgical Instruments (PDF, Nov 2026) | Omar Abdelshafi Mohamed | flange-to-tip kinematics, `nova2scots/instrument.py` | `docs/instrument_kinematics.pdf` |
| pFaces / pFaces-SymControl (gb_fp kernel) | M. Khaled, M. Zamani | symbolic controller synthesis (MIT, kernel); pFaces binary under its own licence | https://github.com/mkhaled87/pFaces-SymControl |
| rob8501_safe_teleop | this group (ROB8501) | safety-filter, monitor, supervisor and planner modules, copied with provenance notes in later blocks | local |

License terms: the two davinci_instrument_control / console_vision packages upstream carry Apache-2.0 notices,
which are kept with any file taken from them; the other upstream code has no license (all rights reserved by
its authors). This repository stays private; ask the authors before sharing it or making it public.

| Nova 2 URDF + meshes (dobot_rviz) | Dobot | arm bodies, joints and meshes in the simulation viewer; **not committed** (no license): fetched into `third_party/` by `scripts/setup_assets.sh` | https://github.com/Dobot-Arm/DOBOT_6Axis_ROS2_V3 |

## Layout

```
config/params.yaml        all parameters (units in comments, sources; "# TBD" = placeholder)
nova2scots/instrument.py  PDF flange -> tip transforms (eqs. 1, 8, 10, 13, 16, 32, 37)
nova2scots/arm.py         Nova 2 + instrument: tip from joints AND measured wrist angles, IK (held orientation)
nova2scots/geometry.py    rig keep-outs (raw / inflated per arm), workspace, speed zones, base frames
nova2scots/mjscene.py     MuJoCo scene: both arms (Dobot URDF), both instruments (PDF chain), rig, overlays
nova2scots/render.py      offscreen views, overlays, tip paths, labels
nova2scots/clearance.py   tip-tip, shaft-shaft, shaft-pole, shaft-camera and tip-keep-out distances
nova2scots/synthesis.py   SCOTS safety controllers (pFaces gb_fp.cmem, or the numpy fixed point), cached
nova2scots/controller.py  certified inputs per cell
nova2scots/plan.py        prioritized space-time reach-avoid planning (leader 3D, follower 4D), plan checks
nova2scots/safety_filter.py, monitors.py, supervisor.py, runtime.py   the safety layer (from rob8501)
nova2scots/robot_io.py    simulated arms / fake or real Nova 2 controllers (ServoJ over the robot protocol)
nova2scots/fake.py        starts the fake Nova 2 controllers (third_party)
nova2scots/simrun.py      runs a plan through the safety runtime and evaluates it
nova2scots/playback.py    video, clearance plot, interactive replay
nova2scots/vendor/        Nova 2 kinematics (copied, see provenance note)
pfaces/gb_fp/             pFaces-SymControl kernel (MIT)
scripts/                  one script per block; setup_assets.sh fetches the third-party files
tests/                    pytest
docs/                     the kinematics PDF and notes
third_party/              (gitignored) Nova 2 meshes, fake Nova 2 controllers
```

## Run the simulation

Tested on Ubuntu 22.04 with Python 3.10.12, from a fresh terminal.

**Once (setup):**

```bash
sudo apt install python3-venv git          # if missing (Ubuntu ships python3 without venv)
cd ~/DOBOT/nova2-davinci-scots
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt  # numpy, pyyaml, mujoco, opencv-python-headless, matplotlib, pytest
bash scripts/setup_assets.sh               # Nova 2 meshes + fake Nova 2 controllers -> third_party/
.venv/bin/python -m pytest -q              # 31 tests
```

Not installed by these steps: `python3-venv` and `git` (apt line above); a display for the viewer window (else
`--no-viewer`, MuJoCo then renders with EGL); pFaces (optional, `~/pFaces-1.4-Ubuntu22.04` or `PFACES=<binary>`;
without it the numpy synthesis is used); access to the private fork when no local clone exists.

`setup_assets.sh` copies the Nova 2 URDF and meshes from a local `DOBOT_6Axis_ROS2_V3` checkout (or clones
Dobot's public repository) and the fake Nova 2 controllers from a local clone of the giakhuyendihoc fork,
branch `in_progress` (default `~/DOBOT/nova2-dual-arm-teleop-giakhuyen`; set `NOVA2_FORK=<path>` for
another; without a local clone it clones the fork, which needs access to that private repository). Without
the meshes the viewer draws the arms as simple links; everything else works the same.

**Simulation (Block 3), one command:**

```bash
cd ~/DOBOT/nova2-davinci-scots
.venv/bin/python scripts/run_sim.py --task swap
```

1. safety controllers for both arms: loaded from `results/cache/`, or synthesized (pFaces if installed, ~2 s per
   arm, checked against numpy; without pFaces the numpy fixed point, same result);
2. the two-arm plan: loaded, or planned (leader 3D and follower 4D space-time reach-avoid; ~1 s with pFaces,
   ~70 s with numpy) and checked (tips, shafts, pole, camera, keep-outs, joints, every input certified);
3. the fake Nova 2 controllers start on 127.0.0.2 / 127.0.0.3 and the plan is streamed in real time as ServoJ
   commands through the safety runtime (SCOTS filter, monitors, predictive two-arm gate, supervisor): the same
   path as the real robots, dry run. Under the 10 mm/s hardware tip-speed cap the 12.5 s plan runs 2.4x slower
   (~32 s);
4. outputs in `results/sim/swap/`: `video.mp4` (3D view with planned / executed tip paths, certified cells,
   keep-outs + clearance plots over time), `clearances.png`, `summary.md` / `summary.json` (task time, minimum
   margin to each keep-out, tip-tip / shaft-shaft / shaft-pole / shaft-camera distances, monitor and
   supervisor events), `servoj_commands.txt` (every command that was streamed);
5. the replay in the MuJoCo viewer (close the window to quit).

![Block 3: swap at t = 15 s](docs/images/block3_t15.jpg)

Result (2026-11-10 config, fake controllers): task time 29.5 s (12.5 s plan x 2.4 under the cap); minimum
tip-tip 71.0 mm (threshold 46), shaft-shaft 30.5 mm (20), shaft-camera 54.7 mm, shaft-pole 138.6 mm, every
tip >= 85 mm from the real keep-outs; supervisor NOMINAL throughout, no monitor failures, the SCOTS filter
changed no command; 3152 ServoJ commands streamed. Known: in the teleop START pose (not used here) the model's
shafts touch (-1.4 mm), tied to the estimated base y (600 mm, TBD).

Options: `--no-viewer` (no window), `--no-video`, `--robot sim` (simulated tip plants instead of the fake
controllers, faster than real time), `--backend numpy|pfaces`. Edit `config/params.yaml` and rerun: the
controllers and the plan are recomputed when the values they depend on change.

**Scene (Block 2):**

```bash
.venv/bin/python scripts/show_scene.py                # images -> results/sim/scene_*.png, prints clearances
.venv/bin/python scripts/show_scene.py --interactive  # MuJoCo window: drag to rotate, scroll to zoom,
                                                      # keys 3 / 4 / 5 toggle keep-outs / workspace / zones
.venv/bin/python scripts/show_tbd.py                  # the placeholder (TBD) values to measure
.venv/bin/python scripts/compare_photos.py --front <photo> --top <photo>   # render | photo side by side
```

World frame (Nov 2026): origin at the sponge table's front corner on the knife-arm side, on the table top; x along
the front edge toward the gripper arm, y toward the back (camera pole), z up. Seen from the front the knife arm is
on the left. The rig was measured by hand in Nov 2026 (`measured` / `estimate` in the config comments);
`show_scene.py` prints the sanity checks (tip -> origin distances, box spacing, exposed shaft) against the model.
Still placeholders (`# TBD`): the robot base positions (registration), the frame plate's rim width, the
camera height, the instrument box size, the timing/model constants. Edit them and rerun; the scene, the keep-outs
and (next block) the controllers follow the config.

Rendering: MuJoCo uses GLFW when a display is available (`$DISPLAY`), otherwise EGL; set `MUJOCO_GL=egl`
or `osmesa` to force one. A sourced ROS 2 is fine (its pytest plugins are disabled in `pytest.ini`).

![Block 2 scene](docs/images/block2_scene.jpg)

What the scene shows: both Nova 2 arms from Dobot's URDF meshes at the swap start (tips by IK with the
held tool orientation); each instrument as the PDF chain (housing, 8 mm shaft, roll / pitch / yaw joints,
knife blade on the right, gripper jaws on the left) driven by the wrist angles; the sponge (orange 10 mm on
top, yellow 20 mm below) on the eight load-cell bars (their exposed parts are keep-outs), the flat black frame plate
with its open window, the table and robot stands, the camera pole with the RealSense D435 aimed at the sponge; optional overlays of the inflated keep-outs, the speed zones and the workspace.

## Block 1: instrument kinematics

```bash
python3 -m pytest -q                       # 11 tests from the PDF itself
python3 scripts/block1_kinematics.py       # CAD tips vs earlier measurements, wrist sensitivity, margins
```

- Right knife tip (wrist straight): (-607.1, 20.68, 31.85) mm in the flange frame; left gripper tip
  (590.1, -20.68, 31.85) mm. The tip used by planning and safety is always computed from the **measured**
  wrist angles (θ1 roll, θ2 pitch, θ3 yaw from `instrument_state.py`), never from a fixed TCP.
- The 2026-10-09 right calibration was a **gripper** tip: 5.2 mm from the CAD gripper tip, 19.9 mm
  (19.3 mm along the shaft) from the CAD knife tip. It is not used.
- The left CAD tip is 5.2 mm from the "box turned 180 deg about flange z" hypothesis: confirmed.

### Tip error allowance

| allowance | keep-out inflation | depth inflation | certified depth into the sponge (d_max 25 mm) | tip-to-tip threshold |
|---|---|---|---|---|
| 3 mm, TCP verified on the robot | 16 mm | 14 mm | 11 mm | 36 mm |
| **8 mm, CAD not verified (current)** | **21 mm** | **19 mm** | **6 mm** | **46 mm** |

8 mm = 1.5 x the 5 mm by which CAD and a real tip measurement differed, plus ~1 mm for 1-2 deg of wrist
read-back error (0.78 mm/deg on the knife, 0.37 mm/deg on the gripper). The wrist can move the knife tip up
to 42 mm (gripper 20 mm) over its limits, which is why the live angles are always used.
