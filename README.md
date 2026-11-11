# nova2-davinci-scots

**Two Dobot Nova 2 arms carrying da Vinci surgical instruments: one holds a knife, the other a gripper. They move
together, autonomously, above a sponge on a force-sensing rig. Formally synthesized SCOTS controllers keep them safe,
and runtime monitors plus a supervisor check the assumptions those controllers make.**

![Task (a), the side swap, 15 s into the run on the fake controllers](docs/images/block3_t15.jpg)

| | |
|---|---|
| **Status (2026-11-10)** | Blocks 1-6 (the build steps, see [Build history](#build-history-blocks)) built and tested in simulation, dry run and rehearsal: instrument kinematics, simulation scene, the swap task through the full safety runtime on fake Nova 2 controllers, fault injection (5 scenarios, all end safe), live robot/instrument I/O in **dry run** (reads the arms and wrists, sends nothing), and the **real-arm path** (base registration by touching rig points, tip check, checked move to the start, `run_sim.py --hardware`), rehearsed on the fake controllers and waiting for the lab-day measurements before its first real run. The live dry run has been tested on fake controllers and a fake wrist publisher only, **not yet on the lab arms**. Not exercised in these simulations: the load-cell force and depth-camera monitors (no force or camera model yet) |
| **Robots moved so far** | **None.** Nothing in this repository has commanded a real robot yet. The real-arm path (`--hardware`) refuses until the tips are verified and the bases registered, and always asks for a typed confirmation (see [Safety rules](#safety-rules-of-this-repository)) |
| **One command** | `.venv/bin/python scripts/run_sim.py --task swap` |
| **At the robots** | [Lab runbook](docs/LAB_RUNBOOK.md): power-on to shutdown, the lab-day measurements, the live dry run |
| **Repository** | private; the upstream projects are private and mostly unlicensed: see [Sources, credits and licences](#sources-credits-and-licences) |

---

## Contents

1. [The idea in one page](#the-idea-in-one-page)
2. [The setup](#the-setup)
3. [The tasks](#the-tasks)
4. [How it works](#how-it-works): pipeline, SCOTS controllers, two-arm planning, the runtime safety layer
5. [Quick start](#quick-start): install, test, run the simulation
6. [Results](#results): the nominal swap, fault injection
7. [Live robot / instrument I/O (dry run)](#live-robot--instrument-io-dry-run)
8. [Configuration](#configuration): `config/params.yaml`, placeholders (TBD)
9. [Repository layout](#repository-layout)
10. [Tests](#tests)
11. [Known issues and open questions](#known-issues-and-open-questions)
12. [Build history (blocks)](#build-history-blocks)
13. [Safety rules of this repository](#safety-rules-of-this-repository)
14. [Sources, credits and licences](#sources-credits-and-licences)
15. [Glossary](#glossary)

---

## The idea in one page

Two robot arms work on the same small object, a 8 x 7 x 3 cm sponge, with long thin instruments: a knife on the right
arm and a gripper on the left. Each arm must stay out of the fragile rig around the sponge (load cells, frame,
camera, camera pole), must not push deeper into the sponge than allowed, and the two arms must never hit each other:
neither the tips nor the 40 cm exposed shafts.

Instead of hand-tuned safety margins this project uses **correct-by-construction control**:

1. **Each arm gets a safety controller synthesized by SCOTS** (symbolic control; here computed on the GPU/CPU by
   pFaces, with a numpy implementation as a fallback and cross-check). The tip workspace is cut into 5 mm cells. The
   controller lists, for every cell, the tip velocities that are *proven* to keep the tip out of every (enlarged)
   keep-out forever, under a bounded tracking error. The command delay is handled by filtering the delay-predicted
   tip, and braking sets the size of the slow zone above the sponge. A run-time **safety filter** passes on the
   commanded velocity when it is certified and otherwise replaces it with the nearest certified one.
2. **The two arms are coordinated by prioritized space-time planning**, also solved as SCOTS reach-avoid problems. The
   leader (knife) is planned first in 3D. The follower (gripper) is planned in 4D (x, y, z, *time*) around the
   leader's planned occupancy, with a separation that already includes both tips' errors.
3. **Every assumption behind those proofs is checked at run time** by monitors: delay and tracking error, tip
   separation with braking distance, shaft-to-shaft distance (not covered by the 3D proofs), feedback and command
   freshness, the loop deadline, the wrist angles, the camera / sponge position. A **supervisor** per arm reacts:
   slow down (DEGRADED), stop (HOLD), retract (RETRACT), then a controlled recovery.
4. **The tips come from the instrument kinematics with the measured wrist angles**, never from a fixed TCP: the da
   Vinci wrist can move the knife tip by up to 42 mm. An extra **tip-error allowance** (8 mm now, 3 mm once the tips
   are checked on the robot) is added to every margin.

Everything runs in simulation first, through the **same command path** as the real robots: ServoJ commands streamed
over the Nova 2 TCP protocol to fake Nova 2 controllers. Faults are injected to show that the monitors fire and that
every run ends safe. The live I/O is built in dry run: it reads the real arms and instruments and logs what it
*would* send.

---

## The setup

![Model (left) vs the lab (right), front and top](docs/images/compare_front_top.jpg)

*The renders (left) next to photos of the rig (right). The photos show that the model's world frame is mirrored
relative to the lab. This is an open question, see [Known issues](#known-issues-and-open-questions).*

| item | what | numbers (config `task.*`, measured Nov 2026 unless marked) |
|---|---|---|
| arms | 2 x Dobot Nova 2 (6 DOF), on stands either side of the sponge table, bases ~98 cm apart | base positions are **estimates** (TBD registration) |
| right instrument | da Vinci instrument with a **knife** glued into the jaws | yaw-to-tip link e = 26.6 mm |
| left instrument | da Vinci **gripper** | e = 9.6 mm |
| instrument kinematics | flange -> housing -> 571.5 mm shaft -> roll / pitch / yaw wrist -> tip (PDF by O. Abdelshafi Mohamed, `docs/instrument_kinematics.pdf`) | wrist limits roll 300, pitch 65, yaw 87.5 deg |
| instrument drive | CAN motor boards driven by the fork's `davinci_instrument_control` nodes; wrist read-back on `/instrument/<arm>/joint_states` | |
| sponge table | 61 x 51 cm | world origin O at its front corner on the knife side |
| frame | flat black plate, 22 x 20 cm, 3 cm thick, with an open window | 15 cm from the table edge, 17 cm from the front |
| load cells | 8 bar load cells (2 per side) under the sponge edges; their exposed parts are **keep-outs** | bar tops z = 6 cm, housings 3-6 cm |
| sponge | 8 x 7 x 3 cm: 10 mm orange on top, 20 mm yellow below | bottom z = 6 cm, top z = 9 cm; allowed depth d_max = 25 mm |
| camera | Intel RealSense D435 on an arm, on a 40 cm pole behind the frame, looking down at the sponge | underside z = 28 cm (+-3 cm, to confirm) |

**World frame** (`config/params.yaml`, top comment): origin O at the front corner of the sponge table on the knife
side, on the table top; **x** along the front edge toward the gripper arm, **y** toward the back (camera pole),
**z** up. Both robot base frames are assumed parallel to it.

### Model geometry (simulation scene)

![Scene: overview](results/sim/scene_overview.png)

`scripts/show_scene.py` draws the scene. It shows both Nova 2 arms from Dobot's URDF meshes, both instruments as the
PDF chain, the sponge layers, the load cells, the frame plate, the table, the stands and the camera pole and camera.
Optional overlays show the inflated keep-outs, the speed zones and the workspace. It also prints sanity checks
against hand measurements: tip -> O distances, the instrument box spacing and the exposed shaft length.

| front | top | rig with keep-outs |
|---|---|---|
| ![front](results/sim/scene_front.png) | ![top](results/sim/scene_top.png) | ![rig](results/sim/scene_rig_overlays.png) |

---

## The tasks

**Task (a), the side swap (built).** World coordinates in mm, all at z = 150, i.e. 6 cm above the sponge top:

| tip | start | goal |
|---|---|---|
| knife (right arm) | (215, 325, 150) | (305, 340, 150) |
| gripper (left arm) | (305, 325, 150) | (215, 290, 150) |

The tips start side by side, 90 mm apart in x, and exchange their x positions. The gripper also ends 35 mm further
forward (y = 290) and the knife 15 mm further back (y = 340). Their goals therefore lie in two **lanes**, bands of
constant y, 50 mm apart. An exact exchange in one lane would cross the shafts. Each goal is a 10 mm box. The wrists
stay straight, and the wrist monitor checks that they do. The task is hard because the tips pass close to each other
while the 40 cm shafts cross above the rig.

**Task (b) (later):** cutting / grasping the sponge, using the certified depth into the sponge and the load-cell
force monitor.

---

## How it works

```mermaid
flowchart LR
    CFG[config/params.yaml<br/>geometry, timing, errors] --> SYN[SCOTS safety synthesis<br/>per arm: pFaces or numpy]
    CFG --> PLAN[prioritized space-time planning<br/>leader 3D, follower 4D]
    SYN --> PLAN
    PLAN --> CHK[plan checks<br/>tips, shafts, keep-outs, joints,<br/>every input certified]
    CHK --> RT
    subgraph RT[runtime, 50 Hz]
        NOM[plan follower<br/>+ shared plan clock] --> FIL[SCOTS safety filter]
        FIL --> GATE[predictive two-arm gate]
        MON[12 monitors] --> SUP[supervisor per arm<br/>NOMINAL / DEGRADED / HOLD / RETRACT / RECOVERY]
        SUP --> FIL
    end
    RT --> IO{robot I/O}
    IO --> SIM[simulated arms<br/>tip plants]
    IO --> FAKE[fake Nova 2 controllers<br/>ServoJ over TCP, real time]
    IO --> LIVE[live arms + wrists<br/>DRY RUN: read only]
    FAKE --> OUT[video, clearance plots,<br/>summary, fault table]
    SIM --> OUT
```

### 1. Instrument kinematics (`nova2scots/instrument.py`, `arm.py`)

`tip(q, theta) = flange_pose(q) @ flange_to_tip(arm, theta)` (PDF eq. 1). q are the six Nova 2 joints and theta the
measured wrist angles (roll, pitch, yaw). The tool orientation is held at the start orientation during the task, so
for control the tip only translates and the controller state is the 3D tip position. IK finds the joints for a
tip position with that orientation. A reach check turns the places where the arm comes near a singularity into extra
keep-outs (right arm: 92 % of the workspace reachable, left: 99.6 %).

### 2. Safety controllers (`nova2scots/synthesis.py`, `controller.py`, `pfaces/gb_fp/`)

| | |
|---|---|
| state | tip position, 5 mm cells over the workspace box (x 180-340, y 180-350, z 55-170 mm, world): 27,720 cells per arm |
| inputs | tip velocity per axis in {-30, -20, ..., 30} mm/s (343 inputs), held for delta = 0.1 s |
| model | p(k+1) = p(k) + delta (u + w), with tracking error \|w\| <= w_max = 8 mm/s per axis |
| keep-outs | frame plate, load cells, camera pole, camera body, depth limit in the sponge, reach limits; **inflated** by tip error + camera pose error + cell size + one 0.1 s step at the zone speed (reach keep-outs: cell + one step) |
| speed zones | 30 mm/s free, 20 mm/s above the sponge, 10 mm/s in the sponge |
| result | the maximal safe set (fixed point) and, per cell, the certified inputs. Right arm: 11,050 safe cells, left: 16,775 |
| tools | pFaces kernel `gb_fp.cmem` (~2 s per arm), checked bit for bit against the numpy fixed point; without pFaces the numpy result is used |

Inflation with the current 8 mm tip allowance (`config.derived`):
- **keep-outs:** 8 (tip) + 5 (camera pose) + 5 (cell) + 30 mm/s x 0.1 s = **21 mm**;
- **depth limit:** 8 + 5 + 5 + 10 mm/s x 0.1 s = **19 mm**, so the tip may go 6 mm into the sponge (d_max 25 - 19);
- **slow zone:** 21 mm plus the stopping distance from 30 mm/s (30 x tau 0.2 + 30^2 / (2 x 100)) = 31.5 mm above the
  sponge, where 20 mm/s applies.

**Tip-to-tip threshold:** R_sep 30 + both tip errors = 46 mm. The runtime monitor adds the prediction margin
(2 w_max tau = 3.2 mm) and the braking distance at the closing speed.

| tip allowance | keep-out inflation | depth inflation | certified depth into the sponge | tip-tip threshold |
|---|---|---|---|---|
| 3 mm, tip verified on the robot | 16 mm | 14 mm | 11 mm | 36 mm |
| **8 mm, CAD, not verified (current)** | **21 mm** | **19 mm** | **6 mm** | **46 mm** |

8 mm = 1.5 x the 5 mm by which a CAD tip and a measured tip differed, plus ~1 mm for 1-2 deg of wrist read-back
error. **The 8 mm allowance and the planner settings that depend on it (below) are kept until the lab-day tip check;
they tighten afterwards** (set `arms.<arm>.tcp_status: verified`, rerun).

### 3. Two-arm planning (`nova2scots/plan.py`)

Prioritized space-time reach-avoid, also on SCOTS grids:

- **Leader (knife), 3D:** start -> goal box inside a planning band (x 180-340, y 215-350, z 125-170 mm: above the slow
  zone, and 40 mm further toward the front than in rob8501 to make room for the 63.5 mm separation), avoiding the
  inflated keep-outs, with inputs {-20, 0, 20}^3 mm/s and a 0.5 s step. It holds at its start for `leader_delay`
  seconds so the follower can step aside first.
- **Follower (gripper), 4D (x, y, z, t):** the leader's planned occupancy over time becomes moving obstacles, kept at a
  centre distance of 63.5 mm (tip-tip threshold 46 + prediction margin + one step + half a cell).
- **Checks** before anything is streamed: tip-tip >= 46 mm, shaft-shaft >= 20 mm, shafts vs pole and camera,
  keep-out margins, IK and joint limits (> 5 deg margin) along the path (near-singular regions are already reach
  keep-outs), and **every planned input certified by that arm's
  safety controller** at every 0.1 s sub-step. A failed check means nothing is streamed.

The current plan: 12.5 s; tips >= 70 mm apart, shafts >= 31.5 mm, keep-outs >= 45 mm away, 0 of 245 sub-steps
uncertified.

**Why the arms mostly take turns.** Both tips start in the same lane (y = 325 mm), and the goal lanes are only 50 mm
apart (y 340 and 290). The planner keeps 63.5 mm between the tips, so the gripper first has to step forward and pass
in front of the knife before the knife can move. With the 8 mm allowance the knife waits 8 s (`leader_delay`), and
only the last ~2 s of the 12.5 s plan have both arms moving. A sweep (2026-11-10) gives:

| assumption | smallest working leader delay | plan | both arms moving |
|---|---|---|---|
| 8 mm CAD tips, `leader_delay` 8 s (**current**) | (8 s chosen) | 12.5 s | 2.1 s |
| 8 mm CAD tips, `leader_delay` 5 s | 5 s (5, 6, 7, 8 s pass; 4, 4.5, 5.5 s: no plan) | 9.5 s | 3.1 s |
| 3 mm verified tips | 3 s | 7.5 s | 4.0 s |

8 s is kept as decided for now: it is the setting the simulation and fault runs were validated with, and it
tightens after the lab-day tip check. Fully simultaneous motion would need separate start lanes, or the two arms
planned jointly (a 6D+ problem, far larger on a grid).

### 4. Runtime safety layer (`nova2scots/runtime.py`, `safety_filter.py`, `monitors.py`, `supervisor.py`)

Every 20 ms (`stream_hz` 50) for both arms: read the state, predict the tip `tau` = 0.2 s ahead (commands in
flight), run every monitor, update each arm's supervisor, filter the nominal command with the SCOTS controller every
delta = 0.1 s, check the two-arm monitors once more **with the commands about to be sent** (predictive gate), and
send.

| # | monitor | checks | response |
|---|---|---|---|
| 1 | force | load-cell force > 3 N | RETRACT |
| 2 | domain | predicted tip outside the controller's safe set | RETRACT |
| 3 | tip_separation | tip-tip < 30 + both tip errors + prediction margin + braking at the closing speed | HOLD (both) |
| 4 | shafts | shaft-shaft, shaft-pole, shaft-camera surface distance < 20 mm + margins (not in the 3D proofs) | HOLD |
| 5 | freshness | nominal command older than 0.1 s; a control tick longer than 15 ms | HOLD |
| 6 | residual | measured vs predicted tip motion > 6 mm per step | DEGRADED |
| 7 | camera | depth frame older than 0.5 s -> DEGRADED; sponge moved > 5 mm -> RETRACT + resynthesis | |
| 8 | wrist | measured wrist pitch / yaw > 3 deg from straight while commanded straight | DEGRADED |
| 9 | feedback | robot state feedback older than 50 ms (Nova 2: every 8 ms) | HOLD |
| 10 | schedule | tip > 12 mm from its point on the two-arm plan; the shared plan clock slows from 12 mm COMBINED deviation (both arms) and stops at 24 mm, the plan's tip-tip slack | DEGRADED |
| 11 | robot_status | live: robot mode not 5 / 7, error flag, not enabled | HOLD |
| 12 | wrist_age | live: wrist read-back older than 0.35 s (tip unknown up to 42 mm), or no instrument calibration message yet | HOLD |

Every threshold check is written so that a NaN measurement fails it. A NaN command or tip is held, never filtered.

Supervisor modes per arm (the logs say BACKUP_HOLD / BACKUP_RETRACT for HOLD / RETRACT):
- **NOMINAL:** the filtered plan.
- **DEGRADED:** the filter is also capped at `degraded_cap` = 10 mm/s. On the fake and real controllers that equals
  the hardware cap, so DEGRADED changes no speed there and acts as a flag; it matters at 20-30 mm/s.
- **HOLD:** nothing streamed; the position-controlled Nova 2 holds.
- **RETRACT:** +z with a certified input inside the safe set. Outside it, which is exactly when the domain monitor
  fires, no certified input exists, so the retract is a plain uncertified +z, assuming free space above. Then hold.
- **RECOVERY:** no HOLD- or RETRACT-level monitor failing (and the force released) for 0.5 s, then a new command.
  DEGRADED-level failures may still be active.

The **plan clock** is shared by both arms. It stops while either arm is not NOMINAL/DEGRADED and slows with the
arms' combined lag, so the space-time separation of the plan stays valid when one arm stops or lags.

**Speeds, from the proofs down to the hardware:**

| speed | where |
|---|---|
| 30 / 20 / 10 mm/s per axis | what the safety controllers certify (free / above the sponge / in the sponge) |
| 20 mm/s per axis | the planner's inputs (the plan runs at this pace in `--robot sim`) |
| 10 mm/s per axis | `safety.hardware_speed_cap`: every command to the fake / real controllers and in the live dry run |
| 10 mm/s | DEGRADED cap |

The hardware cap is not applied by the simulated tip plants (`--robot sim`). On the fake and real controllers both
schedules are stretched by 1.2 x 20 / 10 = 2.4: the plan's 20 mm/s down to the 10 mm/s cap, with 20 % headroom for
the position feedback. The 12.5 s plan therefore runs in about 30 s. "Full speed" in the fault scenarios means
10 mm/s per axis on the fake controllers.

**Two clocks.** *Plan time* runs from 0 to 12.5 s (the planner's schedule; the fault windows in the config use it).
*Run time* is wall-clock time on the fake controllers: plan time x 2.4, plus any time the plan clock was slowed or
stopped. Images, videos and reaction times use run time.

---

## Quick start

Tested on Ubuntu 22.04 with Python 3.10.12, from a fresh terminal.

**Once (setup):**

```bash
sudo apt install python3-venv git          # if missing (Ubuntu ships python3 without venv)
git clone https://github.com/MuhraAlMahri/nova2-davinci-scots.git ~/DOBOT/nova2-davinci-scots
cd ~/DOBOT/nova2-davinci-scots
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt  # numpy, pyyaml, mujoco, opencv-python-headless, imageio-ffmpeg, matplotlib, pytest
bash scripts/setup_assets.sh               # Nova 2 meshes + fake Nova 2 controllers -> third_party/ (not committed)
.venv/bin/python -m pytest -q              # the test suite (see Tests)
```

Not installed by these steps:
- `python3-venv` and `git` (the apt line above);
- a display for the viewer window (otherwise use `--no-viewer`; MuJoCo then renders offscreen with EGL);
- pFaces (optional: `~/pFaces-1.4-Ubuntu22.04` or `PFACES=<binary>`; without it the numpy synthesis is used, same
  result, slower);
- ROS 2 Humble (only for the live wrist read-back);
- access to the private teleop fork when no local clone exists (`setup_assets.sh` takes the fake controllers from it).

`setup_assets.sh` copies the Nova 2 URDF and meshes from a local `DOBOT_6Axis_ROS2_V3` checkout, or clones Dobot's
public repository. It takes the fake Nova 2 controllers from a local clone of the giakhuyendihoc fork, branch
`in_progress` (default `~/DOBOT/nova2-dual-arm-teleop-giakhuyen`; set `NOVA2_FORK=<path>` for another). Without the
meshes the viewer draws the arms as simple links. Without the fake controllers, `run_sim.py` uses the simulated arms.

**The simulation, one command:**

```bash
.venv/bin/python scripts/run_sim.py --task swap
```

1. **Safety controllers** for both arms: loaded from `results/cache/`, or synthesized (pFaces ~2 s per arm and
   checked against numpy; numpy alone ~1 min).
2. **The two-arm plan:** loaded, or planned (~1 s with pFaces, ~70 s with numpy), then checked.
3. **Execution:** the fake Nova 2 controllers start on 127.0.0.2 / 127.0.0.3, and the plan is streamed in real time
   as ServoJ commands through the safety runtime. This is the same path as the real robots, as a dry run.
4. **Outputs** in `results/sim/swap/`:
   - `video.mp4`: 3D view with planned and executed tip paths, certified cells and keep-outs, plus clearance and
     mode plots with a time cursor;
   - `clearances.png`;
   - `summary.md` / `summary.json`;
   - `servoj_commands.txt`: every command streamed.
5. **The replay** in the MuJoCo viewer (close the window to quit).

**Real arms (Block 6), at the robots:** follow [docs/LAB_RUNBOOK.md](docs/LAB_RUNBOOK.md):
1. Tip check (`check_tcp.py`) and base registration (`teach_points.py`).
2. Rerun the simulation and the fault scenarios on the measured geometry.
3. `--rehearse`, then `run_sim.py --task swap --hardware --goto-start`.

**Fault injection:**

```bash
.venv/bin/python scripts/run_sim.py --task swap --inject arms_converge     # one scenario
.venv/bin/python scripts/run_sim.py --task swap --inject all --no-viewer   # all five + results/sim/fault_table.md
```

Options: `--no-viewer`, `--no-video`, `--robot sim` (simulated tip plants instead of the fake controllers, faster
than real time; no hardware speed cap), `--backend auto|pfaces|numpy` (default auto: pFaces when installed). Edit
`config/params.yaml` and rerun; the controllers and the plan are
recomputed only when the values they depend on change.

**The scene and the rig:**

```bash
.venv/bin/python scripts/show_scene.py                # images -> results/sim/scene_*.png, prints the sanity checks
.venv/bin/python scripts/show_scene.py --interactive  # MuJoCo window; keys 3 / 4 / 5: keep-outs / workspace / zones
.venv/bin/python scripts/show_tbd.py                  # the placeholder (TBD) values still to measure
.venv/bin/python scripts/compare_photos.py --front <photo> --top <photo>   # render | photo side by side
.venv/bin/python scripts/block1_kinematics.py         # instrument kinematics report (CAD tips, wrist sensitivity)
```

Rendering: MuJoCo uses GLFW when a display is available (`$DISPLAY`), otherwise EGL; set `MUJOCO_GL=egl` or
`osmesa` to force one. A sourced ROS 2 is fine (its pytest plugins are disabled in `pytest.ini`).

---

## Results

### Nominal swap (fake Nova 2 controllers, real time)

Files: [`results/sim/swap/`](results/sim/swap/): [video](results/sim/swap/video.mp4),
[summary](results/sim/swap/summary.md), [clearances](results/sim/swap/clearances.png).

| | result | limit |
|---|---|---|
| task time | 29.4 s (12.5 s plan x 2.4 under the 10 mm/s cap) | |
| tip-tip, minimum | 71.0 mm | 46 mm |
| shaft-shaft, minimum | 30.5 mm | 20 mm |
| shaft to camera / pole | 54.7 / 138.6 mm | 20 mm |
| tip to the real keep-outs | >= 85 mm (each keep-out listed in the summary) | > 0 |
| supervisor / monitors | NOMINAL throughout, no monitor failures; the SCOTS filter changed no command | |
| ServoJ commands streamed | 3,154 | |

| run t = 4 s | run t = 15 s | run t = 26 s |
|---|---|---|
| ![t4](docs/images/block3_t4.jpg) | ![t15](docs/images/block3_t15.jpg) | ![t26](docs/images/block3_t26.jpg) |

![Clearances over time](results/sim/swap/clearances.png)

### Fault injection (fake Nova 2 controllers, real time)

`scripts/run_sim.py --task swap --inject all` runs five scenarios through the full runtime on the fake controllers,
in real time. The windows are given in plan time in `config/params.yaml` (`faults`) and placed where they matter
most, for example while the gripper passes in front of the knife. For each scenario the run writes a video, a
clearance plot with the fault window shaded and the supervisor modes, and a summary. The table for slides is
[`results/sim/fault_table.md`](results/sim/fault_table.md).

| scenario | what is injected (plan time -> run time) | detected by | supervisor | reaction | min tip-tip (>= 46) | min shaft (>= 20) | min keep-out (> 0) | swap finished | ends safe |
|---|---|---|---|---|---|---|---|---|---|
| none (nominal) | - | - | NOMINAL throughout | - | 71.0 | 30.5 | 85.0 | 29.4 s | yes |
| unsafe_command | knife driven at 10 mm/s/axis into the sponge (plan 0.5-7.5 s -> run 1.2-18 s), then at the gripper tip (plan 9-11 s -> run 21.6-26.4 s) | SCOTS filter, schedule, tip_separation | DEGRADED, HOLD (both), RECOVERY | 0.8 s | 49.7 | 29.5 | 24.0 | 55.5 s | **yes** |
| stale_feedback | gripper's robot feedback frozen while it moves toward the knife (plan 5-5.8 s -> run 12-13.9 s) | feedback (gripper) | HOLD (gripper), RECOVERY | 60 ms | 71.0 | 31.5 | 85.0 | 31.8 s | **yes** |
| slow_tracking | gripper executes only 50 % of every command (plan 3.75-8.3 s -> run 9-19.9 s) | schedule (gripper) | DEGRADED (plan clock slows) | 4.5 s | 66.8 | 30.0 | 85.0 | 31.4 s | **yes** |
| missed_deadline | every control tick takes 40 ms, deadline 15 ms (plan 6.25-6.33 s -> run 15-15.2 s, ~10 ticks) | freshness (both) | HOLD (both), RECOVERY | 40 ms | 71.0 | 30.5 | 85.0 | 30.1 s | **yes** |
| arms_converge | both arms driven at each other at 10 mm/s/axis at their closest point (plan 6.7-7.9 s -> run 16.1-19 s) | tip_separation (both) | HOLD (both), repeated RECOVERY | 0.9 s | 51.1 | 30.1 | 85.0 | 31.9 s | **yes** |

Clearances are computed on the arms' TRUE positions (for stale_feedback, not the frozen feedback the runtime saw).

"Ends safe" means all of the following:
- every limit above held over the whole run;
- both tips were at rest at the end;
- no retract was pending and no error occurred.

Every scenario also recovered and finished the swap. The reaction time runs from the start of the fault to the first
monitor failure, filter change or mode change.

The slow reactions are expected:
- **slow_tracking (4.5 s):** the lag has to grow to the 12 mm schedule threshold first. The arms stay at least
  66.8 mm apart meanwhile.
- **unsafe_command (0.8 s):** the dive starts far from any keep-out. The SCOTS filter stops the knife at the edge of
  the inflated depth-limit box, 24 mm above the real limit, 6.1 s into the dive.

| unsafe_command (knife at the bottom of its dive) | arms_converge (both held) |
|---|---|
| ![unsafe](docs/images/fault_unsafe_command.jpg) | ![converge](docs/images/fault_arms_converge.jpg) |
| **stale_feedback** | **missed_deadline** |
| ![stale](docs/images/fault_stale_feedback.jpg) | ![deadline](docs/images/fault_missed_deadline.jpg) |

Per scenario: `results/sim/faults/<scenario>/` (`video.mp4`, `clearances.png`, `summary.md`, `summary.json`,
`servoj_commands.txt`).

Findings from building this block, all fixed:
- **Two new monitors and a shared plan clock.** Nothing watched the age of the robot feedback, and the two arms
  shared no schedule. That is why `feedback`, `schedule` and the plan clock were added.
- **A leftover fake controller after a failed start.** It kept answering later runs in the arms' old positions. The
  fake now refuses to start next to a running one.
- **A garbage-collector pause over 15 ms** inside the 50 Hz loop, at the same point of every batch. It caused a real
  missed-deadline HOLD. The collector is now paused during control loops.

---

## Live robot / instrument I/O (dry run)

Step by step at the robots, from power-on: [docs/LAB_RUNBOOK.md](docs/LAB_RUNBOOK.md).

`scripts/run_live.py` connects to both arms and both instruments, runs the complete safety runtime on the live
state, and **logs** the ServoJ commands it would send. **It sends nothing:**

- **Arms:** it uses only the feedback port 30004 and the read-only dashboard queries `RobotMode()`, `GetErrorID()`,
  `GetAngle()` and `GetPose()` (it uses the first two); any other dashboard command is refused by
  `live.dashboard_query`. It never opens the motion port 30003,
  which accepts one client: a second connection would drop the teleop driver's.
- **Instruments:** it subscribes to the fork's `/instrument/<arm>/joint_states` (roll, pitch, yaw in rad, jaw
  fraction) and the latched `/instrument/<arm>/calibration`. These topics exist only while the fork's gripper node is
  running (for example `wrist_mode:=locked` holds the wrist straight). This project never publishes to the
  instruments.
- **Feedback packets** are checked (length, the 0x0123456789ABCDEF marker on the real controller, flag bytes), and
  their age is monitored (`feedback`).
- **Live-only monitors:** `robot_status` (mode, error, enable) and `wrist_age` (wrist read-back older than 0.35 s),
  both HOLD. The wrist monitor (`wrist`, > 3 deg from straight -> DEGRADED) uses the measured angles, and so do the tip
  and shaft computations.

```bash
source /opt/ros/humble/setup.bash                              # for the wrist read-back (rclpy)
.venv/bin/python scripts/run_live.py --robots fake --fake-wrist --bend left:pitch:10:6:9 --silence right:12:14
.venv/bin/python scripts/run_live.py --robots lab               # the real arms + the fork's instrument nodes, read only
```

`--robots fake` starts the fake Nova 2 controllers and (with `--fake-wrist`) a fake wrist publisher on its own ROS
domain (`ROS_DOMAIN_ID` 87, localhost only). `--bend` and `--silence` inject a bent wrist and a stale read-back. The
fake controllers start disabled; the *test harness* enables them after 2 s to show the `robot_status` monitor
clearing. On the lab arms the operator enables the robots as usual. `--nominal swap` logs the commands of the swap plan
instead of zero. Outputs go to `results/live/<time>/` (`summary.md`, `log.csv`, `would_send.txt`; not committed).

Example (`--robots fake --fake-wrist --bend left:pitch:10:6:9 --silence right:12:14 --duration 18`, 2026-11-10):

| t (s) | what happened | reaction |
|---|---|---|
| 0 | fake controllers disabled (mode 4), no wrist message yet | both arms HOLD (`robot_status`, `wrist_age`) |
| 2 | test harness enables the fake controllers | RECOVERY -> NOMINAL at 2.5 s |
| 6-9 | gripper wrist bent 10 deg in pitch | `wrist` fires within 60 ms -> gripper DEGRADED; its tip estimate moves ~3 mm |
| 12-14 | knife wrist read-back silenced | `wrist_age` -> knife HOLD at 12.36 s (0.36 s); recovered at 14.6 s |

Read side: 2,198 and 2,194 feedback packets, 0 rejected; 159 and 179 wrist messages; calibration message received.
The live I/O sent nothing: it used only the read-only queries RobotMode() and GetErrorID() and never opened the
motion port. (With `--robots fake` the test harness, not the live I/O, sends EnableRobot() to the fake controllers.)
Full output:
[`docs/examples/live_dry_run_fake.md`](docs/examples/live_dry_run_fake.md).

---

## Configuration

Everything is in [`config/params.yaml`](config/params.yaml), with units and sources in the comments:

| section | what |
|---|---|
| `instrument`, `arms` | PDF instrument geometry, wrist limits, shaft radius, housing; per arm: IP, instrument, e, TCP status (`cad` / `verified`), start joints |
| `robots` | base positions in the world frame (estimates, TBD registration) |
| `tip_error` | 8 mm (CAD) / 3 mm (verified) |
| `task` | table, sponge (layers, d_max), frame, load cells, camera pole, camera, workspace |
| `sanity_checks` | hand measurements the model must reproduce (`show_scene.py`) |
| `errors`, `timing`, `model`, `grid`, `speed_zones` | the SCOTS model: delta, tau, w_max, braking, cells, inputs, zone speeds |
| `safety` | dry run, hardware tip-speed cap |
| `filter`, `monitors`, `reach` | runtime filter, monitor thresholds, singularity limits |
| `viewer` | meshes, video size |
| `tasks.swap` | starts, goals, planning (band, step, leader, leader_delay), execution (gain, plan clock) |
| `faults` | the fault-injection scenarios (kind, arm, plan-time window) |

**Placeholders:** values marked `# TBD` are not measured yet (`scripts/show_tbd.py` lists them): base positions,
camera underside, box length, frame rim, timing and model constants (tau, w_max, braking), the wrist-monitor
threshold. Edit a value and rerun: the scene, keep-outs, controllers and plan follow. The cache keys leave out the
runtime-only values (runtime timing, monitor thresholds, execution settings), so changing those does not
resynthesize.

---

## Repository layout

```
config/params.yaml          every parameter (units, sources, "# TBD" = placeholder)
nova2scots/
  instrument.py             PDF flange -> tip transforms (eqs. 1, 8, 10, 13, 16, 32, 37)
  arm.py                    Nova 2 + instrument: tip from joints AND wrist angles, IK, reach keep-outs
  config.py                 config loader, derived inflations / zones, the TBD list
  geometry.py               rig keep-outs (raw / inflated per arm), workspace, speed zones, base frames
  synthesis.py, controller.py   SCOTS safety controllers (pFaces gb_fp or numpy), certified inputs, cache
  plan.py                   prioritized space-time planning, plan checks, plan follower
  safety_filter.py, monitors.py, supervisor.py, runtime.py   the runtime safety layer
  robot_io.py               simulated arms, fake / real Nova 2 controllers (ServoJ over TCP; real refused)
  sim.py                    tip plant used by the simulated arms (delay, deceleration, tracking error)
  live.py                   live I/O, dry run: arm feedback reader, wrist reader (ROS 2), LiveRobot
  fake.py, fake_wrist.py    fake Nova 2 controllers (third_party), fake wrist publisher (ROS 2)
  simrun.py                 runs a plan through the runtime (plan clock, faults), evaluates it
  faults.py                 fault scenarios, robot-side fault wrapper, assessment, fault table
  registration.py           base registration: fit of each base from touched rig points (right-handed, mirror check)
  hardware.py               real arms: checked slow move to the plan start (four candidate paths)
  mjscene.py, render.py, playback.py   MuJoCo scene, offscreen views, video / plots / viewer replay
  clearance.py              tip-tip, shaft-shaft, shaft-pole, shaft-camera, tip-keep-out distances
  vendor/                   Nova 2 kinematics (copied, see the provenance note)
pfaces/gb_fp/               pFaces-SymControl kernel (MIT)
scripts/
  run_sim.py                simulation + fault injection (one command)
  run_live.py               live I/O, dry run
  teach_points.py           base registration at the rig (read only; --write puts the base poses in the config)
  check_tcp.py              lab-day tip check against the PDF tips (--write: tcp_status verified)
  show_scene.py, compare_photos.py, show_tbd.py, block1_kinematics.py, setup_assets.sh
tests/                      pytest (instrument, scene, simulation, faults, live I/O)
docs/
  instrument_kinematics.pdf the instrument kinematics spec (O. Abdelshafi Mohamed, Nov 2026)
  images/                   README images
results/sim/                committed simulation outputs (videos, plots, summaries, fault table, scene renders)
results/cache/              (not committed) controllers, plans, fake-controller workdir: regenerated
third_party/                (not committed) Nova 2 URDF / meshes, fake Nova 2 controllers: scripts/setup_assets.sh
```

---

## Tests

```bash
.venv/bin/python -m pytest -q
```

| file | covers |
|---|---|
| `test_instrument.py` | the PDF kinematics: product of transforms = closed form (eqs. 32-37), the PDF's numeric tips (eqs. 38-39), zero-angle transforms, the 180 deg mount relation (eq. 42), joint axes, shaft direction |
| `test_scene.py` | the measured rig, sanity checks, nothing above the frame plate but the load cells; scene tips = planning kinematics, swap start / goal reachability, shaft segments, clearances, the TBD list |
| `test_sim.py` | pFaces = numpy controllers, the plan's checks, the runtime on simulated arms, the wrist monitor, the fake controllers following ServoJ |
| `test_faults.py` | on the **simulated arms**: every fault scenario ends safe and finishes the swap; the expected monitor fires; feedback / schedule monitors; the plan clock; frozen feedback judged on the true state; NaN fails every monitor and is never streamed (the fake-controller fault results come from `run_sim.py --inject all`) |
| `test_live.py` | packet parsing, read-only dashboard (state-changing commands refused), the motion port never opened, the live monitors on the fake controllers |
| `test_hardware.py` | registration fit (rotated base recovered; a mirrored pole rejected and named), base yaw in the kinematics, the real-arm gates, the real path refusing a disabled arm, teaching on the fake controllers, the tip check |

Tests that need pFaces, the fake controllers, MuJoCo or the Nova 2 meshes are skipped when those are not installed
(the plan / runtime tests in `test_sim.py` and `test_faults.py` need pFaces).

---

## Known issues and open questions

1. **The model's world frame is mirrored relative to the lab (open, needs an answer).** The config defines O at the
   front corner on the knife side, with x toward the gripper arm, y toward the back and z up. That is a
   right-handed frame, so seen from the front the knife arm is on the **left**. The photos put the frame 15 cm from
   the **right** edge and the camera pole to the left of the frame, so the renders are the mirror image of the rig.
   Which fix is right depends on which physical arm holds the knife. The fork names the knife arm "right"
   (192.168.5.2) but never says from which side "right" is seen.
   - If the knife is on the left as seen from the front: only the frame / pole positions were measured from the
     other edge (frame at x = 240, pole at x = 250).
   - If the knife is on the right as seen from the front: the world frame needs y toward the front (or x and y
     swapped), and the base positions follow.
2. **Base positions are estimates** (y = 600 mm from the sanity checks; TBD registration). In the teleop start pose
   (not used by the swap) the model's shafts touch (-1.4 mm); this is tied to that estimate.
3. **8 mm tip allowance, `leader_delay` 8 s, and the planning band 40 mm further toward the front:** kept until the
   lab-day tip check, then they tighten (see the sweep above).
4. **The arms mostly take turns** (see [Why the arms mostly take turns](#3-two-arm-planning-nova2scotsplanpy)).
5. **The fake controllers' feedback** is not tick-aligned with the 50 Hz loop, so the measured tip speed steps
   between 5 and 10 mm/s in the plots. This comes from the fake, not from the motion.
6. **Not simulated:** the load-cell force (monitor 1) and the depth camera / sponge estimate (monitor 7). Both
   monitors exist, and their logic was tested in rob8501_safe_teleop (this group's earlier, private teleoperation
   project, the source of the safety layer). They cannot fire in these runs: there is no force sensor or camera
   model yet.
7. **Wrist read-back has no validity flag upstream:** angles read 0 before the first CAN frame, and the stamp is the
   send time. `wrist_age` and the calibration message are the only checks available.

8. **The live dry run has not run on the lab arms yet.** Prerequisites for `--robots lab`:
   - the lab network with the arms at the config IPs (right 192.168.5.2, left 192.168.5.1);
   - both arms enabled by the operator;
   - the fork's instrument nodes running (e.g. its teleop launch with `right_instrument:=knife
     left_instrument:=locked`), with ROS 2 Humble sourced in the same DDS setup.

---

## Build history (blocks)

Each block was built, tested and pushed separately (`git log`).

| block | what | key outputs |
|---|---|---|
| 1 | instrument kinematics from the PDF; CAD tips vs earlier measurements; tip-error allowance | `nova2scots/instrument.py`, `scripts/block1_kinematics.py` |
| 2 | MuJoCo scene: Nova 2 URDF meshes, PDF instruments, the measured rig, overlays, photos comparison | `scripts/show_scene.py`, `results/sim/scene_*.png` |
| 3 | task (a) swap: synthesis, planning, real-time execution through the safety runtime on fake Nova 2 controllers, video + summary | `scripts/run_sim.py`, `results/sim/swap/` |
| 4 | fault injection: 5 scenarios, feedback and schedule monitors, shared plan clock, fault table | `run_sim.py --inject`, `results/sim/faults/`, `results/sim/fault_table.md` |
| 5 | live robot / instrument I/O, dry run: read-only arm reader, wrist read-back, live monitors | `scripts/run_live.py`, `nova2scots/live.py` |
| 6 | the real-arm path, like the Franka setup (plan and check offline, stream to the robots): base registration by touching rig points, tip check, base yaw in the kinematics, checked slow move to the start, `--hardware` with all gates, `--rehearse` on the fake controllers | `scripts/teach_points.py`, `scripts/check_tcp.py`, `run_sim.py --hardware / --rehearse --goto-start` |

Some design notes from the blocks:
- The right arm's 2026-10-09 calibration was a **gripper** tip (5.2 mm from the CAD gripper tip, 19.9 mm from the
  CAD knife tip), so it is not used.
- The left CAD tip matches the "box turned 180 deg about flange z" hypothesis to 5.2 mm.
- The wrist moves the knife tip 0.78 mm/deg (gripper 0.37 mm/deg). This is why the live angles are always used.

---

## Safety rules of this repository

- **Dry run is the default everywhere.** `safety.dry_run: true`.
- **Real arms:** `run_sim.py --hardware` refuses unless all of these hold:
  - both tips are verified (`scripts/check_tcp.py`);
  - both bases are registered (`scripts/teach_points.py`);
  - the arms are enabled by the operator (nothing is enabled from here);
  - the wrist read-back and calibration are present;
  - the operator types the confirmation phrase.

  It moves the arms to the start only along a model-checked path. It streams through the full safety runtime, and
  restores each controller's SpeedFactor on exit. Faults are never injected there.
- **Rehearsal:** `--rehearse` runs exactly that code path against the fake controllers and a fake wrist.
- **The live I/O never sends:** it never opens the motion port, its dashboard helper allows only read-only queries,
  the fake wrist publisher only ever runs on its own ROS domain (87, localhost only), and
  nothing is published to the instruments.
- **Every tip command to the fake / real controllers (and in the live dry run) is capped** at 10 mm/s per axis,
  whatever the filter computed. The simulated tip plants (`--robot sim`) have no cap.
- **Hardware e-stop:** the e-stop remains the real safety device in the lab.

---

## Sources, credits and licences

| source | author | what is used | link |
|---|---|---|---|
| dual_franka_bridge_latest | Malak Mansour | the SCOTS/pFaces -> robot pipeline idea: synthesize, plan offline, retime, validate, replay both arms on one clock | https://github.com/Malak-Mansour/dual_franka_bridge_latest |
| nova2-dual-arm-teleop | Omar Abdelshafi Mohamed | Nova 2 + instrument stack (robot I/O, instrument CAN drive) | https://github.com/omar8ahmed9/nova2-dual-arm-teleop |
| nova2-dual-arm-teleop (fork, branch `in_progress`) | giakhuyendihoc | kinematics/IK, ServoJ streaming, **fake Nova 2 controllers**, calibration tools, `instrument_state.py` (wrist read-back) | https://github.com/giakhuyendihoc/nova2-dual-arm-teleop/tree/in_progress |
| Forward Kinematics of the Dual-Arm Surgical Instruments (PDF, Nov 2026) | Omar Abdelshafi Mohamed | flange-to-tip kinematics (`nova2scots/instrument.py`) | [`docs/instrument_kinematics.pdf`](docs/instrument_kinematics.pdf) |
| pFaces / pFaces-SymControl (gb_fp kernel) | M. Khaled, M. Zamani | symbolic controller synthesis (kernel MIT; the pFaces binary under its own licence) | https://github.com/mkhaled87/pFaces-SymControl |
| Nova 2 URDF + meshes (dobot_rviz) | Dobot | arm bodies in the viewer; **not committed** (no licence), fetched by `setup_assets.sh` | https://github.com/Dobot-Arm/DOBOT_6Axis_ROS2_V3 |
| rob8501_safe_teleop | this group (ROB8501) | safety filter, monitors, supervisor, planner, simulation modules (copied with provenance notes in each file) | private |

The davinci_instrument_control / console_vision packages upstream carry Apache-2.0 notices, which are kept with any
file taken from them. The other upstream code has no licence (all rights reserved by its authors). **This repository
stays private; ask the authors before sharing it or making it public.**

---

## Glossary

| term | meaning |
|---|---|
| SCOTS | a method and tool for *symbolic control*: the continuous system is abstracted onto a grid, and a controller is synthesized on the grid with a proof that it keeps the real system safe |
| pFaces | a parallel (OpenCL) engine that runs SCOTS-style synthesis kernels fast on GPU/CPU |
| safety controller / safe set | the cells from which the tip can be kept out of every keep-out forever, and the inputs that do it |
| reach-avoid | reach a goal set while avoiding obstacles (here also obstacles moving over time: space-time) |
| inflation | how much each keep-out is grown so the proof holds for the real tip (tip error, camera pose error, cell size, one step) |
| plan time / run time | the planner's 12.5 s schedule / wall-clock time of a run (x 2.4 on the fake controllers, plus pauses) |
| lane | a band of constant y that a tip travels in |
| rob8501 | rob8501_safe_teleop: this group's earlier (private) safe-teleoperation project; the safety layer comes from it |
| tip error allowance | how far the real tip may be from the computed tip (8 mm with CAD, 3 mm once verified) |
| ServoJ | Nova 2 streaming command: go to these joint angles within t seconds (here t = 0.02 s at 50 Hz) |
| TCP | tool centre point, here the instrument tip |
| fake Nova 2 controllers | a program from the teleop fork that speaks the Nova 2 TCP protocol (dashboard, motion, feedback) on 127.0.0.2 / .3 |
| plan clock | the one schedule time both arms follow; it stops when either arm stops |
| HOLD / RETRACT / DEGRADED | supervisor modes: stop and hold, move up then hold, slow down |
