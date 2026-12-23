# Development notes (historical)

> This is the project README as it grew during development (10 November to 1 December 2026). It records decisions and
> early results and is partly outdated: for example it describes a 5 mm grid and planners that were later removed.
> The current description is the top-level `README.md` and `docs/final_report/final_report.pdf`.

**Two Dobot Nova 2 arms carrying da Vinci surgical instruments: one holds a knife, the other a gripper. They move
together, autonomously, above a sponge on a force-sensing setup. Formally synthesized SCOTS controllers keep them safe,
and runtime monitors plus a supervisor check the assumptions those controllers make.**

![Task (a), the side swap, on the fake controllers (render from before the 2026-11-11 layout correction)](docs/images/block3_t15.jpg)

| | |
|---|---|
| **Status (2026-11-10)** | Blocks 1-6 (the build steps, see [Build history](#build-history-blocks)) built and tested in simulation, dry run and rehearsal: instrument kinematics, simulation scene, the swap task through the full safety runtime on fake Nova 2 controllers, fault injection (5 scenarios, all end safe), live robot/instrument I/O in **dry run** (reads the arms and wrists, sends nothing), and the **real-arm path** (base registration by touching setup points, tip check, checked move to the start, `run_sim.py --hardware`), rehearsed on the fake controllers and waiting for the lab-day measurements before its first real run. The live dry run has been tested on fake controllers and a fake wrist publisher only, **not yet on the lab arms**. Not exercised in these simulations: the load-cell force and depth-camera monitors (no force or camera model yet) |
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

Two robot arms work on the same small object, an 8.4 x 7 x 2 cm sponge, with long thin instruments: a knife on the right
arm and a gripper on the left. Each arm must stay out of the fragile setup around the sponge (load cells, frame,
camera, camera pole), must not push deeper into the sponge than allowed, and the two arms must never hit each other:
neither the tips nor the 40 cm exposed shafts.

Instead of hand-tuned safety margins this project uses **correct-by-construction control**:

1. **Each arm gets a safety controller synthesized by SCOTS** (symbolic control; here computed on the GPU/CPU by
   pFaces, with a numpy implementation as a fallback and cross-check). The tip workspace is cut into 5 mm cells. The
   controller lists, for every cell, the tip velocities that are *proven* to keep the tip out of every (enlarged)
   keep-out forever, under a bounded tracking error. The command delay is handled by filtering the delay-predicted
   tip, and braking sets the size of the slow zone above the sponge. A run-time **safety filter** passes on the
   commanded velocity when it is certified and otherwise replaces it with the nearest certified one.
2. **The two arms plan collaboratively** (since 2026-11-25, every task; as in the Franka project's cooperative game).
   Every 0.1 s both arms propose inputs certified by their own SCOTS controller, and ONE joint pair is chosen that keeps
   tips and shafts apart. There is no fixed leader: on a conflict, right of way is elected (the arm closest to its
   target) and the other arm makes way. The task's own order (e.g. the gripper holds before the knife slices) is kept
   by rendezvous points only.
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

*The renders (left) next to photos of the setup (right), from before the correction: they showed the model's setup
mirrored relative to the lab. Corrected 2026-11-11 (the knife is on the LEFT seen from the front; to be confirmed
in the lab). See [Known issues](#known-issues-and-open-questions). The renders in this README are from before the
correction and are regenerated when a display is available.*

| item | what | numbers (config `task.*`, measured Nov 2026 unless marked) |
|---|---|---|
| arms | 2 x Dobot Nova 2 (6 DOF), on stands either side of the sponge table, bases ~98 cm apart | base positions are **estimates** (TBD registration) |
| right instrument | da Vinci instrument with a **knife** glued into the jaws | yaw-to-tip link e = 26.6 mm |
| left instrument | da Vinci **gripper** | e = 9.6 mm |
| instrument kinematics | flange -> housing -> 571.5 mm shaft -> roll / pitch / yaw wrist -> tip (PDF by O. Abdelshafi Mohamed, `docs/instrument_kinematics.pdf`) | wrist limits roll 300, pitch 65, yaw 87.5 deg |
| instrument drive | CAN motor boards driven by the fork's `davinci_instrument_control` nodes; wrist read-back on `/instrument/<arm>/joint_states` | |
| sponge table | 60.5 x 51 cm (ruler, 2026-11-13) | world origin O at its front corner on the knife side |
| frame ("force sensor") | flat black plate, 22.5 x 19 cm, 3.2 cm thick, with an open window | 15 cm from the right (gripper-side) table edge, 17 cm from the front |
| load cells | 8 bar load cells, a 5.3 x 5.7 x 1.4 cm pair per side, holding the sponge edges; their exposed parts are **keep-outs** | on the plate: z = 3.2-4.6 cm |
| sponge | 8.4 x 7 x 2 cm: orange on top, thin yellow below (split to measure) | on the load cells: bottom z = 4.6 cm, top z = 6.6 cm; d_max = 16 mm (see the depth limit below) |
| camera | two-cylinder camera unit at the top of the pole behind the frame, looking down at the sponge | underside z = 43 cm (ruler); its size and the pole height are estimates from a photo |
| robot bases | Nova 2 bases on their own tables, either side of the sponge table | 98.7 cm apart, centre to centre (ruler); positions settled by registration |

**World frame** (`config/params.yaml`, top comment): origin O at the front corner of the sponge table on the knife
side, on the table top; **x** along the front edge toward the gripper arm, **y** toward the back (camera pole),
**z** up. Seen from the front, the knife arm is on the left and the gripper arm on the right. The base yaws come from
the registration (`teach_points.py`); until then they are assumed parallel to the world.

### Model geometry (simulation scene)

![Scene: overview](results/sim/scene_overview.png)

`scripts/show_scene.py` draws the scene. It shows both Nova 2 arms from Dobot's URDF meshes, both instruments as the
PDF chain, the sponge layers, the load cells, the frame plate, the table, the stands and the camera pole and camera.
Optional overlays show the inflated keep-outs, the speed zones and the workspace. It also prints sanity checks
against hand measurements: tip -> O distances, the instrument box spacing and the exposed shaft length.

| front | top | setup with keep-outs |
|---|---|---|
| ![front](results/sim/scene_front.png) | ![top](results/sim/scene_top.png) | ![setup](results/sim/scene_setup_overlays.png) |

---

## The tasks

**Task (a), the side swap (built).** World coordinates in mm, all at z = 150, i.e. 6 cm above the sponge top:

| tip | start | goal |
|---|---|---|
| knife (right arm) | (265, 325, 140) | (355, 340, 140) |
| gripper (left arm) | (355, 325, 140) | (265, 290, 140) |

The tips start side by side, 90 mm apart in x, and exchange their x positions. The gripper also ends 35 mm further
forward (y = 290) and the knife 15 mm further back (y = 340). Their goals therefore lie in two **lanes**, bands of
constant y, 50 mm apart. An exact exchange in one lane would cross the shafts. The planner reaches a 10 mm goal box,
then a certified final approach takes each tip to its exact goal. The wrists
stay straight, and the wrist monitor checks that they do. The task is hard because the tips pass close to each other
while the 40 cm shafts cross above the setup.

**Task (b) (later):** cutting / grasping the sponge, using the certified depth into the sponge and the load-cell
force monitor.

---

## How it works

```mermaid
flowchart LR
    CFG[config/params.yaml<br/>geometry, timing, errors] --> SYN[SCOTS safety synthesis<br/>per arm: pFaces or numpy]
    CFG --> PLAN[collaborative planning<br/>joint action pairs, elected right of way]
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
| state | tip position, 5 mm cells over the workspace box (x 240-430, y 180-350, z 55-170 mm, world): 32,760 cells per arm |
| inputs | tip velocity per axis in {-30, -20, ..., 30} mm/s (343 inputs), held for delta = 0.1 s |
| model | p(k+1) = p(k) + delta (u + w), with tracking error \|w\| <= w_max = 8 mm/s per axis |
| keep-outs | frame plate, load cells, camera pole, camera body, depth limit in the sponge, reach limits; **inflated** by tip error + camera pose error + cell size + one 0.1 s step at the zone speed (reach keep-outs: cell + one step) |
| speed zones | 30 mm/s free, 20 mm/s above the sponge, 10 mm/s in the sponge |
| result | the maximal safe set (fixed point) and, per cell, the certified inputs. Right arm: 18,410 safe cells, left: 20,547 (pFaces = numpy, bit for bit: 0 mismatching pairs checked on every synthesis) |
| tools | pFaces kernel `gb_fp.cmem` (~2 s per arm), checked bit for bit against the numpy fixed point; without pFaces the numpy result is used |

Inflation with the current 8 mm tip allowance (`config.derived`):
- **keep-outs:** 8 (tip) + 5 (camera pose) + 5 (cell) + 30 mm/s x 0.1 s = **21 mm**;
- **depth limit:** 8 + 5 + 5 + 10 mm/s x 0.1 s = **19 mm**. With the 20 mm sponge (2026-11-13) d_max must stay
  below 17 mm (3 mm above the load cells under it), so d_max = 16 < 19: **no cutting depth is certified** with the
  CAD tips (2 mm with verified 3 mm tips). That is safe, not an error: the inflated depth limit then reaches above the
  sponge top and the tips cannot enter it (the swap never does). Cutting (task b) needs a thicker sponge or smaller
  error terms;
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

### 3. Two-arm planning (`nova2scots/coop.py`, `nova2scots/routes.py`, checks in `nova2scots/plan.py`)

**Collaborative, for every task** (user 2026-11-25: "everything collaborative, a fixed leader / follower was a
mistake"), after the Franka project's cooperative game:

- **Routes:** each arm has its own target points, built from the task section (swap: start -> goal; side cuts: the passes,
  grip points, retreat and regrip paths; probe: the points and assist positions). Rendezvous tags keep only the task's
  own order: the gripper holds before the knife slices, the knife is out (or through) before the gripper lets go, the
  gripper assists while the knife probes. Contact segments (pressing, blade in the sponge) are marked.
- **Every 0.1 s:** each arm's candidates are the inputs ITS safety controller certifies at its tip (<= 20 mm/s per axis,
  <= 30 mm/s 3D, acceleration <= 100 mm/s^2), ranked toward its target (straight line; if that game stalls, the plan is
  made again with a cost-to-go field per arm around the other arm's current tip and shaft). ONE joint pair is chosen
  by a shared cost: the cheapest pair keeping tip-tip >= 46 + `tip_buffer` mm and the shafts >= 20 + `shaft_buffer` mm
  (`coop_defaults`; 24 / 10 mm for the swaps = the runtime's schedule slack, 2 / 2 mm for the cuts).
- **Right of way is elected, never fixed:** when the arms are about to conflict (next step, or within 1.5 s if both
  went straight to their targets), the moving arm closest to its target leads (an arm in contact leads over one that
  is not; an arm that is waiting cannot lead) until it reaches its target point. The other makes way: a temporary target
  off the leader's way, clear by tips AND shafts, where it may stand still; an arm with its blade in the sponge can
  only slide back along its own cut. No safe pair: both hold; a stall of 3 s: another way out, then the roles flip.
- **Checks** before anything is streamed (unchanged): tip-tip >= 46 mm, shaft-shaft >= 20 mm, shafts vs pole and
  camera, keep-out margins, IK and joint limits (> 5 deg margin), and **every planned input certified by that arm's
  safety controller** at every 0.1 s sub-step. A failed check means nothing is streamed.

- **`coop.pairs: scots` (2026-12-18, user: "joint safety on relative position. SCOTS certifies and chooses the moves.
  Only if the robots get stuck, the right of way rule steps in"):** a third SCOTS controller, `nova2scots/relative.py`,
  on the tips' relative position d = right - left (input v = u_right - u_left, disturbance 2 w_max, safe = the two
  instruments' chains (`tools.bodies`) >= threshold + `tip_buffer` apart; 2.5 mm cells, pFaces checked bit for bit
  against numpy; cached as results/cache/controllers/relative_<hash>.npz). Each arm offers up to `coop.rel_candidates`
  (40) of its own certified moves; only pairs whose v the relative controller allows at d are taken, the one with the
  most progress whose shafts and real tool gap hold. The conflict election is off; right of way (closest to its target
  point) only after `flip_after_s` with nothing moving. A pivoting tool's chain is the shaft line through its port at
  `rcm.arms.<arm>.nominal` (else its start orientation; a held blade at `blade.nominal`). On in task_setups/rope_cut
  and wax_layers only; the main tasks keep the elected right of way.
  2026-12-19 (wax_layers, the two tools working at the same time): with pairs: scots, "stuck" is no progress toward
  the targets for `flip_after_s` (two arms giving way by a cell and back are stuck too); the arm "closest to its goal"
  is the one with the least route length to its next barrier (a sync target point), and it keeps the right of way until
  it is there; the other goes back where it waits (its route's start) meanwhile, and target points marked `keep` (work:
  sweep rows, cut approach) are never skipped when it rejoins. The real tool gap (`tools.gap_pairs`) draws a held
  blade (rcm.arms.<arm>.blade) as blade + shaft, not a straight tip-to-port line.
  2026-12-19 (wax_layers, "overlap more instead of waiting"): one-sided orders between the arms, besides the barriers
  (sync): a target point with `mark` records its tag when reached (nobody waits); an arm at a point with `after` waits
  there until the other arm has reached its point marked with that tag. The goal of the "closest to its goal" rule is
  now the next target point with a sync, mark or after; `rejoin` never skips such a point. wax_layers (`layers.sweep:
  across`) uses them instead of its phase barriers, with the nozzle sweeping columns ahead of the knife: plan 185.5 ->
  132.8 s, right of way elected 7 -> 1 times.
  2026-12-19 (wax_layers, "dentist" suction asked: the nozzle sucking right beside the blade through the whole cut):
  not possible with this setup. The relative controller keeps the instruments >= 29 mm apart (20 + tip_buffer 9), so
  the tips are >= ~37 mm apart, against a 44 mm wax. Behind the blade (-x, the cut wax) the nozzle's shaft, leaning
  back to its robot at +x, crosses the knife: body gap -4..15 mm (scratch_rcm/nozzle_port_scan.py). The best
  reachable nozzle port, (440, 140, 300), gives 23 mm at 40 mm behind. A slice toward -x (nozzle trailing on +x,
  shafts diverging: 22-27 mm at 30-35 mm) needs the blade's edge facing -x: wrist roll ~150 deg, its limit. Strips are
  now cut high y first (`task.wax.first_strip: "+y"`): the blade's heel at the rim, then at the centre.
  2026-12-20 (wax_layers, "make the wax wider and move the stand and ports"): the main overlay is now an 80 mm wax
  (stand 92 x 92, top z 86; ports knife (240, 260, 240), nozzle (480, 140, 280)) in four strips along x
  (`first_strip: "-x"`, `geometry.wax_strip_axis`), with `layers.sweep: trail` (`routes._wax_trail_routes`): the knife
  draws its flat blade (edge +y) across the wax toward +y, and the nozzle sweeps the strip behind it at the blade's
  speed while it is still cutting, the shafts leaning apart. Plan 320 s, 0 uncertified, run NOMINAL; the nozzle is
  behind the blade (~50 mm) for 10 % of the slicing time. That is the ceiling: the tips are >= ~42 mm apart, so on a
  chord c it can follow for c - ~42 mm. Faster sweeps (no certified pair left: du_max 10 mm/s per step), diagonal
  zigzag legs (no straight candidate left) and an earlier join were all worse. The 44 mm design is kept in
  params_wax_layers_small.yaml.
  2026-12-20 (wax_layers, "why does the knife wait away while suction is happening"): the knife no longer parks
  until the nozzle is done; it goes back around the -x rim (`layers.knife_back: around`, `back_s`, `back_z`) and
  waits only for the task's order (a strip once the one above is clean). `coop.tip_buffer` 0 (it was 9, i.e. a 29 mm
  relative-controller spec carried over from the rcm setup; agreed: 20). Nozzle sweep 20 mm/s, its way in
  20 mm/s (`approach_step`: at 30 the executed tip fell behind the plan, DEGRADED). Plan 320 -> 255 s, right of way
  12 -> 4, 17-20 -> 8-12 s between slices, run NOMINAL. At 20 mm the relative controller lets the nozzle to ~35 mm
  behind the blade's tip (real gap ~27: monitors.tool_separation_R 4 mm and the 2.5 mm cells); executed 42-49 mm.

Results (2026-11-25, all checks passed): swap 21.3 s plan with both arms moving 16.1 s, right of way knife -> gripper ->
gripper -> knife (T9's grip point moved 3 mm to the front so the gripper shaft clears the pencil by 25.5 mm); every task in [the collaborative results table](#collaborative-planning-results-2026-11-25).

The earlier planner (until 2026-11-25) was prioritized space-time reach-avoid: the knife planned first in 3D and held
`leader_delay` = 8 s at its start, the gripper planned in 4D around the knife's occupancy (`plan.ReachProblem`, still
in the code, unused); the cutting tasks had scripted timing (`probe.side_cut_paths`).

**Reach margin** (in every run summary): the highest lift at which the same plan still passes every check (what
`--first-run` can use), the distance of the planned tips to the reach keep-outs, and the joint margins. For the
current plan:
- lift +50 mm;
- reach keep-outs: knife 99.4 mm, gripper 55.2 mm;
- min |J3| 71° / 63° (limit 15°), J5 at least 19.5° from singular (limit 10°), condition number at most 34
  (limit 60).

**How the targets were chosen:** `scripts/propose_targets.py` shifts the whole swap pattern, plans and checks each
candidate, and ranks them by lift. At the first targets (sponge + (−45, +55, +60)) the first run could lift only
+10 mm, because the knife arm runs out of reach above about z = 175 mm on the far (gripper) side. The pattern moved
40 mm toward the knife side and 10 mm down is the best candidate, with the full +50 mm.

**If the registered bases are much closer** (y ≈ 465 mm, as the hand-measured tip distances suggest), no target
position works with the current tool orientation. Tilting the held orientation about the flange y-axis (knife −,
gripper +; `arms.<arm>.tool_tilt_deg`) makes the swap reachable again. `propose_targets.py --base-y 465 --tilt` ranks
those candidates ([`results/proposals/targets_base_y_465_tilt.md`](results/proposals/targets_base_y_465_tilt.md)).
The best one tilts the tools 10° and moves the swap 60 mm toward the gripper side; it lifts +60 mm, with tips at
least 70 mm and shafts at least 38.7 mm apart.

**Why the earlier swap mostly took turns** (prioritized planner, until 2026-11-25): with a fixed leader the knife
waited 8 s (`leader_delay`) and only about 2 s of the 12.5 s plan had both arms moving. The collaborative planner has
both arms moving for most of the swap (16.1 of 21.3 s).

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
- **HOLD:** nothing streamed; the position-controlled Nova 2 holds. One exception: the **separation retreat**. If an
  arm is held only because the tips are too close (no other monitor failing), it moves slowly straight away from the
  other tip, with a certified input; the predictive gate lets through only commands that open the gap. Without it,
  two arms held at 49.1 mm against a 49.2 mm threshold would wait forever.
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
| **10 mm/s tip speed (3D)** | `safety.hardware_speed_cap`: every command to the fake / real controllers and in the live dry run; **5 mm/s** in `--first-run` |
| 10 mm/s | DEGRADED cap |

The hardware cap limits the 3D tip speed. It is not applied by the simulated tip plants (`--robot sim`).

**Stretched schedule:** on the fake and real controllers both schedules are stretched so that the plan's fastest tip
speed (28.3 mm/s), plus 20 % headroom for the position feedback, fits under the cap. That is ×3.4, so the 13.5 s plan
runs in about 45 s (×6.8, about 90 s, in the first run).

**Why slowing down is still covered by the proofs:** the plan follower asks for at least one input-grid step
(10 mm/s) per axis, because the SCOTS filter snaps requests to its certified 10 mm/s grid. The robot I/O then scales
the certified input down to the cap. Slowing down changes the executed velocity by at most 4.2 mm/s per axis at the
10 mm/s cap and 7.1 mm/s at 5 mm/s. Both are within the tracking error the certificate already covers
(w_max = 8 mm/s). A slower cap would not be covered and is refused.

"Full speed" in the fault scenarios means the cap.

**Two clocks.**
- *Plan time* runs from 0 to 13.5 s. It is the planner's schedule, and the fault windows in the config use it.
- *Run time* is wall-clock time on the fake controllers: plan time × 3.4, plus any time the plan clock was slowed or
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
3. `--rehearse`, then the first run `run_sim.py --task swap --first-run --hardware --goto-start`, then the normal run
   without `--first-run`.

**Fault injection:**

```bash
.venv/bin/python scripts/run_sim.py --task swap --inject arms_converge     # one scenario
.venv/bin/python scripts/run_sim.py --task swap --inject all --no-viewer   # all five + results/sim/fault_table.md
```

Options: `--no-viewer`, `--no-video`, `--robot sim` (simulated tip plants instead of the fake controllers, faster
than real time; no hardware speed cap), `--backend auto|pfaces|numpy` (default auto: pFaces when installed). Edit
`config/params.yaml` and rerun; the controllers and the plan are
recomputed only when the values they depend on change.

**The scene and the setup:**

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

### Collaborative planning results (2026-11-25)

`scripts/run_sim.py --task <task> --demo N` on the fake Nova 2 controllers (real-time ServoJ stream, the demo speed cap), every task planned collaboratively. Earlier = the same task with the earlier planner (fixed leader for the swaps, scripted timing for the cuts; commit 421e236). Time = task time; tips / shafts = closest executed distances (mm; limits 46 / 20).

| task | earlier: time · tips · shafts | collaborative: time · tips · shafts | both arms moving (plan) | right of way elected | monitor holds |
|---|---|---|---|---|---|
| [T1 swap ×4](results/sim/swap_demo4/summary.md) | 44.7 s · 72.8 · 31.3 | 66.6 s · 69.0 · 42.6 | 16.1 of 21.3 s per leg | 4 (knife 2, gripper 2) | 0 |
| [T1.2 around](results/sim/t1_2_demo1/summary.md) | 23.8 s · 81.8 · 40.9 | 27.8 s · 78.0 · 41.6 | 19.0 of 28.2 s | 4 (knife 3, gripper 1) | 0 |
| [T2 probe](results/sim/probe_demo1/summary.md) | 77.6 s · 64.8 · 56.8 | 74.3 s · 87.3 · 79.3 | 9.9 of 74.5 s | none needed | 0 |
| [T3 cut + remove](results/sim/cut_demo1/summary.md) | 133.8 s · 50.9 · 42.9 | 108.4 s · 53.0 · 45.0 | 19.9 of 108.7 s | none needed | 0 |
| [T4 sponge moves](results/sim/t4_demo1/summary.md) | 15.9 s · 72.8 · 33.3 | 25.5 s · 69.3 · 42.5 | 16.1 of 21.3 s | 4 (knife 2, gripper 2) | 0 |
| [T5 press beside](results/sim/t5_demo1/summary.md) | 67.5 s · 53.1 · 45.1 | 70.9 s · 50.1 · 42.1 | 10.9 of 71.3 s | none needed | 0 |
| [T6 press + saw](results/sim/t6_demo1/summary.md) | 99.4 s · 57.5 · 49.5 | 103.8 s · 58.4 · 50.4 | 11.5 of 104.2 s | none needed | 0 |
| [T7 knife side](results/sim/t7_demo1/summary.md) | 94.9 s · 69.4 · 23.5 | 118.8 s · 57.4 · 24.9 | 73.5 of 118.6 s | 17 (knife 9, gripper 8) | 1 hold, 0.5 s |
| [T8 press + slice](results/sim/t8_demo1/summary.md) | 64.6 s · 50.5 · 42.5 | 68.5 s · 51.0 · 43.0 | 10.6 of 68.9 s | none needed | 0 |
| [T9 pencil obstacle](results/sim/t9_demo1/summary.md) | 90.9 s · 56.4 · 31.3 | 105.9 s · 52.7 · 43.2 | 39.6 of 105.7 s | 7 (knife 3, gripper 4) | 1 hold, 0.5 s |

The cutting tasks rarely need an election: the task order (rendezvous) already keeps the arms apart, and one arm holds the sponge while the other cuts. Both arms still move together on the transfers. The two short holds (T7 shaft-shaft, T9 shaft-pencil, 0.5 s each) are the predictive shaft gate firing near the 4.5 mm buffer; both runs recovered and finished.


### Nominal swap (fake Nova 2 controllers, real time; knife-left setup, estimated bases, 2026-11-11)

Files: [`results/sim/swap/`](results/sim/swap/): [summary](results/sim/swap/summary.md),
[clearances](results/sim/swap/clearances.png), `servoj_commands.txt`. The video is regenerated when a display is
available: the lab PC's desktop session had ended, and offscreen rendering (EGL) does not work on this PC.

| | result | limit |
|---|---|---|
| task time | 44.5 s (13.5 s plan × 3.4 under the 10 mm/s tip-speed cap) | |
| final error to the goals | knife 1.2 mm, gripper 0.8 mm | |
| tip-tip, minimum | 70.7 mm | 46 mm |
| shaft-shaft, minimum | 35.2 mm | 20 mm |
| shaft to camera / pole | 39.8 / 137.2 mm | 20 mm |
| tip to the real keep-outs | >= 85 mm (each keep-out listed in the summary) | > 0 |
| supervisor / monitors | NOMINAL throughout, no monitor failures; the SCOTS filter changed no command | |
| ServoJ commands streamed | 4,736; late control ticks 0 | |

**First-run preview** (`--first-run`, [`results/sim/swap_first_run/`](results/sim/swap_first_run/)):
- **Lift:** +50 mm fails the re-check, because the raised knife path reaches the arm's reach limit on the goal side.
  +10 mm is the highest lift that passes.
- **Result:** 89.8 s at 5 mm/s; tips 68.8 mm apart at the closest, shafts 35.7 mm; ends 2.5 mm from the goals;
  NOMINAL throughout.

| run t = 4 s | run t = 15 s | run t = 26 s |
|---|---|---|
| ![t4](docs/images/block3_t4.jpg) | ![t15](docs/images/block3_t15.jpg) | ![t26](docs/images/block3_t26.jpg) |

*(Frames from before the 2026-11-11 layout correction.)*

![Clearances over time](results/sim/swap/clearances.png)

### Fault injection (fake Nova 2 controllers, real time)

`scripts/run_sim.py --task swap --inject all` runs five scenarios through the full runtime on the fake controllers,
in real time. The windows are given in plan time in `config/params.yaml` (`faults`) and placed where they matter
most, for example while the gripper passes in front of the knife. For each scenario the run writes a clearance plot
with the fault window shaded and the supervisor modes, and a summary (plus a video when a display is available). The
table for slides is [`results/sim/fault_table.md`](results/sim/fault_table.md).

| scenario | what is injected (plan time -> run time) | detected by | supervisor | reaction | min tip-tip (>= 46) | min shaft (>= 20) | min keep-out (> 0) | swap finished | ends safe |
|---|---|---|---|---|---|---|---|---|---|
| none (nominal) | - | - | NOMINAL throughout | - | 70.7 | 35.2 | 85.0 | 44.5 s | yes |
| unsafe_command | knife driven at the cap into the sponge (plan 0.5-7.5 s -> run 1.7-25.5 s), then at the gripper tip (plan 9-11 s -> run 30.5-37.3 s) | SCOTS filter, schedule, tip_separation | DEGRADED, HOLD (both), RECOVERY | 1.3 s | 49.9 | 34.7 | 24.2 | 80.7 s | **yes** |
| stale_feedback | gripper's robot feedback frozen while it moves toward the knife (plan 5-5.8 s -> run 17.0-19.7 s) | feedback (gripper) | HOLD (gripper), RECOVERY | 69 ms | 70.7 | 35.6 | 85.0 | 47.7 s | **yes** |
| slow_tracking | gripper executes only 50 % of every command (plan 3.75-8.3 s -> run 12.7-28.2 s) | nothing needed (see below) | no change | - | 68.6 | 35.3 | 85.0 | 44.4 s | **yes** |
| missed_deadline | every control tick takes 40 ms, deadline 15 ms (plan 6.25-6.33 s -> run 21.2-21.5 s) | freshness (both) | HOLD (both), RECOVERY | 47 ms | 70.7 | 35.3 | 85.0 | 45.2 s | **yes** |
| arms_converge | both arms driven at each other at the cap, at their closest point (plan 6.7-7.9 s -> run 22.7-26.8 s) | tip_separation (both) | HOLD (both), repeated RECOVERY | 0.96 s | 50.8 | 35.5 | 85.0 | 48.2 s | **yes** |

Clearances are computed on the arms' TRUE positions (for stale_feedback, not the frozen feedback the runtime saw).

"Ends safe" means all of the following:
- every limit above held over the whole run;
- both tips were at rest at the end;
- no retract was pending and no error occurred.

Every scenario also recovered and finished the swap. The reaction time runs from the start of the fault to the first
monitor failure, filter change or mode change.

Notes on three rows:
- **slow_tracking:** on the ×3.4 schedule the plan asks for at most about 8 mm/s, and the half-speed gripper still
  executes about 5 mm/s. Its lag stays under the 12 mm schedule threshold, so no monitor has to act, and the tips stay
  at least 68.6 mm apart. On the faster ×2.4 schedule (before the 3D cap) the same fault tripped the schedule monitor
  after 4.5 s.
- **unsafe_command (1.3 s):** the dive starts far from any keep-out. The SCOTS filter first changes the command
  10.6 s into the run and stops the knife at the edge of the inflated depth-limit box, 24.2 mm above the real limit.
- **Clip images below:** from before the 2026-11-11 layout correction.

| unsafe_command (knife at the bottom of its dive) | arms_converge (both held) |
|---|---|
| ![unsafe](docs/images/fault_unsafe_command.jpg) | ![converge](docs/images/fault_arms_converge.jpg) |
| **stale_feedback** | **missed_deadline** |
| ![stale](docs/images/fault_stale_feedback.jpg) | ![deadline](docs/images/fault_missed_deadline.jpg) |

Per scenario: `results/sim/faults/<scenario>/` (`clearances.png`, `summary.md`, `summary.json`,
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
  geometry.py               setup keep-outs (raw / inflated per arm), workspace, speed zones, base frames
  synthesis.py, controller.py   SCOTS safety controllers (pFaces gb_fp or numpy), certified inputs, cache
  coop.py, routes.py        collaborative planning (joint game) and the per-task routes
  plan.py                   plan checks, plan follower (and the earlier prioritized planner)
  safety_filter.py, monitors.py, supervisor.py, runtime.py   the runtime safety layer
  robot_io.py               simulated arms, fake / real Nova 2 controllers (ServoJ over TCP; real refused)
  sim.py                    tip plant used by the simulated arms (delay, deceleration, tracking error)
  live.py                   live I/O, dry run: arm feedback reader, wrist reader (ROS 2), LiveRobot
  fake.py, fake_wrist.py    fake Nova 2 controllers (third_party), fake wrist publisher (ROS 2)
  simrun.py                 runs a plan through the runtime (plan clock, faults), evaluates it
  faults.py                 fault scenarios, robot-side fault wrapper, assessment, fault table
  registration.py           base registration: fit of each base from touched setup points (right-handed, mirror check)
  reach.py                  reach margin of a plan (highest passing lift, reach keep-outs, joints); target search
  firstrun.py               --first-run: the plan raised (highest lift <= 50 mm that passes everything), half speed
  hardware.py               real arms: checked slow move to the plan start (four candidate paths)
  mjscene.py, render.py, playback.py   MuJoCo scene, offscreen views, video / plots / viewer replay
  clearance.py              tip-tip, shaft-shaft, shaft-pole, shaft-camera, tip-keep-out distances
  vendor/                   Nova 2 kinematics (copied, see the provenance note)
pfaces/gb_fp/               pFaces-SymControl kernel (MIT)
scripts/
  run_sim.py                simulation + fault injection (one command)
  run_live.py               live I/O, dry run
  teach_points.py           base registration at the setup (read only; --write puts the base poses in the config)
  check_tcp.py              lab-day tip check against the PDF tips (--write: tcp_status verified)
  propose_targets.py        swap targets with reach margin (--base-y what-if, --tilt, --write)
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
| `test_scene.py` | the measured setup, sanity checks, nothing above the frame plate but the load cells; scene tips = planning kinematics, swap start / goal reachability, shaft segments, clearances, the TBD list |
| `test_sim.py` | pFaces = numpy controllers, the plan's checks, the runtime on simulated arms, the wrist monitor, the fake controllers following ServoJ |
| `test_faults.py` | on the **simulated arms**: every fault scenario ends safe and finishes the swap; the expected monitor fires; feedback / schedule monitors; the plan clock; frozen feedback judged on the true state; NaN fails every monitor and is never streamed (the fake-controller fault results come from `run_sim.py --inject all`) |
| `test_live.py` | packet parsing, read-only dashboard (state-changing commands refused), the motion port never opened, the live monitors on the fake controllers |
| `test_hardware.py` | registration fit (rotated base recovered; a mirrored pole rejected and named), base yaw in the kinematics, the real-arm gates, the real path refusing a disabled arm, teaching on the fake controllers, the tip check |

Tests that need pFaces, the fake controllers, MuJoCo or the Nova 2 meshes are skipped when those are not installed
(the plan / runtime tests in `test_sim.py` and `test_faults.py` need pFaces).

---

## Known issues and open questions

1. **Setup layout corrected (2026-11-11; confirmed 2026-11-13 by the front photo in the instrument PDF, Figure 1).** The photos showed the model as the mirror image of the
   setup. The answer: seen from the front, the knife is on the LEFT. So the frame (15 cm from the right = gripper-side
   edge) is at x = 240, not 150, and the camera pole at x = 250. The sponge, workspace, swap targets, planning band
   and the base estimates moved with it. Runbook step 6 confirms the layout, and the registration checks it (the
   camera pole point).
2. **Base positions are estimates, and they conflict (registration settles it).**
   - On the corrected setup, the hand-measured tip -> O distances want the bases at y ≈ 465 mm. There, the swap points
     have no IK at the held tool orientation.
   - The config uses y = 575 mm, the smallest that plans, so the model's tip -> O distances are 40-59 mm too long
     (the sanity test is marked as an expected failure until the registration).
   - If the real bases turn out that close, the swap targets or the start orientation must be redefined.
   - In the teleop start pose the model's shafts touch (-1.4 mm). This depends on the bases' relative placement. Until
     the registration, `--goto-start` refuses to start from that pose (a start pose in contact in the model).
3. **8 mm tip allowance, `leader_delay` 8 s, and the planning band 40 mm further toward the front:** kept until the
   lab-day tip check, then they tighten (see the sweep above).
4. **The arms mostly take turns** (see [Why the arms mostly take turns](#3-two-arm-planning-nova2scotsplanpy)).
5. **The fake controllers' feedback** is not tick-aligned with the 50 Hz loop, so the measured tip speed steps in the
   plots. This comes from the fake, not from the motion.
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

9. **Renders and videos** in this README are from before the 2026-11-11 layout correction. The lab PC's desktop
   session had ended, and offscreen rendering (EGL) does not work on this PC. Regenerate with `show_scene.py`,
   `compare_photos.py` and `run_sim.py` (with video) once a display is available, or after `sudo apt install xvfb`
   (then prefix the commands with `xvfb-run -a`).
---

## Build history (blocks)

Each block was built, tested and pushed separately (`git log`).

| block | what | key outputs |
|---|---|---|
| 1 | instrument kinematics from the PDF; CAD tips vs earlier measurements; tip-error allowance | `nova2scots/instrument.py`, `scripts/block1_kinematics.py` |
| 2 | MuJoCo scene: Nova 2 URDF meshes, PDF instruments, the measured setup, overlays, photos comparison | `scripts/show_scene.py`, `results/sim/scene_*.png` |
| 3 | task (a) swap: synthesis, planning, real-time execution through the safety runtime on fake Nova 2 controllers, video + summary | `scripts/run_sim.py`, `results/sim/swap/` |
| 4 | fault injection: 5 scenarios, feedback and schedule monitors, shared plan clock, fault table | `run_sim.py --inject`, `results/sim/faults/`, `results/sim/fault_table.md` |
| 5 | live robot / instrument I/O, dry run: read-only arm reader, wrist read-back, live monitors | `scripts/run_live.py`, `nova2scots/live.py` |
| 6 | the real-arm path, like the Franka setup (plan and check offline, stream to the robots): base registration by touching setup points, tip check, base yaw in the kinematics, checked slow move to the start, `--hardware` with all gates, `--rehearse` on the fake controllers | `scripts/teach_points.py`, `scripts/check_tcp.py`, `run_sim.py --hardware / --rehearse --goto-start` |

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
- **Every tip command to the fake / real controllers (and in the live dry run) is capped** at a tip speed (3D) of
  10 mm/s, or 5 mm/s in `--first-run`, whatever the filter computed. The slow-down is proven to stay within the
  certified tracking error. The simulated tip plants (`--robot sim`) have no cap.
- **Nobody else on the arms:** `--hardware` refuses while any other program is connected to an arm's motion port, any
  teleop / driver / `nova2` shell process runs (any user), or another user's instrument nodes run.
- **First real motion:** always `--first-run` (raised, half speed), then the normal run (runbook step 11).
- **Two people for any arm motion:** one at the PC, one at the e-stops (runbook step 0).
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
| plan time / run time | the planner's 13.5 s schedule / wall-clock time of a run (×3.4 on the fake controllers, ×6.8 in the first run, plus pauses) |
| lane | a band of constant y that a tip travels in |
| rob8501 | rob8501_safe_teleop: this group's earlier (private) safe-teleoperation project; the safety layer comes from it |
| tip error allowance | how far the real tip may be from the computed tip (8 mm with CAD, 3 mm once verified) |
| ServoJ | Nova 2 streaming command: go to these joint angles within t seconds (here t = 0.02 s at 50 Hz) |
| TCP | tool centre point, here the instrument tip |
| fake Nova 2 controllers | a program from the teleop fork that speaks the Nova 2 TCP protocol (dashboard, motion, feedback) on 127.0.0.2 / .3 |
| plan clock | the one schedule time both arms follow; it stops when either arm stops |
| HOLD / RETRACT / DEGRADED | supervisor modes: stop and hold, move up then hold, slow down |

## Lab session 2026-11-13 (status)

- **Setup re-measured with a ruler:** table 60.5 x 51 cm; force-sensor plate 22.5 x 19 x 3.2 cm; load-cell pairs
  5.3 x 5.7 x 1.4 cm on the plate; sponge 8.4 x 7 x 2 cm on the load cells (top z = 66 mm); camera unit at the top of
  the pole, underside 43 cm; bases 98.7 cm apart. Layout confirmed: seen from the front the knife is on the LEFT
  (O. Abdelshafi's PDF, Figure 1, and the user at the table).
- **Bases registered** (`scripts/teach_points.py`, results/registration/20261113-171915): fit to the four plate
  corners touched with each tip: right [-159.6, 618.1] mm, yaw 4.47 deg (rms 2.5 mm); left [818.3, 613.5] mm, yaw
  -0.31 deg (rms 1.7 mm). Registered base distance 978-986 mm vs the ruler's 987. The camera pole position comes from
  the two arms' pole touches. In the teleop start pose the model shafts are now 35 mm apart (were -1.4 mm).
- **Grid fix:** with non-round (registered) arm offsets the float32 grid width could land just under an integer and
  pFaces and numpy counted different grids (caught by the bit-for-bit check). Grid sizes are now counted in float64
  and the upper bound sits eta/1000 past the last cell centre (`synthesis.grid_steps`, `plan.py`).
- **Swap plan: `cross` mode** (both tips move at once on crossing lines, knife over, gripper under): 11.5 s; tips >=
  71.8 mm, shafts >= 32 mm, keep-outs >= 22 mm, 0 uncertified sub-steps. The reach-avoid plan finds no solution with
  the registered bases. All six fault scenarios end safe and every one is detected (`results/sim/fault_table.md`).
- **First run (user decisions):** no lift passes with the registered bases, so the first run is the checked plan at
  its own height at 5 mm/s (`safety.first_run.allow_zero_lift`), setup in place; preview 78.5 s, tips >= 71.6 mm.
  The tips are not verified yet (the knife pivot slipped: rms 8.7 mm): the first runs may use the PDF tips with the
  8 mm allowance (`safety.first_run.allow_cad_tips`); the normal 10 mm/s run still needs `check_tcp.py` PASS.
- **Instrument stack:** `~/nova2-dual-arm-teleop` updated to `in_progress` 29c34bb (Omar's closed-jaw knife
  calibration). The CAN adapter (gs_usb) rejects `restart-ms`: bring it up with
  `sudo ip link set can0 up type can bitrate 500000`.
- **Cutting (task b):** with a 20 mm sponge no cutting depth is certified with CAD tips (d_max 16 < 19 mm).
