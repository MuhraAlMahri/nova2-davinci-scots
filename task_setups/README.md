# Task setups

New task setups built on the main project. Each setup is a folder with:

- a config overlay (`*.yaml`) holding only what differs from `config/params.yaml`, loaded with
  `config.load_setup("task_setups/<setup>/<file>.yaml")`;
- a check script or tests;
- a README.

The main tasks (T1 to T4) and `config/params.yaml` are unchanged by these setups.

| Setup | What it adds |
|---|---|
| [rcm/](rcm/) | Remote centre of motion: each shaft pivots about its skin port, and the SCOTS specification keeps its sideways translation at the port within 5 mm. |
| [rope/](rope/) | A clear silicone box with a black rope inside; both rope ends point up, and the gripper takes hold of one of them. |
| [rope_cut/](rope_cut/) | Builds on both: the box is solid silicone. Each arm has two targets, at 30 mm/s: the knife, pivoting about its port, cuts along the rope while the gripper, holding a rope end at its top, draws it up and back along the cut (only the target points: neither waits for the other, each reaches its targets at its own time). |
| [wax_layers/](wax_layers/) | Builds on rcm: a knife and a suction nozzle remove an 80 mm wax cylinder on a solid stand, layer by layer, each layer in four strips, everything at 30 mm/s. The knife draws its blade across the wax under one strip per pass, the blade held flat while its shaft pivots. Only target points (each slice's and sweep's start and end; the uncut wax is solid for the planner, which finds the way in and out, and the knife's way back to the next strip: no way-back points): the nozzle sweeps each strip right behind the blade while it cuts (it never gets ahead of the blade), and the knife cuts the next strip once the last one is clean; where each stands meanwhile is SCOTS's. SCOTS chooses both arms' moves together; when they get stuck, the one closest to its goal goes first. The earlier 44 mm design: `params_wax_layers_small.yaml`. |
| [tube_cut/](tube_cut/) | Builds on rcm and rope (its solid block, no rope): an 8 mm tube lies front to back on the block's top, half sticking out. The knife makes two straight cuts, one on each side of the tube, only while the gripper holds the tube down: at a backup point near the far end while the knife cuts near the start, then at its start. Only target points (the cuts' ends, the gripper's two holds and its pull-up); where the knife stops while the gripper moves, and the gripper's way around the knife, are SCOTS's. Then the gripper pulls the tube up. 30 mm/s; SCOTS chooses both arms' moves together. |

**Clearances (2026-12-22).** SCOTS keeps every distance by itself; the runtime monitors are only the backup in case
something fails. The two-arm planner (`nova2scots/coop.py`) does not call the monitors: on top of each limit (10 mm to
the camera, pole, plate and obstacles; 7 between the tools' shafts and housings; 20 between the tools) it keeps, from
the robot model, the command delay (3.2 mm) and the braking distance at the planned speed (4.5 mm at 30 mm/s), and 4 mm
for the arm drifting off its planned path from the camera, pole, plate and obstacles (`coop.stop_clear`,
`coop.drift_obstacles`; twice the drift between the tools, `coop.drift_tools`, is off: it leaves the tube unplannable).
The shared geometry and physics are in `nova2scots/clearance.py`.

## Plan at 7.5 mm/s under the 10 mm/s cap (2026-12-24)

The plan runs below the cap so playback can catch up when an arm drifts behind (before, the plan ran at the cap and
lagged): 7.5 mm/s per axis, 8 in 3D (`coop_defaults.u_max`, `speed_3d_max`); the cap stays 10 (`safety.hardware_speed_cap`).

- SCOTS inputs on a 2.5 mm/s grid (`grid.eta_u 2.5`: 0, ±2.5 … ±10 per axis, 729 per arm; was 5, 125).
- Where SCOTS certifies no pair at the plan's speed, an arm may use up to the cap (escape moves next to the edge of the
  relative controller's winning set: one arm standing needs the other at 10 on one axis). The pair search then offers
  ALL of each arm's certified moves, not only its best 40 (also when its best pick is "both stand" while one may go).
- The relative controller is built at the cap (built at 8 in 3D it lost its box corners, then every cell).
- The planner's stopping room is kept for 10 mm/s, the fastest a tip runs while catching up.

| Task | Plan / run at 10 mm/s | Plan / run at 7.5 mm/s | Uncertified | Schedule lag (DEGRADED) |
|---|---|---|---|---|
| rope_cut | 27.5 / 26.1 s | 28.5 / 27.7 s | 0 | none |
| tube_cut | 99.5 / 98.4 s | 111.5 / 110.2 s | 0 | 0.24 s (was ~1 s) |
| wax_layers | 401.7 / 403.0 s | 479.9 / 481.7 s | 0 | 0.36 + 0.22 s (was ~3.5 s) |
| rcm_probe | 32.8 / 32.5 s | 36.6 / 36.5 s | 0 | none |

## Speed: 10 mm/s max (2026-12-23)

Every tip speed is at most 10 mm/s (was 30): the planner's moves, the hardware cap, the moves home and every leg.
SCOTS certifies inputs on a 5 mm/s grid (0, ±5, ±10 per axis; `grid.eta_u 5`, `grid.u_max 10`). With it:

- `model.w_max` 4 mm/s (was 8; TBD, measure on the real arms at 10 mm/s), `filter.smoothing.max_dev` 2 mm/s.
- Reach controllers off (`coop.reach: false`): a 0.1 s step moves ≤ 1 mm, inside its 2.5 mm cell, so no reach
  controller certifies progress; the planner ranks the safety controllers' certified moves.
- The relative (tool-to-tool) SCOTS controller uses only relative inputs both arms can make under the 3D cap
  (`relative.feasible_inputs`, 185 of 729; numpy fixed point, the pFaces spec has no input mask).
- tube_cut: the gripper leaves its hold once SCOTS stops the knife, or before it would lose its last escape move under
  the cap.

| Task | Plan / run at 30 mm/s | Plan / run at 10 mm/s | Uncertified | Safety stops |
|---|---|---|---|---|
| rope_cut | 8.8 / 7.2 s | 27.5 / 26.1 s | 0 | 0 |
| tube_cut | 40.4 / 39.1 s | 99.5 / 98.4 s | 0 | 0 (gripper ~1 s behind its schedule, DEGRADED) |
| wax_layers | 135.5 / 135.5 s | 401.7 / 403.0 s | 0 | 0 (knife ~3.5 s behind, DEGRADED) |
| rcm_probe | 13.8 / 13.2 s | 32.8 / 32.5 s | 0 | 0 |

The schedule lags: the plan moves at the cap, so an arm that drifts behind has no speed left to catch up.
