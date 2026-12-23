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
