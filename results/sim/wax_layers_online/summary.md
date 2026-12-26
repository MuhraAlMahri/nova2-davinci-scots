# Simulation: task wax_layers (2026-12-26 14:41)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: online (joint SCOTS every 0.1 s).
- **Task time: 448.78 s** (both tips settled within 1.1 mm of the plan's end); plan 442.1 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.0 mm, left 0.9 mm (to the task goal: right 0.7 / left 0.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 54.1 mm, left 54.2 mm.

- Shaft offset sideways at the pivot (rcm): right 0.001 mm, left 0.002 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 442.1 s, both arms moving 426.5 s; right of way held: knife (right) 0.0 s, nozzle (left) 32.7 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2743470 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.

- plan t 34.3 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 34.4 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 34.7 s: nozzle (left) at its goal, roles released
- plan t 65.3 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 65.4 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 70.5 s: nozzle (left) at its goal, roles released
- plan t 106.7 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 106.8 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 111.9 s: nozzle (left) at its goal, roles released
- plan t 147.1 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 147.2 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 147.7 s: nozzle (left) at its goal, roles released
- plan t 181.5 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 181.6 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 182.1 s: nozzle (left) at its goal, roles released
- plan t 214.0 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 214.1 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 219.1 s: nozzle (left) at its goal, roles released
- plan t 254.7 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 254.8 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 259.9 s: nozzle (left) at its goal, roles released
- plan t 293.7 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 293.8 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 293.9 s: nozzle (left) at its goal, roles released
- plan t 355.4 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 355.5 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 360.5 s: nozzle (left) at its goal, roles released
- plan t 394.0 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 394.1 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 399.1 s: nozzle (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 22.7 | 20 |
| tip - tip (centres) | 32.1 | 28 |
| shaft - shaft (surface) | 23.1 | 7 |
| shaft - camera pole | 87.4 | 10 |
| shaft - camera | 39.0 | 10 |
| instrument housing, nearest (right housing-camera) | 26.8 | 10 |
| shaft - obstacle (pencil) | 42.8 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 134.4 | 165.7 |
| camera | 223.3 | 261.6 |
| plate | 46.8 | 50.1 |
| wax stand | 22.8 | 26.1 |
| depth limit | 36.8 | 40.1 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 43700; late control ticks: 115.
- Controller replies read: {'right': 21850, 'left': 21850}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
