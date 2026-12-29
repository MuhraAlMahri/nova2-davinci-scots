# Simulation: task wax_layers (2026-12-29 16:05)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: online (joint SCOTS every 0.1 s).
- **Task time: 364.56 s** (both tips settled within 1.1 mm of the plan's end); plan 364.7 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.3 mm, left 0.0 mm (to the task goal: right 0.4 / left 0.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.4 mm, left 0.4 mm.

- Shaft offset sideways at the pivot (rcm): right 0.001 mm, left 0.001 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 364.7 s, both arms moving 337.4 s; right of way held: knife (right) 0.0 s, nozzle (left) 9.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 8.0 mm apart; 2.5 mm cells; 2850578 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.

- plan t 58.4 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 58.5 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 59.9 s: nozzle (left) at its goal, roles released
- plan t 90.1 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 90.2 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 91.5 s: nozzle (left) at its goal, roles released
- plan t 175.5 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 175.6 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 177.3 s: nozzle (left) at its goal, roles released
- plan t 207.4 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 207.5 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 208.6 s: nozzle (left) at its goal, roles released
- plan t 292.7 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 292.8 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 294.5 s: nozzle (left) at its goal, roles released
- plan t 324.7 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 324.8 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 326.0 s: nozzle (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 12.0 | 8 |
| tip - tip (centres) | 21.1 | 16 |
| shaft - shaft (surface) | 13.1 | 7 |
| shaft - camera pole | 87.3 | 10 |
| shaft - camera | 39.1 | 10 |
| instrument housing, nearest (right housing-camera) | 26.6 | 10 |
| shaft - obstacle (pencil) | 43.1 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 134.4 | 165.9 |
| camera | 223.6 | 261.9 |
| plate | 47.1 | 51.1 |
| wax stand | 23.1 | 27.1 |
| depth limit | 37.1 | 41.1 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 35722; late control ticks: 173.
- Controller replies read: {'right': 17861, 'left': 17861}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
