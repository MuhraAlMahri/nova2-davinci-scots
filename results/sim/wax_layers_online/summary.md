# Simulation: task wax_layers (2026-12-27 21:55)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: online (joint SCOTS every 0.1 s).
- **Task time: 412.58 s** (both tips settled within 1.1 mm of the plan's end); plan 411.0 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.4 mm, left 0.9 mm (to the task goal: right 1.1 / left 0.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.8 mm, left 1.2 mm.

- Shaft offset sideways at the pivot (rcm): right 2.153 mm, left 1.823 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 411.0 s, both arms moving 410.0 s; right of way held: knife (right) 0.0 s, nozzle (left) 26.4 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 15.0 mm apart; 2.5 mm cells; 2788593 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.

- plan t 60.0 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 60.1 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 64.4 s: nozzle (left) at its goal, roles released
- plan t 99.2 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 99.3 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 103.7 s: nozzle (left) at its goal, roles released
- plan t 192.2 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 192.3 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 196.5 s: nozzle (left) at its goal, roles released
- plan t 230.6 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 230.7 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 234.9 s: nozzle (left) at its goal, roles released
- plan t 326.4 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 326.5 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 330.9 s: nozzle (left) at its goal, roles released
- plan t 364.3 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 364.4 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 368.7 s: nozzle (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 17.9 | 15 |
| tip - tip (centres) | 26.9 | 23 |
| shaft - shaft (surface) | 18.0 | 7 |
| shaft - camera pole | 86.8 | 10 |
| shaft - camera | 36.8 | 10 |
| instrument housing, nearest (right housing-camera) | 25.7 | 10 |
| shaft - obstacle (pencil) | 42.9 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 133.5 | 165.3 |
| camera | 223.0 | 261.2 |
| plate | 46.9 | 49.6 |
| wax stand | 22.9 | 25.6 |
| depth limit | 36.9 | 39.6 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 41402; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
