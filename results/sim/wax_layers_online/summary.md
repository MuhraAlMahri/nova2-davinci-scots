# Simulation: task wax_layers (2026-12-25 13:47)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: online (joint SCOTS every 0.1 s).
- **Task time: 566.08 s** (both tips settled within 1.1 mm of the plan's end); plan 566.2 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.2 mm, left 0.5 mm (to the task goal: right 0.6 / left 0.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.2 mm, left 1.0 mm.

- Shaft offset sideways at the pivot (rcm): right 2.153 mm, left 1.823 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 566.2 s, both arms moving 548.0 s; right of way held: knife (right) 31.5 s, nozzle (left) 70.4 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2743470 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.

- plan t 73.8 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 73.9 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 79.2 s: nozzle (left) at its goal, roles released
- plan t 115.5 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 115.6 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 121.4 s: nozzle (left) at its goal, roles released
- plan t 175.3 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 175.4 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 193.4 s: right of way to the **knife (right)** (flip)
- plan t 193.5 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 209.1 s: knife (right) at its goal, roles released
- plan t 235.8 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 235.9 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 236.3 s: nozzle (left) at its goal, roles released
- plan t 274.0 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 274.1 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 279.3 s: nozzle (left) at its goal, roles released
- plan t 316.1 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 316.2 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 322.2 s: nozzle (left) at its goal, roles released
- plan t 375.7 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 375.8 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 394.0 s: right of way to the **knife (right)** (flip)
- plan t 394.1 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 409.8 s: knife (right) at its goal, roles released
- plan t 472.0 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 472.1 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 477.5 s: nozzle (left) at its goal, roles released
- plan t 513.6 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 513.7 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 518.9 s: nozzle (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 22.8 | 20 |
| tip - tip (centres) | 31.8 | 28 |
| shaft - shaft (surface) | 23.0 | 7 |
| shaft - camera pole | 77.6 | 10 |
| shaft - camera | 24.7 | 10 |
| instrument housing, nearest (right housing-camera) | 15.7 | 10 |
| shaft - obstacle (pencil) | 39.7 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 133.8 | 165.1 |
| camera | 223.0 | 252.2 |
| plate | 43.7 | 48.7 |
| wax stand | 19.7 | 24.7 |
| depth limit | 33.7 | 38.7 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.1 % of the nominal commands.
- ServoJ commands streamed: 56922; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
