# Simulation: task wax_layers (2026-12-26 02:47)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: online (joint SCOTS every 0.1 s).
- **Task time: 443.94 s** (both tips settled within 1.1 mm of the plan's end); plan 442.0 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.2 mm, left 1.1 mm (to the task goal: right 0.7 / left 0.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.8 mm, left 1.2 mm.

- Shaft offset sideways at the pivot (rcm): right 2.153 mm, left 1.823 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 442.0 s, both arms moving 440.4 s; right of way held: knife (right) 0.0 s, nozzle (left) 32.9 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2743470 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.

- plan t 64.9 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 65.0 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 70.2 s: nozzle (left) at its goal, roles released
- plan t 105.5 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 105.6 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 110.8 s: nozzle (left) at its goal, roles released
- plan t 144.6 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 144.7 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 145.1 s: nozzle (left) at its goal, roles released
- plan t 205.9 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 206.0 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 211.7 s: nozzle (left) at its goal, roles released
- plan t 249.0 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 249.1 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 254.3 s: nozzle (left) at its goal, roles released
- plan t 288.9 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 289.0 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 289.5 s: nozzle (left) at its goal, roles released
- plan t 352.3 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 352.4 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 357.6 s: nozzle (left) at its goal, roles released
- plan t 394.5 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 394.6 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 399.3 s: nozzle (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 22.7 | 20 |
| tip - tip (centres) | 31.4 | 28 |
| shaft - shaft (surface) | 22.9 | 7 |
| shaft - camera pole | 86.5 | 10 |
| shaft - camera | 38.6 | 10 |
| instrument housing, nearest (right housing-camera) | 26.4 | 10 |
| shaft - obstacle (pencil) | 42.6 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 134.4 | 165.3 |
| camera | 222.9 | 261.4 |
| plate | 46.6 | 49.4 |
| wax stand | 22.6 | 25.4 |
| depth limit | 36.6 | 39.4 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 44502; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
