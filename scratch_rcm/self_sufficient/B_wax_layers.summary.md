# Simulation: task wax_layers (2026-12-22 20:39)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way only when stuck; certified by plan.check)).
- **Task time: 254.78 s** (both tips settled within 4.3 mm of the plan's end); plan 255.1 s, run x1.0 slower under the 30 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.6 mm, left 1.1 mm (to the task goal: right 0.6 / left 1.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.2 mm, left 7.7 mm.

- Shaft offset sideways at the pivot (rcm): right 1.804 mm, left 1.755 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way only when stuck)

- Plan 255.1 s, both arms moving 134.0 s; right of way held: knife (right) 54.6 s, nozzle (left) 38.2 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2863491 of 3093048 cells certified; pfaces, pFaces = numpy: True): 237385 pairs certified, 29 refused.

- plan t 18.7 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 18.8 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 21.8 s: right of way to the **nozzle (left)** (flip)
- plan t 21.9 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 29.2 s: right of way to the **knife (right)** (flip)
- plan t 29.3 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 37.2 s: knife (right) at its goal, roles released
- plan t 54.0 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 54.1 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 57.1 s: right of way to the **nozzle (left)** (flip)
- plan t 57.2 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 65.3 s: right of way to the **knife (right)** (flip)
- plan t 65.4 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 73.6 s: knife (right) at its goal, roles released
- plan t 111.7 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 111.8 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 118.7 s: right of way to the **knife (right)** (flip)
- plan t 118.8 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 128.4 s: knife (right) at its goal, roles released
- plan t 145.1 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 145.2 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 148.2 s: right of way to the **nozzle (left)** (flip)
- plan t 148.3 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 156.0 s: right of way to the **knife (right)** (flip)
- plan t 156.1 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 164.1 s: knife (right) at its goal, roles released
- plan t 215.5 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 215.6 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 218.6 s: right of way to the **nozzle (left)** (flip)
- plan t 218.7 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 226.4 s: right of way to the **knife (right)** (flip)
- plan t 226.5 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 234.5 s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 31.6 | 20 |
| tip - tip (centres) | 42.8 | 28 |
| shaft - shaft (surface) | 31.6 | 7 |
| shaft - camera pole | 75.2 | 10 |
| shaft - camera | 27.3 | 10 |
| instrument housing, nearest (right housing-camera) | 23.2 | 10 |
| shaft - obstacle (pencil) | 41.9 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 131.9 | 161.3 |
| camera | 221.5 | 260.8 |
| plate | 46.9 | 45.9 |
| wax stand | 22.9 | 23.8 |
| depth limit | 36.9 | 35.9 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 6.7 % of the nominal commands.
- ServoJ commands streamed: 25812; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
