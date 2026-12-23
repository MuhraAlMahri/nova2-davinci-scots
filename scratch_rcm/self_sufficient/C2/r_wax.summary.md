# Simulation: task wax_layers (2026-12-23 01:59)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way only when stuck; certified by plan.check)).
- **Task time: 153.66 s** (both tips settled within 4.3 mm of the plan's end); plan 153.8 s, run x1.0 slower under the 30 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.8 mm, left 0.7 mm (to the task goal: right 0.8 / left 0.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 11.1 mm, left 11.3 mm.

- Shaft offset sideways at the pivot (rcm): right 1.804 mm, left 1.755 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way only when stuck)

- Plan 153.8 s, both arms moving 107.6 s; right of way held: knife (right) 1.1 s, nozzle (left) 3.1 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2863491 of 3093048 cells certified; pfaces, pFaces = numpy: True): 111058 pairs certified, 12135 refused.

- plan t 120.6 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 120.7 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 123.7 s: right of way to the **knife (right)** (flip)
- plan t 123.8 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 124.8 s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 28.9 | 20 |
| tip - tip (centres) | 41.5 | 28 |
| shaft - shaft (surface) | 29.0 | 7 |
| shaft - camera pole | 75.7 | 10 |
| shaft - camera | 27.7 | 10 |
| instrument housing, nearest (right housing-camera) | 24.4 | 10 |
| shaft - obstacle (pencil) | 43.0 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 125.8 | 166.3 |
| camera | 222.7 | 257.9 |
| plate | 47.0 | 47.4 |
| wax stand | 23.0 | 23.4 |
| depth limit | 37.0 | 37.4 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 7.0 % of the nominal commands.
- ServoJ commands streamed: 15700; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
