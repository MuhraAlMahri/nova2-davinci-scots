# Simulation: task wax_layers (2026-12-23 02:15)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way only when stuck; certified by plan.check)).
- **Task time: 163.62 s** (both tips settled within 4.3 mm of the plan's end); plan 162.9 s, run x1.0 slower under the 30 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.5 mm, left 1.7 mm (to the task goal: right 0.5 / left 1.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 13.4 mm, left 15.4 mm.

- Shaft offset sideways at the pivot (rcm): right 1.912 mm, left 1.755 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way only when stuck)

- Plan 162.9 s, both arms moving 124.9 s; right of way held: knife (right) 14.0 s, nozzle (left) 12.9 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2863491 of 3093048 cells certified; pfaces, pFaces = numpy: True): 131769 pairs certified, 12894 refused.

- plan t 59.3 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 59.4 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 59.6 s: knife (right) at its goal, roles released
- plan t 66.8 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 66.9 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 69.9 s: right of way to the **knife (right)** (flip)
- plan t 70.0 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 77.3 s: right of way to the **nozzle (left)** (flip)
- plan t 77.4 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 80.3 s: right of way to the **knife (right)** (flip)
- plan t 80.4 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 83.3 s: right of way to the **nozzle (left)** (flip)
- plan t 83.4 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 86.3 s: right of way to the **knife (right)** (flip)
- plan t 86.4 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 89.3 s: right of way to the **nozzle (left)** (flip)
- plan t 89.4 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 93.1 s: nozzle (left) at its goal, roles released
- plan t 143.2 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 143.3 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 143.5 s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 28.0 | 20 |
| tip - tip (centres) | 41.0 | 28 |
| shaft - shaft (surface) | 28.0 | 7 |
| shaft - camera pole | 79.6 | 10 |
| shaft - camera | 32.3 | 10 |
| instrument housing, nearest (right housing-camera) | 25.5 | 10 |
| shaft - obstacle (pencil) | 42.7 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 124.2 | 162.3 |
| camera | 213.9 | 253.5 |
| plate | 46.7 | 46.9 |
| wax stand | 22.7 | 22.9 |
| depth limit | 36.7 | 36.9 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 4.46 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 4.9 s, right: DEGRADED -> NOMINAL (clear)
  - t = 148.66 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 150.0 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 2:
  - right: schedule: first at t = 4.46 s, 22 ticks
  - left: schedule: first at t = 148.66 s, 67 ticks
- SCOTS filter changed 7.4 % of the nominal commands.
- ServoJ commands streamed: 16692; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
