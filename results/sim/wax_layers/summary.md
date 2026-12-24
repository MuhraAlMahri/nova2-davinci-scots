# Simulation: task wax_layers (2026-12-24 10:53)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way when stuck or a conflict is predicted; certified by plan.check)).
- **Task time: 582.42 s** (both tips settled within 1.1 mm of the plan's end); plan 580.0 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.5 mm, left 0.4 mm (to the task goal: right 0.5 / left 0.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 12.5 mm, left 12.8 mm.

- Shaft offset sideways at the pivot (rcm): right 1.892 mm, left 1.8 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 580.0 s, both arms moving 532.0 s; right of way held: knife (right) 66.0 s, nozzle (left) 80.6 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2743470 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.

- plan t 39.8 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 39.9 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 40.3 s: nozzle (left) at its goal, roles released
- plan t 76.8 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 76.9 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 82.0 s: nozzle (left) at its goal, roles released
- plan t 119.9 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 120.0 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 125.1 s: nozzle (left) at its goal, roles released
- plan t 162.0 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 162.1 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 162.5 s: nozzle (left) at its goal, roles released
- plan t 168.3 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 168.4 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 180.7 s: right of way to the **nozzle (left)** (flip)
- plan t 180.8 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 183.7 s: right of way to the **knife (right)** (flip)
- plan t 183.8 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 186.9 s: right of way to the **nozzle (left)** (flip)
- plan t 187.0 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 207.1 s: right of way to the **knife (right)** (flip)
- plan t 207.2 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 224.6 s: knife (right) at its goal, roles released
- plan t 249.3 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 249.4 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 249.9 s: nozzle (left) at its goal, roles released
- plan t 286.1 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 286.2 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 291.3 s: nozzle (left) at its goal, roles released
- plan t 326.5 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 326.6 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 331.2 s: nozzle (left) at its goal, roles released
- plan t 366.8 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 366.9 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 367.3 s: nozzle (left) at its goal, roles released
- plan t 373.1 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 373.2 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 385.3 s: right of way to the **nozzle (left)** (flip)
- plan t 385.4 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 388.3 s: right of way to the **knife (right)** (flip)
- plan t 388.4 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 391.4 s: right of way to the **nozzle (left)** (flip)
- plan t 391.5 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 411.8 s: right of way to the **knife (right)** (flip)
- plan t 411.9 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 429.4 s: knife (right) at its goal, roles released
- plan t 454.7 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 454.8 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 455.3 s: nozzle (left) at its goal, roles released
- plan t 490.5 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 490.6 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 496.1 s: nozzle (left) at its goal, roles released
- plan t 530.5 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 530.6 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 535.9 s: nozzle (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 26.5 | 20 |
| tip - tip (centres) | 41.0 | 28 |
| shaft - shaft (surface) | 27.9 | 7 |
| shaft - camera pole | 79.6 | 10 |
| shaft - camera | 26.6 | 10 |
| instrument housing, nearest (right housing-camera) | 19.1 | 10 |
| shaft - obstacle (pencil) | 40.0 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 132.9 | 170.2 |
| camera | 222.5 | 250.9 |
| plate | 46.4 | 44.0 |
| wax stand | 22.4 | 20.0 |
| depth limit | 36.4 | 34.0 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 12:
  - t = 88.04 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 88.12 s, right: DEGRADED -> NOMINAL (clear)
  - t = 88.88 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 89.6 s, right: DEGRADED -> NOMINAL (clear)
  - t = 125.02 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 125.44 s, left: DEGRADED -> NOMINAL (clear)
  - t = 534.96 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 535.22 s, left: DEGRADED -> NOMINAL (clear)
  - t = 535.46 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 535.72 s, left: DEGRADED -> NOMINAL (clear)
  - t = 536.12 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 536.28 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 2:
  - right: schedule: first at t = 88.04 s, 40 ticks
  - left: schedule: first at t = 125.02 s, 55 ticks
- SCOTS filter changed 18.6 % of the nominal commands.
- ServoJ commands streamed: 58410; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
