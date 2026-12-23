# Simulation: task wax_layers (2026-12-22 21:59)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way only when stuck; certified by plan.check)).
- **Task time: 135.3 s** (both tips settled within 4.3 mm of the plan's end); plan 134.5 s, run x1.0 slower under the 30 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.4 mm, left 1.2 mm (to the task goal: right 2.4 / left 1.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 8.1 mm, left 12.7 mm.

- Shaft offset sideways at the pivot (rcm): right 1.803 mm, left 1.685 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way only when stuck)

- Plan 134.5 s, both arms moving 103.9 s; right of way held: knife (right) 0.0 s, nozzle (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2863491 of 3093048 cells certified; pfaces, pFaces = numpy: True): 78339 pairs certified, 1762 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 29.0 | 20 |
| tip - tip (centres) | 41.0 | 28 |
| shaft - shaft (surface) | 29.0 | 7 |
| shaft - camera pole | 77.3 | 10 |
| shaft - camera | 27.2 | 10 |
| instrument housing, nearest (right housing-camera) | 27.2 | 10 |
| shaft - obstacle (pencil) | 42.4 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 131.5 | 171.2 |
| camera | 221.7 | 265.8 |
| plate | 46.4 | 47.8 |
| wax stand | 22.4 | 23.8 |
| depth limit | 36.4 | 37.8 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 29.38 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 29.44 s, left: DEGRADED -> NOMINAL (clear)
  - t = 86.64 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 86.78 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 1:
  - left: schedule: first at t = 29.38 s, 10 ticks
- SCOTS filter changed 7.1 % of the nominal commands.
- ServoJ commands streamed: 13848; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
