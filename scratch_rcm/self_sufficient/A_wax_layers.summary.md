# Simulation: task wax_layers (2026-12-22 20:45)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way only when stuck; certified by plan.check)).
- **Task time: 156.1 s** (both tips settled within 4.3 mm of the plan's end); plan 155.2 s, run x1.0 slower under the 30 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.7 mm, left 1.2 mm (to the task goal: right 2.7 / left 1.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 8.5 mm, left 11.8 mm.

- Shaft offset sideways at the pivot (rcm): right 1.884 mm, left 1.813 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way only when stuck)

- Plan 155.2 s, both arms moving 106.1 s; right of way held: knife (right) 10.3 s, nozzle (left) 3.5 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2863491 of 3093048 cells certified; pfaces, pFaces = numpy: True): 88467 pairs certified, 4544 refused.

- plan t 111.9 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 112.0 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 112.3 s: nozzle (left) at its goal, roles released
- plan t 122.2 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 122.3 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 129.2 s: right of way to the **nozzle (left)** (flip)
- plan t 129.3 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 132.3 s: right of way to the **knife (right)** (flip)
- plan t 132.4 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 135.6 s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 27.9 | 20 |
| tip - tip (centres) | 41.2 | 28 |
| shaft - shaft (surface) | 27.8 | 7 |
| shaft - camera pole | 77.3 | 10 |
| shaft - camera | 27.1 | 10 |
| instrument housing, nearest (right housing-camera) | 27.3 | 10 |
| shaft - obstacle (pencil) | 42.0 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 130.5 | 165.6 |
| camera | 221.3 | 262.5 |
| plate | 46.0 | 49.3 |
| wax stand | 22.0 | 25.9 |
| depth limit | 36.0 | 39.3 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, NOMINAL, RECOVERY.
- Supervisor transitions: 6:
  - t = 8.28 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 49 mm/s))
  - t = 8.8 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 8.82 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 8.28 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 49 mm/s))
  - t = 8.8 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 8.82 s, left: RECOVERY -> NOMINAL (new operator command)
- Monitor failures: 2:
  - right: tip_separation: first at t = 8.28 s, 1 ticks
  - left: tip_separation: first at t = 8.28 s, 1 ticks
- SCOTS filter changed 4.5 % of the nominal commands.
- ServoJ commands streamed: 15884; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
