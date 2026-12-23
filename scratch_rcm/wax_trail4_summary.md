# Simulation: task wax_layers (2026-12-22 08:03)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way only when stuck; certified by plan.check)).
- **Task time: 147.22 s** (both tips settled within 4.3 mm of the plan's end); plan 146.2 s, run x1.0 slower under the 30 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.7 mm, left 1.8 mm (to the task goal: right 1.7 / left 1.8 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 8.9 mm, left 10.9 mm.

- Shaft offset sideways at the pivot (rcm): right 1.787 mm, left 1.733 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way only when stuck)

- Plan 146.2 s, both arms moving 108.6 s; right of way held: knife (right) 0.0 s, nozzle (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2863491 of 3093048 cells certified; pfaces, pFaces = numpy: True): 85502 pairs certified, 1257 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 27.9 | 20 |
| tip - tip (centres) | 40.8 | 28 |
| shaft - shaft (surface) | 27.9 | 7 |
| shaft - camera pole | 76.8 | 10 |
| shaft - camera | 28.3 | 10 |
| instrument housing, nearest (right housing-camera) | 27.8 | 10 |
| shaft - obstacle (pencil) | 43.7 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 124.7 | 167.6 |
| camera | 221.3 | 257.0 |
| plate | 48.3 | 47.7 |
| wax stand | 24.3 | 23.7 |
| depth limit | 38.3 | 37.7 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, NOMINAL, RECOVERY.
- Supervisor transitions: 12:
  - t = 99.3 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 28 mm/s))
  - t = 99.82 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 99.84 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 142.8 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 52 mm/s))
  - t = 143.32 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 143.34 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 99.3 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 28 mm/s))
  - t = 99.82 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 99.84 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 142.8 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 52 mm/s))
  - t = 143.32 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 143.34 s, left: RECOVERY -> NOMINAL (new operator command)
- Monitor failures: 2:
  - right: tip_separation: first at t = 99.3 s, 2 ticks
  - left: tip_separation: first at t = 99.3 s, 2 ticks
- SCOTS filter changed 9.6 % of the nominal commands.
- ServoJ commands streamed: 14950; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
