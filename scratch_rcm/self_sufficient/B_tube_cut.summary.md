# Simulation: task tube_cut (2026-12-22 18:00)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way only when stuck; certified by plan.check)).
- **Task time: 36.92 s** (both tips settled within 4.3 mm of the plan's end); plan 37.1 s, run x1.0 slower under the 30 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.1 mm, left 1.6 mm (to the task goal: right 2.1 / left 1.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.9 mm, left 8.9 mm.

- Shaft offset sideways at the pivot (rcm): right 1.787 mm, left 1.558 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way only when stuck)

- Plan 37.1 s, both arms moving 6.2 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2849897 of 3093048 cells certified; pfaces, pFaces = numpy: True): 12098 pairs certified, 34 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 27.5 | 20 |
| tip - tip (centres) | 41.1 | 28 |
| shaft - shaft (surface) | 27.5 | 7 |
| shaft - camera pole | 107.5 | 10 |
| shaft - camera | 41.8 | 10 |
| instrument housing, nearest (right housing-camera) | 17.4 | 10 |
| shaft - obstacle (pencil) | 20.2 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 179.3 | 186.4 |
| camera | 273.7 | 229.1 |
| plate | 24.2 | 31.6 |
| depth limit | 13.2 | 20.6 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, NOMINAL, RECOVERY.
- Supervisor transitions: 12:
  - t = 17.48 s, right: NOMINAL -> BACKUP_HOLD (shafts (right housing-camera))
  - t = 18.0 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 18.02 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 18.28 s, right: NOMINAL -> BACKUP_HOLD (shafts (right housing-camera))
  - t = 18.8 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 18.82 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 17.48 s, left: NOMINAL -> BACKUP_HOLD (shafts (right housing-camera))
  - t = 18.0 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 18.02 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 18.28 s, left: NOMINAL -> BACKUP_HOLD (shafts (right housing-camera))
  - t = 18.8 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 18.82 s, left: RECOVERY -> NOMINAL (new operator command)
- Monitor failures: 2:
  - right: shafts: first at t = 17.48 s, 2 ticks
  - left: shafts: first at t = 17.48 s, 2 ticks
- SCOTS filter changed 7.5 % of the nominal commands.
- ServoJ commands streamed: 4014; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
