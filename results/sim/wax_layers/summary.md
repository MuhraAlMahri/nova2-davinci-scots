# Simulation: task wax_layers (2026-12-23 02:30)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way only when stuck; certified by plan.check)).
- **Task time: 129.6 s** (both tips settled within 4.3 mm of the plan's end); plan 129.1 s, run x1.0 slower under the 30 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.1 mm, left 1.0 mm (to the task goal: right 1.1 / left 1.0 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 11.1 mm, left 9.7 mm.

- Shaft offset sideways at the pivot (rcm): right 1.787 mm, left 1.808 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way only when stuck)

- Plan 129.1 s, both arms moving 103.4 s; right of way held: knife (right) 0.3 s, nozzle (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2863491 of 3093048 cells certified; pfaces, pFaces = numpy: True): 103168 pairs certified, 4746 refused.

- plan t 50.3 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 50.4 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 50.6 s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 27.8 | 20 |
| tip - tip (centres) | 40.8 | 28 |
| shaft - shaft (surface) | 27.8 | 7 |
| shaft - camera pole | 78.9 | 10 |
| shaft - camera | 30.9 | 10 |
| instrument housing, nearest (right housing-camera) | 24.4 | 10 |
| shaft - obstacle (pencil) | 42.6 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 127.7 | 168.5 |
| camera | 212.1 | 259.6 |
| plate | 46.6 | 46.9 |
| wax stand | 22.6 | 22.9 |
| depth limit | 36.6 | 36.9 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, NOMINAL, RECOVERY.
- Supervisor transitions: 6:
  - t = 70.0 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 29 mm/s))
  - t = 70.52 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 70.54 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 70.0 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 29 mm/s))
  - t = 70.52 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 70.54 s, left: RECOVERY -> NOMINAL (new operator command)
- Monitor failures: 2:
  - right: tip_separation: first at t = 70.0 s, 1 ticks
  - left: tip_separation: first at t = 70.0 s, 1 ticks
- SCOTS filter changed 6.6 % of the nominal commands.
- ServoJ commands streamed: 13236; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
