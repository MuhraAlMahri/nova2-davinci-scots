# Simulation: task tube_cut_free_end (2026-12-31 12:01)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (numpy); left cache (numpy); plan: online (joint SCOTS every 0.1 s).
- **Task time: 111.26 s** (both tips settled within 1.1 mm of the plan's end); plan 111.4 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.3 mm, left 0.0 mm (to the task goal: right 0.2 / left 0.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.3 mm, left 4.3 mm.

- Shaft offset sideways at the pivot (rcm): right 0.001 mm, left 0.002 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 111.4 s, both arms moving 0.8 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 4.0 mm apart; 2.5 mm cells; 2880000 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 22.9 | 4 |
| tip - tip (centres) | 34.8 | 12 |
| shaft - shaft (surface) | 22.9 | 4 |
| shaft - camera pole | 126.9 | 10 |
| shaft - camera | 57.1 | 10 |
| instrument housing, nearest (right housing-camera) | 35.7 | 10 |
| shaft - obstacle (pencil) | 19.7 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 180.4 | 194.8 |
| camera | 273.7 | 217.8 |
| plate | 23.7 | 32.8 |
| depth limit | 12.7 | 21.8 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, NOMINAL, RECOVERY.
- Supervisor transitions: 6:
  - t = 69.36 s, right: NOMINAL -> BACKUP_HOLD (freshness (deadline missed))
  - t = 69.88 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 69.9 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 69.36 s, left: NOMINAL -> BACKUP_HOLD (freshness (deadline missed))
  - t = 69.88 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 69.9 s, left: RECOVERY -> NOMINAL (new operator command)
- Monitor failures: 2:
  - right: freshness: first at t = 69.36 s, 1 ticks
  - left: freshness: first at t = 69.36 s, 1 ticks
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 11388; late control ticks: 0.
- Controller replies read: {'right': 5694, 'left': 5694}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
