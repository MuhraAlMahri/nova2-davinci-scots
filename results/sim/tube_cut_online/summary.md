# Simulation: task tube_cut (2026-12-31 09:41)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (numpy); left cache (numpy); plan: online (joint SCOTS every 0.1 s).
- **Task time: 116.7 s** (both tips settled within 1.1 mm of the plan's end); plan 117.8 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.0 mm, left 0.0 mm (to the task goal: right 0.0 / left 0.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 16.2 mm, left 17.1 mm.

- Shaft offset sideways at the pivot (rcm): right 0.001 mm, left 0.002 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 117.8 s, both arms moving 31.5 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 4.0 mm apart; 2.5 mm cells; 2879207 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 7.6 | 4 |
| tip - tip (centres) | 17.7 | 12 |
| shaft - shaft (surface) | 7.6 | 4 |
| shaft - camera pole | 124.5 | 10 |
| shaft - camera | 56.9 | 10 |
| instrument housing, nearest (right housing-camera) | 20.5 | 10 |
| shaft - obstacle (pencil) | 17.5 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 172.1 | 186.4 |
| camera | 271.2 | 230.9 |
| plate | 21.5 | 21.7 |
| depth limit | 10.5 | 10.7 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, NOMINAL, RECOVERY.
- Supervisor transitions: 24:
  - t = 2.96 s, right: NOMINAL -> BACKUP_HOLD (freshness (deadline missed))
  - t = 3.48 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 3.5 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 4.36 s, right: NOMINAL -> BACKUP_HOLD (freshness (deadline missed))
  - t = 4.88 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 4.9 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 72.56 s, right: NOMINAL -> BACKUP_HOLD (freshness (deadline missed))
  - t = 73.08 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 73.1 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 87.86 s, right: NOMINAL -> BACKUP_HOLD (freshness (deadline missed))
  - t = 88.38 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 88.4 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 2.96 s, left: NOMINAL -> BACKUP_HOLD (freshness (deadline missed))
  - t = 3.48 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 3.5 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 4.36 s, left: NOMINAL -> BACKUP_HOLD (freshness (deadline missed))
  - t = 4.88 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 4.9 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 72.56 s, left: NOMINAL -> BACKUP_HOLD (freshness (deadline missed))
  - t = 73.08 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 73.1 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 87.86 s, left: NOMINAL -> BACKUP_HOLD (freshness (deadline missed))
  - t = 88.38 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 88.4 s, left: RECOVERY -> NOMINAL (new operator command)
- Monitor failures: 2:
  - right: freshness: first at t = 2.96 s, 4 ticks
  - left: freshness: first at t = 2.96 s, 4 ticks
- SCOTS filter changed 0.2 % of the nominal commands.
- ServoJ commands streamed: 11866; late control ticks: 0.
- Controller replies read: {'right': 5933, 'left': 5933}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
