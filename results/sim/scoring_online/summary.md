# Simulation: task scoring (2026-12-30 22:42)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (numpy); left cache (numpy); plan: online (joint SCOTS every 0.1 s).
- **Task time: 73.36 s** (both tips settled within 1.1 mm of the plan's end); plan 73.5 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.0 mm, left 0.4 mm (to the task goal: right 0.2 / left 0.5 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.1 mm, left 4.3 mm.

- Shaft offset sideways at the pivot (rcm): right 0.001 mm, left 0.002 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 73.5 s, both arms moving 8.0 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 4.0 mm apart; 2.5 mm cells; 2895908 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 24.4 | 4 |
| tip - tip (centres) | 32.6 | 12 |
| shaft - shaft (surface) | 24.4 | 4 |
| shaft - camera pole | 126.9 | 10 |
| shaft - camera | 57.1 | 10 |
| instrument housing, nearest (right housing-camera) | 37.4 | 10 |
| shaft - obstacle (pencil) | 22.5 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 218.2 | 205.4 |
| camera | 273.4 | 260.3 |
| plate | 26.5 | 32.9 |
| depth limit | 15.5 | 21.9 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, NOMINAL, RECOVERY.
- Supervisor transitions: 6:
  - t = 42.06 s, right: NOMINAL -> BACKUP_HOLD (freshness (deadline missed))
  - t = 42.58 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 42.6 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 42.06 s, left: NOMINAL -> BACKUP_HOLD (freshness (deadline missed))
  - t = 42.58 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 42.6 s, left: RECOVERY -> NOMINAL (new operator command)
- Monitor failures: 2:
  - right: freshness: first at t = 42.06 s, 1 ticks
  - left: freshness: first at t = 42.06 s, 1 ticks
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 7598; late control ticks: 0.
- Controller replies read: {'right': 3799, 'left': 3799}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
