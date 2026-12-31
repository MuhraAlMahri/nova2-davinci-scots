# Simulation: task tube_cut_free_end (2026-12-31 14:40)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (numpy); left cache (numpy); plan: online (joint SCOTS every 0.1 s).
- **Task time: 83.1 s** (both tips settled within 1.1 mm of the plan's end); plan 84.2 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.0 mm, left 0.0 mm (to the task goal: right 0.2 / left 0.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.5 mm, left 4.0 mm.

- Shaft offset sideways at the pivot (rcm): right 0.001 mm, left 0.002 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 84.2 s, both arms moving 11.4 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 4.0 mm apart; 2.5 mm cells; 2882325 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 12.3 | 4 |
| tip - tip (centres) | 22.7 | 12 |
| shaft - shaft (surface) | 12.3 | 4 |
| shaft - camera pole | 120.1 | 10 |
| shaft - camera | 55.2 | 10 |
| instrument housing, nearest (right housing-camera) | 18.8 | 10 |
| shaft - obstacle (pencil) | 18.3 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 172.5 | 194.9 |
| camera | 273.7 | 217.6 |
| plate | 22.3 | 33.2 |
| depth limit | 11.3 | 22.2 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, NOMINAL, RECOVERY.
- Supervisor transitions: 3:
  - t = 80.74 s, right: NOMINAL -> BACKUP_HOLD (feedback (feedback stale))
  - t = 81.26 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 81.28 s, right: RECOVERY -> NOMINAL (new operator command)
- Monitor failures: 1:
  - right: feedback: first at t = 80.74 s, 1 ticks
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 8695; late control ticks: 0.
- Controller replies read: {'right': 4334, 'left': 4361}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
