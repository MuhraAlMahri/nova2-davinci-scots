# Simulation: task t5 (2026-12-01 14:32)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 22.66 s** (both tips settled within 4.3 mm of the plan's end); plan 21.9 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.0 mm, left 2.0 mm (to the task goal: right 1.9 / left 2.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 8.1 mm, left 6.7 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 21.9 s, both arms moving 5.8 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 35.3 | 20 |
| tip - tip (centres) | 43.3 | 28 |
| shaft - shaft (surface) | 35.3 | 20 |
| shaft - camera pole | 246.0 | 20 |
| shaft - camera | 143.3 | 20 |
| shaft - obstacle (pencil) | 28.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 310.2 | 283.3 |
| camera | 351.9 | 336.0 |
| plate | 45.8 | 79.0 |
| plate sponge | 104.2 | 97.2 |
| depth limit | 17.6 | 15.7 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, NOMINAL, RECOVERY.
- Supervisor transitions: 12:
  - t = 4.18 s, right: NOMINAL -> BACKUP_HOLD (shafts (shaft-plate))
  - t = 4.7 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 4.72 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 12.48 s, right: NOMINAL -> BACKUP_HOLD (shafts (shaft-plate))
  - t = 13.0 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 13.02 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 4.18 s, left: NOMINAL -> BACKUP_HOLD (shafts (shaft-plate))
  - t = 4.7 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 4.72 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 12.48 s, left: NOMINAL -> BACKUP_HOLD (shafts (shaft-plate))
  - t = 13.0 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 13.02 s, left: RECOVERY -> NOMINAL (new operator command)
- Monitor failures: 2:
  - right: shafts: first at t = 4.18 s, 2 ticks
  - left: shafts: first at t = 4.18 s, 2 ticks
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 4084; late control ticks: 0.
- Controller replies read: {'right': 2158, 'left': 1926}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
