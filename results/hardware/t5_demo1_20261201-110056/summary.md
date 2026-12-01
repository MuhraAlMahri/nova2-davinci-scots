# Simulation: task t5 (2026-12-01 11:02)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 22.62 s** (both tips settled within 4.3 mm of the plan's end); plan 21.9 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.5 mm, left 2.8 mm (to the task goal: right 0.5 / left 2.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 8.5 mm, left 5.9 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 21.9 s, both arms moving 5.8 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 35.7 | 20 |
| tip - tip (centres) | 43.7 | 28 |
| shaft - shaft (surface) | 35.7 | 20 |
| shaft - camera pole | 246.2 | 20 |
| shaft - camera | 143.6 | 20 |
| shaft - obstacle (pencil) | 28.3 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 310.3 | 282.8 |
| camera | 350.4 | 334.6 |
| plate | 45.7 | 79.1 |
| plate sponge | 104.1 | 97.0 |
| depth limit | 16.6 | 19.5 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, NOMINAL, RECOVERY.
- Supervisor transitions: 12:
  - t = 4.18 s, right: NOMINAL -> BACKUP_HOLD (shafts (shaft-plate))
  - t = 4.7 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 4.72 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 12.42 s, right: NOMINAL -> BACKUP_HOLD (shafts (shaft-plate))
  - t = 12.94 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 12.96 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 4.18 s, left: NOMINAL -> BACKUP_HOLD (shafts (shaft-plate))
  - t = 4.7 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 4.72 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 12.42 s, left: NOMINAL -> BACKUP_HOLD (shafts (shaft-plate))
  - t = 12.94 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 12.96 s, left: RECOVERY -> NOMINAL (new operator command)
- Monitor failures: 2:
  - right: shafts: first at t = 4.18 s, 2 ticks
  - left: shafts: first at t = 4.18 s, 2 ticks
- SCOTS filter changed 18.8 % of the nominal commands.
- ServoJ commands streamed: 5142; late control ticks: 0.
- Controller replies read: {'right': 2495, 'left': 2647}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
