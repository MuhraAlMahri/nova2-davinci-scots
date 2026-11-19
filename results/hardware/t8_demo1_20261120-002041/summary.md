# Simulation: task t8 (2026-11-20 00:22)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 69.56 s** (both tips settled within 4.3 mm of the plan's end); plan 69.3 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.5 mm, left 2.4 mm (to the task goal: right 1.5 / left 2.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.7 mm, left 4.4 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 49.3 | 46 |
| shaft - shaft (surface) | 41.3 | 20 |
| shaft - camera pole | 85.9 | 20 |
| shaft - camera | 115.9 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 89.7 | 102.6 |
| camera | 286.6 | 283.9 |
| depth limit | 14.8 | 16.4 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 12:
  - t = 8.1 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 47.06 s, right: DEGRADED -> BACKUP_HOLD (tip_separation (closing 1 mm/s))
  - t = 47.58 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 47.6 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 47.6 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 56.82 s, right: DEGRADED -> NOMINAL (clear)
  - t = 8.06 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 47.06 s, left: DEGRADED -> BACKUP_HOLD (tip_separation (closing 1 mm/s))
  - t = 47.58 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 47.6 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 47.6 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 60.56 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 2:
  - right: tip_separation: first at t = 47.06 s, 1 ticks
  - left: tip_separation: first at t = 47.06 s, 1 ticks
- SCOTS filter changed 2.3 % of the nominal commands.
- ServoJ commands streamed: 7274; late control ticks: 0.
- Controller replies read: {'right': 3618, 'left': 3654}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
