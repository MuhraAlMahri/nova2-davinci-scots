# Simulation: task t7 (2026-11-24 14:51)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; L17 scan decision: cut (b aligned 0.85); plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 80.64 s** (both tips settled within 4.3 mm of the plan's end); plan 70.7 s, run x1.15 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.5 mm, left 2.3 mm (to the task goal: right 1.5 / left 2.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.1 mm, left 6.9 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 63.6 | 46 |
| shaft - shaft (surface) | 24.6 | 20 |
| shaft - camera pole | 98.0 | 20 |
| shaft - camera | 104.8 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 115.5 | 101.4 |
| camera | 262.3 | 280.1 |
| depth limit | 14.5 | 14.2 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 13:
  - t = 27.78 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 38.6 s, right: DEGRADED -> BACKUP_HOLD (shafts (shaft-shaft))
  - t = 39.12 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 39.14 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 39.14 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 49.7 s, right: DEGRADED -> NOMINAL (clear)
  - t = 21.46 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 34.62 s, left: DEGRADED -> NOMINAL (clear)
  - t = 38.6 s, left: NOMINAL -> BACKUP_HOLD (shafts (shaft-shaft))
  - t = 39.12 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 39.14 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 53.48 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 59.64 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 2:
  - right: shafts: first at t = 38.6 s, 1 ticks
  - left: shafts: first at t = 38.6 s, 1 ticks
- SCOTS filter changed 0.4 % of the nominal commands.
- ServoJ commands streamed: 10265; late control ticks: 0.
- Controller replies read: {'right': 4454, 'left': 5809}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
