# Simulation: task t7 (2026-11-23 12:14)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; L17 scan decision: cut (b aligned 0.85); plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 65.3 s** (both tips settled within 4.3 mm of the plan's end); plan 66.6 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.1 mm, left 1.2 mm (to the task goal: right 1.1 / left 1.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.2 mm, left 5.2 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 72.2 | 46 |
| shaft - shaft (surface) | 28.6 | 20 |
| shaft - camera pole | 98.9 | 20 |
| shaft - camera | 107.0 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 117.6 | 102.4 |
| camera | 263.0 | 280.7 |
| depth limit | 15.6 | 15.3 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 6:
  - t = 22.94 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 31.84 s, right: DEGRADED -> NOMINAL (clear)
  - t = 34.16 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 43.04 s, right: DEGRADED -> NOMINAL (clear)
  - t = 17.72 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 47.94 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.2 % of the nominal commands.
- ServoJ commands streamed: 6962; late control ticks: 0.
- Controller replies read: {'right': 3481, 'left': 3481}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
