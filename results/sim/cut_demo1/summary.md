# Simulation: task cut (2026-11-19 22:05)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (cut (geometric; certified by plan.check)).
- **Task time: 28.62 s** (both tips settled within 4.3 mm of the plan's end); plan 29.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.0 mm, left 2.3 mm (to the task goal: right 2.0 / left 2.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.5 mm, left 3.4 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 64.6 | 46 |
| shaft - shaft (surface) | 56.6 | 20 |
| shaft - camera pole | 98.9 | 20 |
| shaft - camera | 111.3 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 123.0 | 102.4 |
| camera | 285.7 | 281.5 |
| depth limit | 13.0 | 15.0 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 8.38 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 19.86 s, right: DEGRADED -> NOMINAL (clear)
  - t = 7.78 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 20.56 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.3 % of the nominal commands.
- ServoJ commands streamed: 3204; late control ticks: 0.
- Controller replies read: {'right': 1602, 'left': 1602}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
