# Simulation: task probe (2026-11-19 22:04)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (probe (geometric; certified by plan.check)).
- **Task time: 77.66 s** (both tips settled within 4.3 mm of the plan's end); plan 78.1 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.3 mm, left 1.0 mm (to the task goal: right 1.3 / left 1.0 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.7 mm, left 3.0 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 64.2 | 46 |
| shaft - shaft (surface) | 56.2 | 20 |
| shaft - camera pole | 98.6 | 20 |
| shaft - camera | 112.9 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 122.7 | 102.1 |
| camera | 286.7 | 272.8 |
| depth limit | 12.4 | 52.7 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 8:
  - t = 7.26 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 14.98 s, right: DEGRADED -> NOMINAL (clear)
  - t = 25.32 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 32.88 s, right: DEGRADED -> NOMINAL (clear)
  - t = 42.82 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 50.44 s, right: DEGRADED -> NOMINAL (clear)
  - t = 60.66 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 68.2 s, right: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.4 % of the nominal commands.
- ServoJ commands streamed: 8112; late control ticks: 0.
- Controller replies read: {'right': 4056, 'left': 4056}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
