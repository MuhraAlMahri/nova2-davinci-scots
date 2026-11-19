# Simulation: task probe (2026-11-20 00:06)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (probe (geometric; certified by plan.check)).
- **Task time: 77.58 s** (both tips settled within 4.3 mm of the plan's end); plan 78.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.8 mm, left 1.3 mm (to the task goal: right 0.8 / left 1.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.9 mm, left 3.0 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 64.8 | 46 |
| shaft - shaft (surface) | 56.8 | 20 |
| shaft - camera pole | 91.8 | 20 |
| shaft - camera | 112.9 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 122.7 | 90.7 |
| camera | 286.7 | 272.4 |
| depth limit | 12.4 | 51.8 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 10:
  - t = 7.26 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 14.98 s, right: DEGRADED -> NOMINAL (clear)
  - t = 25.32 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 32.88 s, right: DEGRADED -> NOMINAL (clear)
  - t = 42.72 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 50.34 s, right: DEGRADED -> NOMINAL (clear)
  - t = 60.56 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 68.1 s, right: DEGRADED -> NOMINAL (clear)
  - t = 55.58 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 55.66 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.3 % of the nominal commands.
- ServoJ commands streamed: 8102; late control ticks: 0.
- Controller replies read: {'right': 4051, 'left': 4051}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
