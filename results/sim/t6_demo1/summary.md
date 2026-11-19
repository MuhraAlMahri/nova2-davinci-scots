# Simulation: task t6 (2026-11-19 22:07)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (cut (geometric; certified by plan.check)).
- **Task time: 34.38 s** (both tips settled within 4.3 mm of the plan's end); plan 34.8 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 3.0 mm, left 2.9 mm (to the task goal: right 3.0 / left 2.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 7.2 mm, left 4.8 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 62.5 | 46 |
| shaft - shaft (surface) | 54.5 | 20 |
| shaft - camera pole | 97.8 | 20 |
| shaft - camera | 110.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 116.1 | 101.3 |
| camera | 284.8 | 281.4 |
| depth limit | 13.0 | 15.0 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 8.28 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 25.76 s, right: DEGRADED -> NOMINAL (clear)
  - t = 7.58 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 26.46 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 2.9 % of the nominal commands.
- ServoJ commands streamed: 3782; late control ticks: 0.
- Controller replies read: {'right': 1891, 'left': 1891}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
