# Simulation: task t6 (2026-11-20 00:12)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 83.82 s** (both tips settled within 4.3 mm of the plan's end); plan 84.2 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.9 mm, left 0.8 mm (to the task goal: right 0.9 / left 0.8 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.5 mm, left 5.3 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 60.0 | 46 |
| shaft - shaft (surface) | 52.0 | 20 |
| shaft - camera pole | 86.7 | 20 |
| shaft - camera | 117.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 90.4 | 102.5 |
| camera | 286.7 | 283.7 |
| depth limit | 14.3 | 17.3 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 8.36 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 72.14 s, right: DEGRADED -> NOMINAL (clear)
  - t = 8.36 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 75.24 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 8724; late control ticks: 0.
- Controller replies read: {'right': 4362, 'left': 4362}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
