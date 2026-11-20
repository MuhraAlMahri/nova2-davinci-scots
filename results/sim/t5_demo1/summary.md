# Simulation: task t5 (2026-11-20 12:17)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 67.52 s** (both tips settled within 4.3 mm of the plan's end); plan 68.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.5 mm, left 1.2 mm (to the task goal: right 0.5 / left 1.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.2 mm, left 4.2 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 53.1 | 46 |
| shaft - shaft (surface) | 45.1 | 20 |
| shaft - camera pole | 99.1 | 20 |
| shaft - camera | 114.0 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 130.4 | 102.7 |
| camera | 284.4 | 281.8 |
| depth limit | 16.4 | 15.0 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 10.46 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 55.64 s, right: DEGRADED -> NOMINAL (clear)
  - t = 10.48 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 56.76 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.1 % of the nominal commands.
- ServoJ commands streamed: 7102; late control ticks: 0.
- Controller replies read: {'right': 3551, 'left': 3551}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
