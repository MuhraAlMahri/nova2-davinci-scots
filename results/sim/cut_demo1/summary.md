# Simulation: task cut (2026-11-20 01:18)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 127.2 s** (both tips settled within 4.3 mm of the plan's end); plan 127.6 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.8 mm, left 2.6 mm (to the task goal: right 0.8 / left 2.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.1 mm, left 5.1 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 76.2 | 46 |
| shaft - shaft (surface) | 53.0 | 20 |
| shaft - camera pole | 97.7 | 20 |
| shaft - camera | 116.3 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 128.6 | 101.3 |
| camera | 283.8 | 280.4 |
| depth limit | 16.6 | 26.6 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 7.78 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 98.02 s, right: DEGRADED -> NOMINAL (clear)
  - t = 105.98 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 119.24 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 13064; late control ticks: 0.
- Controller replies read: {'right': 6532, 'left': 6532}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
