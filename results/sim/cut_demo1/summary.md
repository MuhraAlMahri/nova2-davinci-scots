# Simulation: task cut (2026-11-20 00:09)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 129.98 s** (both tips settled within 4.3 mm of the plan's end); plan 130.4 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.6 mm, left 2.2 mm (to the task goal: right 1.6 / left 2.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.8 mm, left 4.2 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 78.4 | 46 |
| shaft - shaft (surface) | 54.3 | 20 |
| shaft - camera pole | 86.1 | 20 |
| shaft - camera | 115.2 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 90.0 | 102.4 |
| camera | 285.6 | 282.4 |
| depth limit | 13.6 | 16.9 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 7.98 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 98.82 s, right: DEGRADED -> NOMINAL (clear)
  - t = 106.62 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 121.72 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 13344; late control ticks: 0.
- Controller replies read: {'right': 6672, 'left': 6672}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
