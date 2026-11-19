# Simulation: task t8 (2026-11-20 00:18)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 68.88 s** (both tips settled within 4.3 mm of the plan's end); plan 69.3 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.1 mm, left 0.7 mm (to the task goal: right 1.1 / left 0.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.6 mm, left 4.6 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 51.0 | 46 |
| shaft - shaft (surface) | 43.0 | 20 |
| shaft - camera pole | 85.9 | 20 |
| shaft - camera | 117.0 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 89.8 | 103.0 |
| camera | 286.7 | 283.7 |
| depth limit | 14.9 | 16.6 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 8.02 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 56.28 s, right: DEGRADED -> NOMINAL (clear)
  - t = 7.98 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 60.12 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 7232; late control ticks: 0.
- Controller replies read: {'right': 3616, 'left': 3616}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
