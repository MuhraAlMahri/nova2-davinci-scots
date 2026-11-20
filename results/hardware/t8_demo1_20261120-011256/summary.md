# Simulation: task t8 (2026-11-20 01:14)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 64.56 s** (both tips settled within 4.3 mm of the plan's end); plan 65.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.1 mm, left 2.0 mm (to the task goal: right 1.1 / left 2.0 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 10.2 mm, left 3.9 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 49.8 | 46 |
| shaft - shaft (surface) | 41.8 | 20 |
| shaft - camera pole | 97.7 | 20 |
| shaft - camera | 114.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 132.0 | 101.1 |
| camera | 283.3 | 281.2 |
| depth limit | 15.4 | 14.4 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 6:
  - t = 0.2 s, right: NOMINAL -> DEGRADED (residual)
  - t = 0.3 s, right: DEGRADED -> NOMINAL (clear)
  - t = 8.96 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 54.28 s, right: DEGRADED -> NOMINAL (clear)
  - t = 8.98 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 55.38 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 1:
  - right: residual: first at t = 0.2 s, 5 ticks
- SCOTS filter changed 2.2 % of the nominal commands.
- ServoJ commands streamed: 6802; late control ticks: 0.
- Controller replies read: {'right': 3401, 'left': 3401}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
