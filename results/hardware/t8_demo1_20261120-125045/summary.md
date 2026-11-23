# Simulation: task t8 (2026-11-20 12:52)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 64.66 s** (both tips settled within 4.3 mm of the plan's end); plan 65.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.3 mm, left 2.1 mm (to the task goal: right 1.3 / left 2.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 12.1 mm, left 3.0 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 50.5 | 46 |
| shaft - shaft (surface) | 42.5 | 20 |
| shaft - camera pole | 97.8 | 20 |
| shaft - camera | 114.4 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 131.8 | 101.2 |
| camera | 284.3 | 281.5 |
| depth limit | 16.0 | 14.6 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 6:
  - t = 0.2 s, right: NOMINAL -> DEGRADED (residual)
  - t = 0.34 s, right: DEGRADED -> NOMINAL (clear)
  - t = 9.0 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 54.1 s, right: DEGRADED -> NOMINAL (clear)
  - t = 9.1 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 55.38 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 2:
  - right: residual: first at t = 0.2 s, 5 ticks
  - right: schedule: first at t = 0.3 s, 2 ticks
- SCOTS filter changed 4.8 % of the nominal commands.
- ServoJ commands streamed: 6804; late control ticks: 0.
- Controller replies read: {'right': 3402, 'left': 3402}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
