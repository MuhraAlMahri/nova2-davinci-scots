# Simulation: task t8 (2026-11-20 01:00)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 68.6 s** (both tips settled within 4.3 mm of the plan's end); plan 68.7 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.8 mm, left 0.7 mm (to the task goal: right 1.8 / left 0.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 11.9 mm, left 7.5 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 51.8 | 46 |
| shaft - shaft (surface) | 43.8 | 20 |
| shaft - camera pole | 97.6 | 20 |
| shaft - camera | 117.5 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 129.5 | 100.8 |
| camera | 284.1 | 281.3 |
| depth limit | 15.0 | 26.5 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 6:
  - t = 0.2 s, right: NOMINAL -> DEGRADED (residual)
  - t = 0.3 s, right: DEGRADED -> NOMINAL (clear)
  - t = 9.12 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 56.52 s, right: DEGRADED -> NOMINAL (clear)
  - t = 9.18 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 59.36 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 1:
  - right: residual: first at t = 0.2 s, 5 ticks
- SCOTS filter changed 0.8 % of the nominal commands.
- ServoJ commands streamed: 7190; late control ticks: 0.
- Controller replies read: {'right': 3595, 'left': 3595}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
