# Simulation: task t8 (2026-11-20 00:15)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 61.74 s** (both tips settled within 4.3 mm of the plan's end); plan 62.2 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.0 mm, left 1.7 mm (to the task goal: right 2.0 / left 1.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.7 mm, left 4.6 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 55.8 | 46 |
| shaft - shaft (surface) | 47.8 | 20 |
| shaft - camera pole | 86.0 | 20 |
| shaft - camera | 112.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 89.5 | 101.5 |
| camera | 286.4 | 283.7 |
| depth limit | 14.8 | 17.2 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 10.08 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 47.64 s, right: DEGRADED -> NOMINAL (clear)
  - t = 10.14 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 51.6 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 1.1 % of the nominal commands.
- ServoJ commands streamed: 6573; late control ticks: 0.
- Controller replies read: {'right': 3267, 'left': 3305}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
