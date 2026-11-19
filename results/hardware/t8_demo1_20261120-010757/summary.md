# Simulation: task t8 (2026-11-20 01:09)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 64.52 s** (both tips settled within 4.3 mm of the plan's end); plan 65.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.0 mm, left 1.7 mm (to the task goal: right 1.0 / left 1.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.0 mm, left 4.3 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 50.0 | 46 |
| shaft - shaft (surface) | 42.0 | 20 |
| shaft - camera pole | 98.0 | 20 |
| shaft - camera | 114.3 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 132.2 | 101.4 |
| camera | 283.5 | 281.5 |
| depth limit | 14.6 | 14.2 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 8.98 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 54.36 s, right: DEGRADED -> NOMINAL (clear)
  - t = 8.96 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 55.4 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.1 % of the nominal commands.
- ServoJ commands streamed: 6840; late control ticks: 0.
- Controller replies read: {'right': 3404, 'left': 3436}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
