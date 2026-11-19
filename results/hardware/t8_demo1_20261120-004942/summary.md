# Simulation: task t8 (2026-11-20 00:51)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 70.06 s** (both tips settled within 4.3 mm of the plan's end); plan 70.5 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.0 mm, left 2.0 mm (to the task goal: right 2.0 / left 2.0 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.1 mm, left 4.7 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 51.4 | 46 |
| shaft - shaft (surface) | 43.4 | 20 |
| shaft - camera pole | 97.6 | 20 |
| shaft - camera | 117.3 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 129.9 | 101.1 |
| camera | 283.8 | 281.0 |
| depth limit | 14.4 | 16.4 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 8.96 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 57.16 s, right: DEGRADED -> NOMINAL (clear)
  - t = 8.96 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 61.08 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.5 % of the nominal commands.
- ServoJ commands streamed: 7704; late control ticks: 0.
- Controller replies read: {'right': 3808, 'left': 3895}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
