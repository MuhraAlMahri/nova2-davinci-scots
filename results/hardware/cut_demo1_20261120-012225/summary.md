# Simulation: task cut (2026-11-20 01:25)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 127.2 s** (both tips settled within 4.3 mm of the plan's end); plan 127.6 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.8 mm, left 2.9 mm (to the task goal: right 1.8 / left 2.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.2 mm, left 4.8 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 75.7 | 46 |
| shaft - shaft (surface) | 52.5 | 20 |
| shaft - camera pole | 96.4 | 20 |
| shaft - camera | 114.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 128.7 | 100.1 |
| camera | 282.7 | 279.7 |
| depth limit | 15.4 | 25.1 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 7.76 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 98.18 s, right: DEGRADED -> NOMINAL (clear)
  - t = 105.92 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 119.14 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 13192; late control ticks: 0.
- Controller replies read: {'right': 6632, 'left': 6559}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
