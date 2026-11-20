# Simulation: task t5 (2026-11-20 01:28)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 51.28 s** (both tips settled within 4.3 mm of the plan's end); plan 51.8 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.9 mm, left 2.1 mm (to the task goal: right 0.9 / left 2.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 2.4 mm, left 4.2 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 59.0 | 46 |
| shaft - shaft (surface) | 51.0 | 20 |
| shaft - camera pole | 98.0 | 20 |
| shaft - camera | 112.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 131.4 | 101.5 |
| camera | 283.7 | 280.5 |
| depth limit | 16.7 | 25.5 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 12.78 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 35.96 s, right: DEGRADED -> NOMINAL (clear)
  - t = 12.66 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 38.66 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 6519; late control ticks: 0.
- Controller replies read: {'right': 3364, 'left': 3155}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
