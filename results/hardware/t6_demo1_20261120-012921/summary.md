# Simulation: task t6 (2026-11-20 01:31)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 85.54 s** (both tips settled within 4.3 mm of the plan's end); plan 86.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.2 mm, left 2.0 mm (to the task goal: right 1.2 / left 2.0 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 2.8 mm, left 4.6 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 60.4 | 46 |
| shaft - shaft (surface) | 52.4 | 20 |
| shaft - camera pole | 97.7 | 20 |
| shaft - camera | 117.5 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 129.8 | 101.3 |
| camera | 284.2 | 281.9 |
| depth limit | 16.2 | 25.9 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 10.22 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 72.9 s, right: DEGRADED -> NOMINAL (clear)
  - t = 10.22 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 75.32 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 8946; late control ticks: 0.
- Controller replies read: {'right': 4454, 'left': 4492}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
