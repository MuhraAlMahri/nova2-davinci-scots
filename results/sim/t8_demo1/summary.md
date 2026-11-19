# Simulation: task t8 (2026-11-20 00:34)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 70.1 s** (both tips settled within 4.3 mm of the plan's end); plan 70.5 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.1 mm, left 0.8 mm (to the task goal: right 1.1 / left 0.8 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.6 mm, left 4.5 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 51.3 | 46 |
| shaft - shaft (surface) | 43.3 | 20 |
| shaft - camera pole | 99.1 | 20 |
| shaft - camera | 118.8 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 129.4 | 102.5 |
| camera | 284.4 | 281.8 |
| depth limit | 15.7 | 16.8 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 9.0 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 57.1 s, right: DEGRADED -> NOMINAL (clear)
  - t = 8.9 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 61.0 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 7352; late control ticks: 0.
- Controller replies read: {'right': 3676, 'left': 3676}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
