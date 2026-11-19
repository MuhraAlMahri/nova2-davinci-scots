# Simulation: task t8 (2026-11-20 01:11)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 64.56 s** (both tips settled within 4.3 mm of the plan's end); plan 65.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.2 mm, left 1.3 mm (to the task goal: right 1.2 / left 1.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.1 mm, left 4.4 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 50.5 | 46 |
| shaft - shaft (surface) | 42.5 | 20 |
| shaft - camera pole | 98.3 | 20 |
| shaft - camera | 113.8 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 131.6 | 101.8 |
| camera | 284.4 | 281.6 |
| depth limit | 15.8 | 15.2 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 8.9 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 54.2 s, right: DEGRADED -> NOMINAL (clear)
  - t = 8.9 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 55.24 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.1 % of the nominal commands.
- ServoJ commands streamed: 6802; late control ticks: 0.
- Controller replies read: {'right': 3401, 'left': 3401}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
