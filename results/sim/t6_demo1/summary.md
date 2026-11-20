# Simulation: task t6 (2026-11-20 12:20)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 99.36 s** (both tips settled within 4.3 mm of the plan's end); plan 99.8 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.4 mm, left 2.8 mm (to the task goal: right 1.4 / left 2.8 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 2.6 mm, left 4.4 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 57.5 | 46 |
| shaft - shaft (surface) | 49.5 | 20 |
| shaft - camera pole | 96.9 | 20 |
| shaft - camera | 112.3 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 129.8 | 100.5 |
| camera | 284.0 | 280.6 |
| depth limit | 16.7 | 15.2 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 9.0 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 88.9 s, right: DEGRADED -> NOMINAL (clear)
  - t = 8.9 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 90.04 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.1 % of the nominal commands.
- ServoJ commands streamed: 10284; late control ticks: 0.
- Controller replies read: {'right': 5142, 'left': 5142}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
