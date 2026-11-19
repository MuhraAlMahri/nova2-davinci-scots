# Simulation: task t5 (2026-11-19 22:06)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (cut (geometric; certified by plan.check)).
- **Task time: 29.5 s** (both tips settled within 4.3 mm of the plan's end); plan 27.9 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.3 mm, left 1.0 mm (to the task goal: right 2.3 / left 1.0 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 11.6 mm, left 5.5 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 62.8 | 46 |
| shaft - shaft (surface) | 54.8 | 20 |
| shaft - camera pole | 99.5 | 20 |
| shaft - camera | 113.0 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 137.4 | 103.0 |
| camera | 286.1 | 283.7 |
| depth limit | 13.2 | 15.0 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 7.7 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 18.4 s, right: DEGRADED -> NOMINAL (clear)
  - t = 6.88 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 19.48 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 1.4 % of the nominal commands.
- ServoJ commands streamed: 3140; late control ticks: 0.
- Controller replies read: {'right': 1570, 'left': 1570}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
