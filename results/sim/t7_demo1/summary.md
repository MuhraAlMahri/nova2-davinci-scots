# Simulation: task t7 (2026-11-19 22:08)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 56.34 s** (both tips settled within 4.3 mm of the plan's end); plan 57.6 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.4 mm, left 1.3 mm (to the task goal: right 1.4 / left 1.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.6 mm, left 7.3 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 62.5 | 46 |
| shaft - shaft (surface) | 31.7 | 20 |
| shaft - camera pole | 98.7 | 20 |
| shaft - camera | 112.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 117.8 | 102.1 |
| camera | 265.2 | 283.0 |
| depth limit | 13.0 | 15.3 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 19.58 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 37.16 s, right: DEGRADED -> NOMINAL (clear)
  - t = 18.82 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 37.82 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 1.1 % of the nominal commands.
- ServoJ commands streamed: 6062; late control ticks: 0.
- Controller replies read: {'right': 3031, 'left': 3031}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
