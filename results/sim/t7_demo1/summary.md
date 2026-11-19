# Simulation: task t7 (2026-11-20 00:14)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 68.1 s** (both tips settled within 4.3 mm of the plan's end); plan 69.4 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.6 mm, left 1.6 mm (to the task goal: right 1.6 / left 1.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.7 mm, left 5.0 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 72.0 | 46 |
| shaft - shaft (surface) | 31.8 | 20 |
| shaft - camera pole | 92.7 | 20 |
| shaft - camera | 107.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 93.3 | 102.1 |
| camera | 265.3 | 282.6 |
| depth limit | 14.6 | 16.7 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 18.58 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 46.72 s, right: DEGRADED -> NOMINAL (clear)
  - t = 18.6 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 50.1 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 7242; late control ticks: 0.
- Controller replies read: {'right': 3621, 'left': 3621}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
