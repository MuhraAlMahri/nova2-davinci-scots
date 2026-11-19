# Simulation: task t7 (2026-11-20 01:23)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 67.7 s** (both tips settled within 4.3 mm of the plan's end); plan 69.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.2 mm, left 1.0 mm (to the task goal: right 1.2 / left 1.0 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.9 mm, left 4.8 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 72.0 | 46 |
| shaft - shaft (surface) | 29.8 | 20 |
| shaft - camera pole | 99.0 | 20 |
| shaft - camera | 114.6 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 117.4 | 102.4 |
| camera | 263.1 | 281.7 |
| depth limit | 16.5 | 26.3 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 19.48 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 46.32 s, right: DEGRADED -> NOMINAL (clear)
  - t = 19.46 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 48.94 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 7202; late control ticks: 0.
- Controller replies read: {'right': 3601, 'left': 3601}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
