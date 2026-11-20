# Simulation: task cut (2026-11-20 12:16)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 133.78 s** (both tips settled within 4.3 mm of the plan's end); plan 116.3 s, run x1.15 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 3.3 mm, left 2.8 mm (to the task goal: right 3.3 / left 2.8 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.2 mm, left 6.9 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 50.8 | 46 |
| shaft - shaft (surface) | 42.8 | 20 |
| shaft - camera pole | 98.2 | 20 |
| shaft - camera | 114.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 127.4 | 101.5 |
| camera | 281.6 | 280.1 |
| depth limit | 14.5 | 14.9 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 12:
  - t = 10.92 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 87.86 s, right: DEGRADED -> NOMINAL (clear)
  - t = 87.88 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 88.12 s, right: DEGRADED -> NOMINAL (clear)
  - t = 10.92 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 84.52 s, left: DEGRADED -> NOMINAL (clear)
  - t = 104.98 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 105.0 s, left: DEGRADED -> NOMINAL (clear)
  - t = 105.02 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 114.14 s, left: DEGRADED -> NOMINAL (clear)
  - t = 114.16 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 114.4 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.1 % of the nominal commands.
- ServoJ commands streamed: 13732; late control ticks: 0.
- Controller replies read: {'right': 6866, 'left': 6866}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
