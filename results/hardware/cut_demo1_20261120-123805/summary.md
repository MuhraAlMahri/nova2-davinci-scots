# Simulation: task cut (2026-11-20 12:41)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 134.34 s** (both tips settled within 4.3 mm of the plan's end); plan 116.3 s, run x1.15 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.6 mm, left 1.6 mm (to the task goal: right 2.6 / left 1.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 6.1 mm, left 6.7 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 51.7 | 46 |
| shaft - shaft (surface) | 43.7 | 20 |
| shaft - camera pole | 97.0 | 20 |
| shaft - camera | 113.5 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 126.9 | 100.2 |
| camera | 281.6 | 278.9 |
| depth limit | 13.9 | 14.1 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 8:
  - t = 11.04 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 87.94 s, right: DEGRADED -> NOMINAL (clear)
  - t = 11.06 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 84.62 s, left: DEGRADED -> NOMINAL (clear)
  - t = 105.06 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 114.18 s, left: DEGRADED -> NOMINAL (clear)
  - t = 114.3 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 114.38 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.2 % of the nominal commands.
- ServoJ commands streamed: 13844; late control ticks: 0.
- Controller replies read: {'right': 6971, 'left': 6873}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
