# Simulation: task probe (2026-11-20 01:22)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (probe (geometric; certified by plan.check)).
- **Task time: 77.4 s** (both tips settled within 4.3 mm of the plan's end); plan 77.8 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.1 mm, left 2.2 mm (to the task goal: right 2.1 / left 2.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.4 mm, left 2.6 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 78.0 | 46 |
| shaft - shaft (surface) | 70.0 | 20 |
| shaft - camera pole | 97.7 | 20 |
| shaft - camera | 113.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 142.6 | 101.3 |
| camera | 283.8 | 273.5 |
| depth limit | 11.8 | 51.0 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 10:
  - t = 8.24 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 16.04 s, right: DEGRADED -> NOMINAL (clear)
  - t = 26.06 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 33.84 s, right: DEGRADED -> NOMINAL (clear)
  - t = 43.7 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 51.3 s, right: DEGRADED -> NOMINAL (clear)
  - t = 61.42 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 69.16 s, right: DEGRADED -> NOMINAL (clear)
  - t = 56.48 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 56.62 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.2 % of the nominal commands.
- ServoJ commands streamed: 8082; late control ticks: 0.
- Controller replies read: {'right': 4041, 'left': 4041}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
