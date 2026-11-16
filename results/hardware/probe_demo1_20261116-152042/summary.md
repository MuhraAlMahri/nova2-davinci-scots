# Simulation: task probe (2026-11-16 15:22)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (probe (geometric; certified by plan.check)).
- **Task time: 65.54 s** (both tips settled within 4.3 mm of the plan's end); plan 66.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.7 mm, left 1.5 mm (to the task goal: right 1.7 / left 1.5 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.7 mm, left 4.1 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 86.9 | 46 |
| shaft - shaft (surface) | 78.9 | 20 |
| shaft - camera pole | 99.0 | 20 |
| shaft - camera | 114.4 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 99.3 | 183.3 |
| frame back | 51.2 | 106.9 |
| frame right | 59.5 | 149.8 |
| frame left | 123.4 | 125.7 |
| load cells +x | 74.2 | 116.2 |
| load cells -x | 27.7 | 125.0 |
| load cells +y | 27.0 | 102.9 |
| load cells -y | 60.9 | 149.8 |
| camera pole | 142.2 | 102.5 |
| camera | 284.0 | 271.6 |
| depth limit | 23.0 | 98.9 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 8:
  - t = 6.82 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 12.28 s, right: DEGRADED -> NOMINAL (clear)
  - t = 22.16 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 27.64 s, right: DEGRADED -> NOMINAL (clear)
  - t = 37.58 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 43.1 s, right: DEGRADED -> NOMINAL (clear)
  - t = 53.0 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 58.48 s, right: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 22.6 % of the nominal commands.
- ServoJ commands streamed: 6902; late control ticks: 0.
- Controller replies read: {'right': 3451, 'left': 3451}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
