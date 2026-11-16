# Simulation: task probe (2026-11-16 14:45)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (probe (geometric; certified by plan.check)).
- **Task time: 57.56 s** (both tips settled within 4.3 mm of the plan's end); plan 58.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.4 mm, left 1.7 mm (to the task goal: right 2.4 / left 1.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.4 mm, left 3.7 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 85.7 | 46 |
| shaft - shaft (surface) | 77.7 | 20 |
| shaft - camera pole | 98.4 | 20 |
| shaft - camera | 114.3 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 103.1 | 183.0 |
| frame back | 57.6 | 106.3 |
| frame right | 65.8 | 149.4 |
| frame left | 124.4 | 127.0 |
| load cells +x | 72.5 | 107.3 |
| load cells -x | 27.6 | 116.7 |
| load cells +y | 26.9 | 92.3 |
| load cells -y | 61.0 | 143.3 |
| camera pole | 143.0 | 101.9 |
| camera | 284.0 | 270.0 |
| depth limit | 22.9 | 88.3 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 8:
  - t = 5.82 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 11.28 s, right: DEGRADED -> NOMINAL (clear)
  - t = 19.24 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 24.64 s, right: DEGRADED -> NOMINAL (clear)
  - t = 32.56 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 38.12 s, right: DEGRADED -> NOMINAL (clear)
  - t = 45.98 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 51.5 s, right: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.5 % of the nominal commands.
- ServoJ commands streamed: 6102; late control ticks: 0.
- Controller replies read: {'right': 3051, 'left': 3051}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
