# Simulation: task probe (2026-11-16 15:18)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (probe (geometric; certified by plan.check)).
- **Task time: 65.54 s** (both tips settled within 4.3 mm of the plan's end); plan 66.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.2 mm, left 1.1 mm (to the task goal: right 1.2 / left 1.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.2 mm, left 4.9 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 86.5 | 46 |
| shaft - shaft (surface) | 78.5 | 20 |
| shaft - camera pole | 99.5 | 20 |
| shaft - camera | 115.5 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 100.6 | 183.4 |
| frame back | 52.1 | 107.5 |
| frame right | 60.3 | 150.6 |
| frame left | 123.8 | 126.5 |
| load cells +x | 74.6 | 116.8 |
| load cells -x | 28.0 | 125.9 |
| load cells +y | 28.5 | 103.5 |
| load cells -y | 62.2 | 150.5 |
| camera pole | 142.6 | 103.0 |
| camera | 283.7 | 271.0 |
| depth limit | 23.6 | 99.5 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 8:
  - t = 6.8 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 12.16 s, right: DEGRADED -> NOMINAL (clear)
  - t = 22.34 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 27.52 s, right: DEGRADED -> NOMINAL (clear)
  - t = 37.66 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 42.9 s, right: DEGRADED -> NOMINAL (clear)
  - t = 53.06 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 58.4 s, right: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 22.7 % of the nominal commands.
- ServoJ commands streamed: 6902; late control ticks: 0.
- Controller replies read: {'right': 3451, 'left': 3451}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
