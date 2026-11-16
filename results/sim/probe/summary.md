# Simulation: task probe (2026-11-16 14:39)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (probe (geometric; certified by plan.check)).
- **Task time: 169.52 s** (both tips settled within 4.3 mm of the plan's end); plan 58.0 s, run x2.94 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.2 mm, left 1.1 mm (to the task goal: right 0.2 / left 1.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 2.6 mm, left 3.2 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 86.4 | 46 |
| shaft - shaft (surface) | 78.4 | 20 |
| shaft - camera pole | 99.5 | 20 |
| shaft - camera | 114.9 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 104.6 | 183.5 |
| frame back | 58.6 | 108.0 |
| frame right | 66.6 | 150.6 |
| frame left | 126.2 | 126.0 |
| load cells +x | 73.9 | 108.1 |
| load cells -x | 27.0 | 118.2 |
| load cells +y | 27.5 | 94.0 |
| load cells -y | 62.4 | 144.3 |
| camera pole | 142.9 | 103.0 |
| camera | 284.6 | 271.7 |
| depth limit | 22.9 | 90.0 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 26:
  - t = 17.68 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 17.86 s, right: DEGRADED -> NOMINAL (clear)
  - t = 17.94 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 34.06 s, right: DEGRADED -> NOMINAL (clear)
  - t = 34.12 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 34.26 s, right: DEGRADED -> NOMINAL (clear)
  - t = 57.18 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 57.38 s, right: DEGRADED -> NOMINAL (clear)
  - t = 57.4 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 73.44 s, right: DEGRADED -> NOMINAL (clear)
  - t = 73.52 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 73.66 s, right: DEGRADED -> NOMINAL (clear)
  - t = 73.86 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 73.88 s, right: DEGRADED -> NOMINAL (clear)
  - t = 96.4 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 96.56 s, right: DEGRADED -> NOMINAL (clear)
  - t = 96.74 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 112.9 s, right: DEGRADED -> NOMINAL (clear)
  - t = 113.08 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 113.22 s, right: DEGRADED -> NOMINAL (clear)
  - t = 135.76 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 135.82 s, right: DEGRADED -> NOMINAL (clear)
  - t = 135.96 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 152.2 s, right: DEGRADED -> NOMINAL (clear)
  - t = 152.34 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 152.54 s, right: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.3 % of the nominal commands.
- ServoJ commands streamed: 17352; late control ticks: 0.
- Controller replies read: {'right': 8676, 'left': 8676}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
