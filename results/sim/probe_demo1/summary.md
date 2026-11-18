# Simulation: task probe (2026-11-18 18:12)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (probe (geometric; certified by plan.check)).
- **Task time: 51.16 s** (both tips settled within 4.3 mm of the plan's end); plan 51.6 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.1 mm, left 1.6 mm (to the task goal: right 1.1 / left 1.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.1 mm, left 4.0 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 90.3 | 46 |
| shaft - shaft (surface) | 82.3 | 20 |
| shaft - camera pole | 99.3 | 20 |
| shaft - camera | 103.0 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 72.5 | 164.8 |
| frame back | 55.5 | 107.3 |
| frame right | 71.8 | 149.1 |
| frame left | 100.1 | 120.0 |
| load cells +x | 52.9 | 113.5 |
| load cells -x | 22.8 | 125.1 |
| load cells +y | 18.5 | 103.3 |
| load cells -y | 36.6 | 139.6 |
| camera pole | 142.9 | 103.0 |
| camera | 284.0 | 271.9 |
| depth limit | 12.4 | 99.3 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 8:
  - t = 4.66 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 11.58 s, right: DEGRADED -> NOMINAL (clear)
  - t = 15.92 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 22.68 s, right: DEGRADED -> NOMINAL (clear)
  - t = 26.82 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 33.64 s, right: DEGRADED -> NOMINAL (clear)
  - t = 38.16 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 44.9 s, right: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.5 % of the nominal commands.
- ServoJ commands streamed: 5462; late control ticks: 0.
- Controller replies read: {'right': 2731, 'left': 2731}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
