# Simulation: task probe (2026-11-16 15:35)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (probe (geometric; certified by plan.check)).
- **Task time: 53.12 s** (both tips settled within 4.3 mm of the plan's end); plan 53.5 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.7 mm, left 1.0 mm (to the task goal: right 0.7 / left 1.0 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.7 mm, left 3.9 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 90.9 | 46 |
| shaft - shaft (surface) | 82.9 | 20 |
| shaft - camera pole | 99.3 | 20 |
| shaft - camera | 103.5 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 74.3 | 165.5 |
| frame back | 45.3 | 107.3 |
| frame right | 90.8 | 149.7 |
| frame left | 90.9 | 118.2 |
| load cells +x | 66.2 | 111.9 |
| load cells -x | 20.7 | 112.3 |
| load cells +y | 21.1 | 103.3 |
| load cells -y | 25.1 | 131.6 |
| camera pole | 143.1 | 102.8 |
| camera | 284.1 | 271.3 |
| depth limit | 12.4 | 99.3 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 8:
  - t = 5.98 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 12.78 s, right: DEGRADED -> NOMINAL (clear)
  - t = 17.52 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 24.28 s, right: DEGRADED -> NOMINAL (clear)
  - t = 28.02 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 34.84 s, right: DEGRADED -> NOMINAL (clear)
  - t = 39.46 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 46.2 s, right: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.4 % of the nominal commands.
- ServoJ commands streamed: 5652; late control ticks: 0.
- Controller replies read: {'right': 2826, 'left': 2826}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
