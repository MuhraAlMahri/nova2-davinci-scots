# Simulation: task probe (2026-11-18 17:37)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (probe (geometric; certified by plan.check)).
- **Task time: 53.1 s** (both tips settled within 4.3 mm of the plan's end); plan 53.5 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.0 mm, left 1.5 mm (to the task goal: right 2.0 / left 1.5 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.2 mm, left 3.6 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 90.8 | 46 |
| shaft - shaft (surface) | 82.8 | 20 |
| shaft - camera pole | 99.1 | 20 |
| shaft - camera | 102.9 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 73.1 | 165.5 |
| frame back | 45.0 | 107.1 |
| frame right | 92.0 | 149.2 |
| frame left | 89.4 | 117.8 |
| load cells +x | 64.7 | 112.0 |
| load cells -x | 20.5 | 111.9 |
| load cells +y | 20.6 | 103.1 |
| load cells -y | 23.6 | 131.6 |
| camera pole | 142.9 | 102.6 |
| camera | 284.0 | 271.5 |
| depth limit | 11.5 | 99.1 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 8:
  - t = 6.0 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 12.98 s, right: DEGRADED -> NOMINAL (clear)
  - t = 17.34 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 24.36 s, right: DEGRADED -> NOMINAL (clear)
  - t = 27.96 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 34.94 s, right: DEGRADED -> NOMINAL (clear)
  - t = 39.5 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 46.3 s, right: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.4 % of the nominal commands.
- ServoJ commands streamed: 5652; late control ticks: 0.
- Controller replies read: {'right': 2826, 'left': 2826}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
