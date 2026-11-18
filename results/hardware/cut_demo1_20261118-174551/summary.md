# Simulation: task cut (2026-11-18 17:46)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (cut (geometric; certified by plan.check)).
- **Task time: 41.62 s** (both tips settled within 4.3 mm of the plan's end); plan 42.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.9 mm, left 1.2 mm (to the task goal: right 1.9 / left 1.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.6 mm, left 3.7 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 66.0 | 46 |
| shaft - shaft (surface) | 58.0 | 20 |
| shaft - camera pole | 98.5 | 20 |
| shaft - camera | 103.3 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 73.0 | 89.5 |
| frame back | 49.7 | 67.4 |
| frame right | 91.9 | 149.2 |
| frame left | 97.3 | 37.1 |
| load cells +x | 72.5 | 19.3 |
| load cells -x | 20.7 | 81.3 |
| load cells +y | 24.6 | 41.6 |
| load cells -y | 23.7 | 39.6 |
| camera pole | 139.1 | 101.9 |
| camera | 283.9 | 279.2 |
| depth limit | 11.9 | 14.7 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 15.54 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 25.84 s, right: DEGRADED -> NOMINAL (clear)
  - t = 11.02 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 30.36 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 3.9 % of the nominal commands.
- ServoJ commands streamed: 4502; late control ticks: 0.
- Controller replies read: {'right': 2251, 'left': 2251}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
