# Simulation: task cut (2026-11-16 17:37)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (cut (geometric; certified by plan.check)).
- **Task time: 40.58 s** (both tips settled within 4.3 mm of the plan's end); plan 41.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.1 mm, left 1.5 mm (to the task goal: right 2.1 / left 1.5 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.9 mm, left 3.6 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 66.0 | 46 |
| shaft - shaft (surface) | 58.0 | 20 |
| shaft - camera pole | 98.1 | 20 |
| shaft - camera | 102.9 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 72.7 | 90.0 |
| frame back | 49.9 | 70.0 |
| frame right | 92.0 | 149.9 |
| frame left | 97.2 | 40.4 |
| load cells +x | 72.4 | 24.1 |
| load cells -x | 20.6 | 82.4 |
| load cells +y | 24.7 | 44.7 |
| load cells -y | 23.3 | 41.4 |
| camera pole | 139.3 | 101.6 |
| camera | 283.2 | 279.3 |
| depth limit | 11.7 | 19.6 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 15.02 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 25.36 s, right: DEGRADED -> NOMINAL (clear)
  - t = 11.0 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 29.38 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 4.0 % of the nominal commands.
- ServoJ commands streamed: 4412; late control ticks: 0.
- Controller replies read: {'right': 2207, 'left': 2205}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
