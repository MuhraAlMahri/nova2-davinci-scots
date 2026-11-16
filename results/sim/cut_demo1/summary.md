# Simulation: task cut (2026-11-16 16:45)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (cut (geometric; certified by plan.check)).
- **Task time: 40.58 s** (both tips settled within 4.3 mm of the plan's end); plan 41.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.1 mm, left 0.9 mm (to the task goal: right 1.1 / left 0.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.7 mm, left 4.0 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 65.4 | 46 |
| shaft - shaft (surface) | 57.4 | 20 |
| shaft - camera pole | 98.9 | 20 |
| shaft - camera | 103.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 74.2 | 92.1 |
| frame back | 49.3 | 68.6 |
| frame right | 90.8 | 150.6 |
| frame left | 98.8 | 42.5 |
| load cells +x | 74.0 | 25.4 |
| load cells -x | 20.6 | 80.7 |
| load cells +y | 24.7 | 43.3 |
| load cells -y | 25.1 | 43.0 |
| camera pole | 139.7 | 102.4 |
| camera | 284.0 | 279.3 |
| depth limit | 12.9 | 20.4 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 15.08 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 25.18 s, right: DEGRADED -> NOMINAL (clear)
  - t = 10.92 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 29.22 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 14.7 % of the nominal commands.
- ServoJ commands streamed: 4402; late control ticks: 0.
- Controller replies read: {'right': 2201, 'left': 2201}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
