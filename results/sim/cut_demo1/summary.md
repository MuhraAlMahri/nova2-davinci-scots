# Simulation: task cut (2026-11-19 21:31)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (cut (geometric; certified by plan.check)).
- **Task time: 22.2 s** (both tips settled within 4.3 mm of the plan's end); plan 22.6 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 3.0 mm, left 2.4 mm (to the task goal: right 3.0 / left 2.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.4 mm, left 4.7 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 62.9 | 46 |
| shaft - shaft (surface) | 54.9 | 20 |
| shaft - camera pole | 97.7 | 20 |
| shaft - camera | 101.4 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 67.6 | 85.8 |
| frame back | 55.3 | 71.3 |
| frame right | 71.5 | 133.3 |
| frame left | 118.3 | 58.6 |
| load cells +x | 70.7 | 20.3 |
| load cells -x | 22.3 | 80.3 |
| load cells +y | 19.2 | 32.0 |
| load cells -y | 32.0 | 50.1 |
| camera pole | 142.8 | 101.3 |
| camera | 283.2 | 280.6 |
| depth limit | 12.4 | 15.4 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 5.82 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 16.02 s, right: DEGRADED -> NOMINAL (clear)
  - t = 5.52 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 16.22 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 8.6 % of the nominal commands.
- ServoJ commands streamed: 2564; late control ticks: 0.
- Controller replies read: {'right': 1282, 'left': 1282}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
