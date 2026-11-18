# Simulation: task cut (2026-11-18 18:13)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (cut (geometric; certified by plan.check)).
- **Task time: 40.76 s** (both tips settled within 4.3 mm of the plan's end); plan 41.2 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.4 mm, left 0.6 mm (to the task goal: right 1.4 / left 0.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.4 mm, left 4.1 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 62.9 | 46 |
| shaft - shaft (surface) | 54.9 | 20 |
| shaft - camera pole | 99.0 | 20 |
| shaft - camera | 103.5 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 67.6 | 85.9 |
| frame back | 55.3 | 71.4 |
| frame right | 71.5 | 133.4 |
| frame left | 118.3 | 58.7 |
| load cells +x | 70.7 | 20.4 |
| load cells -x | 22.3 | 80.4 |
| load cells +y | 19.2 | 32.1 |
| load cells -y | 32.0 | 50.2 |
| camera pole | 142.8 | 102.5 |
| camera | 284.2 | 279.9 |
| depth limit | 12.4 | 15.5 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 15.12 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 25.32 s, right: DEGRADED -> NOMINAL (clear)
  - t = 10.54 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 29.82 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 14.9 % of the nominal commands.
- ServoJ commands streamed: 4422; late control ticks: 0.
- Controller replies read: {'right': 2211, 'left': 2211}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
