# Simulation: task t5 (2026-11-16 16:53)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (cut (geometric; certified by plan.check)).
- **Task time: 41.02 s** (both tips settled within 4.3 mm of the plan's end); plan 41.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.8 mm, left 1.7 mm (to the task goal: right 2.8 / left 1.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 11.3 mm, left 3.9 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 54.6 | 46 |
| shaft - shaft (surface) | 46.6 | 20 |
| shaft - camera pole | 99.5 | 20 |
| shaft - camera | 103.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 105.6 | 108.5 |
| frame back | 51.2 | 53.7 |
| frame right | 87.2 | 150.6 |
| frame left | 90.3 | 37.7 |
| load cells +x | 65.6 | 24.7 |
| load cells -x | 19.0 | 87.5 |
| load cells +y | 26.4 | 33.4 |
| load cells -y | 53.8 | 59.0 |
| camera pole | 138.8 | 103.0 |
| camera | 284.2 | 275.7 |
| depth limit | 13.2 | 20.7 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 14.8 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 24.16 s, right: DEGRADED -> NOMINAL (clear)
  - t = 10.66 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 28.3 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 15.3 % of the nominal commands.
- ServoJ commands streamed: 4436; late control ticks: 0.
- Controller replies read: {'right': 2218, 'left': 2218}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
