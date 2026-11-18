# Simulation: task t5 (2026-11-18 18:14)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (cut (geometric; certified by plan.check)).
- **Task time: 40.0 s** (both tips settled within 4.3 mm of the plan's end); plan 40.1 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.4 mm, left 1.1 mm (to the task goal: right 0.4 / left 1.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 11.9 mm, left 4.3 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 54.6 | 46 |
| shaft - shaft (surface) | 46.6 | 20 |
| shaft - camera pole | 98.7 | 20 |
| shaft - camera | 103.3 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 89.5 | 90.7 |
| frame back | 66.5 | 66.7 |
| frame right | 65.3 | 139.5 |
| frame left | 113.5 | 53.0 |
| load cells +x | 66.1 | 19.5 |
| load cells -x | 19.1 | 86.4 |
| load cells +y | 26.8 | 30.7 |
| load cells -y | 53.1 | 55.9 |
| camera pole | 143.1 | 102.2 |
| camera | 283.9 | 279.2 |
| depth limit | 13.1 | 15.5 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 14.9 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 24.28 s, right: DEGRADED -> NOMINAL (clear)
  - t = 10.24 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 28.82 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 14.7 % of the nominal commands.
- ServoJ commands streamed: 4342; late control ticks: 0.
- Controller replies read: {'right': 2171, 'left': 2171}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
