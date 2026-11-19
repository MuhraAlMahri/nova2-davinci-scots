# Simulation: task t5 (2026-11-19 21:32)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (cut (geometric; certified by plan.check)).
- **Task time: 22.44 s** (both tips settled within 4.3 mm of the plan's end); plan 21.5 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.8 mm, left 2.6 mm (to the task goal: right 1.8 / left 2.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 11.9 mm, left 4.5 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 63.1 | 46 |
| shaft - shaft (surface) | 55.1 | 20 |
| shaft - camera pole | 97.7 | 20 |
| shaft - camera | 103.2 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 89.5 | 90.6 |
| frame back | 66.5 | 66.6 |
| frame right | 65.3 | 139.4 |
| frame left | 113.5 | 52.9 |
| load cells +x | 66.1 | 19.1 |
| load cells -x | 19.1 | 86.3 |
| load cells +y | 26.8 | 30.5 |
| load cells -y | 53.1 | 55.8 |
| camera pole | 143.1 | 101.1 |
| camera | 284.0 | 280.7 |
| depth limit | 13.1 | 15.1 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 5.6 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 15.4 s, right: DEGRADED -> NOMINAL (clear)
  - t = 5.3 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 15.86 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 1.2 % of the nominal commands.
- ServoJ commands streamed: 2500; late control ticks: 0.
- Controller replies read: {'right': 1250, 'left': 1250}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
