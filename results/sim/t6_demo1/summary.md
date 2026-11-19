# Simulation: task t6 (2026-11-19 21:33)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (cut (geometric; certified by plan.check)).
- **Task time: 31.16 s** (both tips settled within 4.3 mm of the plan's end); plan 31.6 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.6 mm, left 2.3 mm (to the task goal: right 1.6 / left 2.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.3 mm, left 4.2 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 57.7 | 46 |
| shaft - shaft (surface) | 49.7 | 20 |
| shaft - camera pole | 97.7 | 20 |
| shaft - camera | 101.6 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 99.2 | 59.5 |
| frame back | 53.8 | 98.1 |
| frame right | 66.8 | 120.8 |
| frame left | 103.6 | 70.5 |
| load cells +x | 56.5 | 26.9 |
| load cells -x | 20.7 | 68.0 |
| load cells +y | 19.2 | 55.7 |
| load cells -y | 62.4 | 26.2 |
| camera pole | 142.2 | 101.3 |
| camera | 283.2 | 280.6 |
| depth limit | 13.2 | 15.3 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 7.7 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 23.14 s, right: DEGRADED -> NOMINAL (clear)
  - t = 7.32 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 23.44 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 3.0 % of the nominal commands.
- ServoJ commands streamed: 3464; late control ticks: 0.
- Controller replies read: {'right': 1732, 'left': 1732}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
