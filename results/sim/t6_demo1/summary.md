# Simulation: task t6 (2026-11-18 17:11)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (cut (geometric; certified by plan.check)).
- **Task time: 46.08 s** (both tips settled within 4.3 mm of the plan's end); plan 46.4 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.4 mm, left 0.8 mm (to the task goal: right 2.4 / left 0.8 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 10.6 mm, left 4.9 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 62.9 | 46 |
| shaft - shaft (surface) | 54.9 | 20 |
| shaft - camera pole | 98.9 | 20 |
| shaft - camera | 103.4 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 91.9 | 92.6 |
| frame back | 64.1 | 64.9 |
| frame right | 80.5 | 150.6 |
| frame left | 95.6 | 38.2 |
| load cells +x | 70.9 | 20.3 |
| load cells -x | 17.5 | 80.8 |
| load cells +y | 37.9 | 39.3 |
| load cells -y | 41.0 | 42.4 |
| camera pole | 143.1 | 102.4 |
| camera | 282.7 | 278.1 |
| depth limit | 13.0 | 15.5 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 14.98 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 30.56 s, right: DEGRADED -> NOMINAL (clear)
  - t = 10.44 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 35.12 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 20.6 % of the nominal commands.
- ServoJ commands streamed: 4946; late control ticks: 0.
- Controller replies read: {'right': 2473, 'left': 2473}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
