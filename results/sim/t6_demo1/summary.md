# Simulation: task t6 (2026-11-18 18:15)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (cut (geometric; certified by plan.check)).
- **Task time: 47.54 s** (both tips settled within 4.3 mm of the plan's end); plan 47.8 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.5 mm, left 1.2 mm (to the task goal: right 1.5 / left 1.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 11.3 mm, left 4.1 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 62.9 | 46 |
| shaft - shaft (surface) | 54.9 | 20 |
| shaft - camera pole | 99.5 | 20 |
| shaft - camera | 103.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 77.5 | 76.4 |
| frame back | 78.3 | 80.8 |
| frame right | 59.3 | 133.5 |
| frame left | 118.6 | 58.5 |
| load cells +x | 71.1 | 20.3 |
| load cells -x | 17.6 | 80.5 |
| load cells +y | 37.2 | 40.1 |
| load cells -y | 41.8 | 41.4 |
| camera pole | 143.0 | 103.0 |
| camera | 283.3 | 279.9 |
| depth limit | 13.1 | 15.4 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 15.8 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 31.26 s, right: DEGRADED -> NOMINAL (clear)
  - t = 11.12 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 35.82 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 20.0 % of the nominal commands.
- ServoJ commands streamed: 5090; late control ticks: 0.
- Controller replies read: {'right': 2545, 'left': 2545}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
