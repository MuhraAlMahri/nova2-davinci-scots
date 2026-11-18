# Simulation: task t6 (2026-11-18 18:23)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (cut (geometric; certified by plan.check)).
- **Task time: 49.74 s** (both tips settled within 4.3 mm of the plan's end); plan 50.2 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.2 mm, left 1.1 mm (to the task goal: right 1.2 / left 1.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.3 mm, left 4.1 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 57.7 | 46 |
| shaft - shaft (surface) | 49.7 | 20 |
| shaft - camera pole | 99.0 | 20 |
| shaft - camera | 103.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 99.2 | 59.5 |
| frame back | 53.8 | 98.1 |
| frame right | 66.8 | 120.8 |
| frame left | 103.6 | 70.5 |
| load cells +x | 56.5 | 27.0 |
| load cells -x | 20.7 | 68.0 |
| load cells +y | 19.2 | 55.8 |
| load cells -y | 62.4 | 26.3 |
| camera pole | 142.0 | 102.5 |
| camera | 284.2 | 280.4 |
| depth limit | 13.2 | 15.4 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 17.0 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 32.44 s, right: DEGRADED -> NOMINAL (clear)
  - t = 12.42 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 37.02 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 19.0 % of the nominal commands.
- ServoJ commands streamed: 5322; late control ticks: 0.
- Controller replies read: {'right': 2661, 'left': 2661}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
