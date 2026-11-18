# Simulation: task t6 (2026-11-18 18:20)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the back end, re-checked (cut (geometric; certified by plan.check)).
- **Task time: 47.42 s** (both tips settled within 4.3 mm of the plan's end); plan 47.8 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.2 mm, left 1.6 mm (to the task goal: right 1.2 / left 1.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 10.1 mm, left 4.1 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 62.4 | 46 |
| shaft - shaft (surface) | 54.4 | 20 |
| shaft - camera pole | 98.0 | 20 |
| shaft - camera | 102.9 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 75.9 | 76.7 |
| frame back | 79.3 | 79.9 |
| frame right | 59.0 | 133.4 |
| frame left | 117.7 | 58.1 |
| load cells +x | 70.2 | 19.5 |
| load cells -x | 16.6 | 80.3 |
| load cells +y | 37.7 | 39.2 |
| load cells -y | 40.0 | 41.5 |
| camera pole | 143.2 | 101.6 |
| camera | 284.1 | 280.2 |
| depth limit | 11.9 | 14.6 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 15.74 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 31.44 s, right: DEGRADED -> NOMINAL (clear)
  - t = 11.2 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 35.98 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 1.6 % of the nominal commands.
- ServoJ commands streamed: 5506; late control ticks: 0.
- Controller replies read: {'right': 2625, 'left': 2880}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
