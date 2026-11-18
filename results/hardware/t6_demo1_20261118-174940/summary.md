# Simulation: task t6 (2026-11-18 17:50)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (cut (geometric; certified by plan.check)).
- **Task time: 46.0 s** (both tips settled within 4.3 mm of the plan's end); plan 46.4 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.7 mm, left 2.2 mm (to the task goal: right 2.7 / left 2.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 9.0 mm, left 4.7 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 62.6 | 46 |
| shaft - shaft (surface) | 54.6 | 20 |
| shaft - camera pole | 98.1 | 20 |
| shaft - camera | 102.0 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 91.3 | 91.5 |
| frame back | 64.4 | 65.3 |
| frame right | 81.2 | 149.1 |
| frame left | 94.2 | 36.8 |
| load cells +x | 69.5 | 19.1 |
| load cells -x | 17.4 | 81.4 |
| load cells +y | 37.9 | 39.7 |
| load cells -y | 40.2 | 41.4 |
| camera pole | 143.1 | 101.8 |
| camera | 283.2 | 279.1 |
| depth limit | 12.4 | 14.5 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 15.08 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 30.68 s, right: DEGRADED -> NOMINAL (clear)
  - t = 10.5 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 35.28 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 1.7 % of the nominal commands.
- ServoJ commands streamed: 4952; late control ticks: 0.
- Controller replies read: {'right': 2475, 'left': 2477}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
