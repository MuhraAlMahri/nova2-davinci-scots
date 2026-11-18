# Simulation: task t5 (2026-11-18 17:49)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (cut (geometric; certified by plan.check)).
- **Task time: 41.54 s** (both tips settled within 4.3 mm of the plan's end); plan 42.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.6 mm, left 2.1 mm (to the task goal: right 2.6 / left 2.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 9.4 mm, left 3.6 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 54.5 | 46 |
| shaft - shaft (surface) | 46.5 | 20 |
| shaft - camera pole | 98.3 | 20 |
| shaft - camera | 102.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 104.3 | 104.9 |
| frame back | 52.0 | 52.5 |
| frame right | 88.4 | 149.2 |
| frame left | 88.7 | 32.6 |
| load cells +x | 64.0 | 18.5 |
| load cells -x | 19.1 | 86.9 |
| load cells +y | 26.6 | 30.9 |
| load cells -y | 52.4 | 55.0 |
| camera pole | 138.0 | 101.9 |
| camera | 282.4 | 275.9 |
| depth limit | 12.6 | 14.5 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 15.2 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 24.48 s, right: DEGRADED -> NOMINAL (clear)
  - t = 10.7 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 29.08 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.3 % of the nominal commands.
- ServoJ commands streamed: 5371; late control ticks: 0.
- Controller replies read: {'right': 2711, 'left': 2660}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
