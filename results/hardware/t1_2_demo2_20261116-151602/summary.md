# Simulation: task t1_2 (2026-11-16 15:17)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 2 legs at 36 mm/s cap; plan: cache, demo 2 legs from the forward end, re-checked (sequence (swap_around forward, swap back; certified by plan.check)).
- **Task time: 49.78 s** (both tips settled within 4.3 mm of the plan's end); plan 51.2 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.6 mm, left 1.2 mm (to the task goal: right 1.6 / left 1.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.1 mm, left 5.2 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 72.5 | 46 |
| shaft - shaft (surface) | 31.7 | 20 |
| shaft - camera pole | 98.7 | 20 |
| shaft - camera | 112.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 164.1 | 116.6 |
| frame back | 107.7 | 56.6 |
| frame right | 108.3 | 70.6 |
| frame left | 133.6 | 120.5 |
| load cells +x | 102.8 | 75.6 |
| load cells -x | 95.8 | 34.6 |
| load cells +y | 93.5 | 33.8 |
| load cells -y | 132.8 | 77.5 |
| camera pole | 109.3 | 102.2 |
| camera | 263.7 | 281.1 |
| depth limit | 89.5 | 29.7 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 16.84 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 20.96 s, left: DEGRADED -> NOMINAL (clear)
  - t = 29.34 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 33.44 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 5596; late control ticks: 0.
- Controller replies read: {'right': 2881, 'left': 2715}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
