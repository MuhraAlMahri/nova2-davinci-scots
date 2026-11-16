# Simulation: task t1_2 (2026-11-16 14:59)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 2 legs at 36 mm/s cap; plan: cache, demo 2 legs from the forward end, re-checked (sequence (swap_around forward, swap back; certified by plan.check)).
- **Task time: 49.84 s** (both tips settled within 4.3 mm of the plan's end); plan 51.2 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.7 mm, left 1.1 mm (to the task goal: right 0.7 / left 1.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.3 mm, left 4.9 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 71.6 | 46 |
| shaft - shaft (surface) | 31.6 | 20 |
| shaft - camera pole | 98.9 | 20 |
| shaft - camera | 113.4 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 164.1 | 116.4 |
| frame back | 107.8 | 57.2 |
| frame right | 108.3 | 71.1 |
| frame left | 133.4 | 121.1 |
| load cells +x | 102.7 | 75.6 |
| load cells -x | 95.8 | 34.8 |
| load cells +y | 93.6 | 33.8 |
| load cells -y | 133.1 | 77.2 |
| camera pole | 109.6 | 102.5 |
| camera | 262.7 | 280.7 |
| depth limit | 89.5 | 29.4 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 16.92 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 20.96 s, left: DEGRADED -> NOMINAL (clear)
  - t = 29.32 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 33.5 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 5422; late control ticks: 0.
- Controller replies read: {'right': 2711, 'left': 2711}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
