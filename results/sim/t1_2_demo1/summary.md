# Simulation: task t1_2 (2026-11-16 14:56)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (sequence (swap_around forward, swap back; certified by plan.check)).
- **Task time: 23.8 s** (both tips settled within 4.3 mm of the plan's end); plan 25.1 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.4 mm, left 1.0 mm (to the task goal: right 1.4 / left 1.0 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.2 mm, left 4.7 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 72.3 | 46 |
| shaft - shaft (surface) | 33.0 | 20 |
| shaft - camera pole | 99.0 | 20 |
| shaft - camera | 113.9 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 164.2 | 116.7 |
| frame back | 108.2 | 57.9 |
| frame right | 108.6 | 71.5 |
| frame left | 134.0 | 121.2 |
| load cells +x | 103.0 | 75.9 |
| load cells -x | 95.9 | 35.7 |
| load cells +y | 94.0 | 33.0 |
| load cells -y | 133.1 | 77.2 |
| camera pole | 109.0 | 102.4 |
| camera | 263.8 | 281.3 |
| depth limit | 89.7 | 29.0 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 2:
  - t = 16.94 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 21.04 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 2814; late control ticks: 0.
- Controller replies read: {'right': 1407, 'left': 1407}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
