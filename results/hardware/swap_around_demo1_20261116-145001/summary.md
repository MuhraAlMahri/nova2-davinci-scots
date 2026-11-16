# Simulation: task swap_around (2026-11-16 14:50)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the back end, re-checked (orbit (geometric; certified by plan.check)).
- **Task time: 11.18 s** (both tips settled within 4.3 mm of the plan's end); plan 12.6 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.2 mm, left 0.9 mm (to the task goal: right 90.3 / left 113.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.9 mm, left 4.5 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 81.1 | 46 |
| shaft - shaft (surface) | 43.8 | 20 |
| shaft - camera pole | 99.1 | 20 |
| shaft - camera | 113.2 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 164.1 | 122.6 |
| frame back | 107.8 | 108.6 |
| frame right | 108.3 | 109.6 |
| frame left | 134.0 | 133.3 |
| load cells +x | 103.3 | 99.0 |
| load cells -x | 95.9 | 94.6 |
| load cells +y | 93.6 | 94.6 |
| load cells -y | 134.1 | 96.3 |
| camera pole | 109.2 | 102.6 |
| camera | 282.4 | 281.0 |
| depth limit | 89.5 | 90.5 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 1564; late control ticks: 0.
- Controller replies read: {'right': 782, 'left': 782}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
