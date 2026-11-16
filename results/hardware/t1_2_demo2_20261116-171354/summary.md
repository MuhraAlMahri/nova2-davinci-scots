# Simulation: task t1_2 (2026-11-16 17:15)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 2 legs at 36 mm/s cap; plan: cache, demo 2 legs from the back end, re-checked (sequence (swap_around forward, swap_around back; certified by plan.check)).
- **Task time: 52.06 s** (both tips settled within 4.3 mm of the plan's end); plan 53.4 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.8 mm, left 0.9 mm (to the task goal: right 0.8 / left 0.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.2 mm, left 4.8 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 80.4 | 46 |
| shaft - shaft (surface) | 41.0 | 20 |
| shaft - camera pole | 98.9 | 20 |
| shaft - camera | 102.6 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 164.9 | 122.5 |
| frame back | 107.9 | 108.4 |
| frame right | 108.4 | 109.4 |
| frame left | 133.8 | 132.9 |
| load cells +x | 118.7 | 116.9 |
| load cells -x | 104.1 | 104.4 |
| load cells +y | 103.7 | 104.4 |
| load cells -y | 131.7 | 105.6 |
| camera pole | 109.3 | 102.3 |
| camera | 282.4 | 281.3 |
| depth limit | 99.6 | 100.3 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 5642; late control ticks: 0.
- Controller replies read: {'right': 2821, 'left': 2821}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
