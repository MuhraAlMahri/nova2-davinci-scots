# Simulation: task t1_2 (2026-11-18 17:35)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the back end, re-checked (sequence (swap_around forward, swap_around back; certified by plan.check)).
- **Task time: 24.78 s** (both tips settled within 4.3 mm of the plan's end); plan 26.2 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.9 mm, left 0.9 mm (to the task goal: right 0.9 / left 0.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.1 mm, left 4.6 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 81.4 | 46 |
| shaft - shaft (surface) | 40.8 | 20 |
| shaft - camera pole | 99.1 | 20 |
| shaft - camera | 102.8 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 164.4 | 122.2 |
| frame back | 107.7 | 108.2 |
| frame right | 108.3 | 109.1 |
| frame left | 133.4 | 132.8 |
| load cells +x | 118.3 | 116.7 |
| load cells -x | 103.9 | 104.1 |
| load cells +y | 103.5 | 104.1 |
| load cells -y | 131.8 | 105.4 |
| camera pole | 109.0 | 102.6 |
| camera | 282.5 | 281.6 |
| depth limit | 99.5 | 100.1 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 2924; late control ticks: 0.
- Controller replies read: {'right': 1462, 'left': 1462}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
