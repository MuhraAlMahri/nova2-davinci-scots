# Simulation: task t1_2 (2026-11-16 16:42)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap_around forward, swap_around back; certified by plan.check)).
- **Task time: 24.84 s** (both tips settled within 4.3 mm of the plan's end); plan 26.2 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.4 mm, left 1.4 mm (to the task goal: right 1.4 / left 1.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.2 mm, left 4.6 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 81.8 | 46 |
| shaft - shaft (surface) | 40.9 | 20 |
| shaft - camera pole | 98.5 | 20 |
| shaft - camera | 102.6 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| frame front | 164.5 | 122.2 |
| frame back | 108.2 | 108.0 |
| frame right | 108.7 | 108.9 |
| frame left | 134.0 | 133.1 |
| load cells +x | 119.0 | 116.9 |
| load cells -x | 104.3 | 104.0 |
| load cells +y | 104.0 | 104.0 |
| load cells -y | 132.1 | 105.1 |
| camera pole | 109.0 | 102.1 |
| camera | 282.2 | 281.8 |
| depth limit | 100.0 | 100.0 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 2924; late control ticks: 0.
- Controller replies read: {'right': 1462, 'left': 1462}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
