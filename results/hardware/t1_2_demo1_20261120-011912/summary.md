# Simulation: task t1_2 (2026-11-20 01:19)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap_around forward, swap_around back; certified by plan.check)).
- **Task time: 23.78 s** (both tips settled within 4.3 mm of the plan's end); plan 25.2 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.2 mm, left 1.0 mm (to the task goal: right 1.2 / left 1.0 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.9 mm, left 4.9 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 80.6 | 46 |
| shaft - shaft (surface) | 40.9 | 20 |
| shaft - camera pole | 99.1 | 20 |
| shaft - camera | 109.5 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 109.2 | 102.7 |
| camera | 282.9 | 281.5 |
| depth limit | 129.2 | 130.1 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 2824; late control ticks: 0.
- Controller replies read: {'right': 1412, 'left': 1412}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
