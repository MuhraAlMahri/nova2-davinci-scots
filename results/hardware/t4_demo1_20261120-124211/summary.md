# Simulation: task t4 (2026-11-20 12:42)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- **T4 sponge move [8.0, 0.0] mm:** never signalled
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (cross (geometric; certified by plan.check)).
- **Task time: 10.18 s** (both tips settled within 4.3 mm of the plan's end); plan 11.5 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.3 mm, left 0.4 mm (to the task goal: right 1.3 / left 0.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.5 mm, left 4.9 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 72.7 | 46 |
| shaft - shaft (surface) | 32.4 | 20 |
| shaft - camera pole | 98.4 | 20 |
| shaft - camera | 109.0 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 116.9 | 101.9 |
| camera | 262.9 | 281.2 |
| depth limit | 129.3 | 69.0 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 1563; late control ticks: 0.
- Controller replies read: {'right': 831, 'left': 732}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
