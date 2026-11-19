# Simulation: task t4 (2026-11-20 00:09)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- **T4 sponge move [8.0, 0.0] mm:** hold at 4.62 s (plan clock 4.62 s), resume at 8.64 s (plan clock 4.86 s); held 4.02 s
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (cross (geometric; certified by plan.check)).
- **Task time: 15.86 s** (both tips settled within 4.3 mm of the plan's end); plan 11.5 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.6 mm, left 0.9 mm (to the task goal: right 1.6 / left 0.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.4 mm, left 5.3 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 72.8 | 46 |
| shaft - shaft (surface) | 33.3 | 20 |
| shaft - camera pole | 99.4 | 20 |
| shaft - camera | 111.2 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 116.7 | 103.0 |
| camera | 265.6 | 283.7 |
| depth limit | 129.5 | 69.9 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 1936; late control ticks: 0.
- Controller replies read: {'right': 968, 'left': 968}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
