# Simulation: task t5 (2026-11-20 12:45)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 67.56 s** (both tips settled within 4.3 mm of the plan's end); plan 68.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.4 mm, left 1.4 mm (to the task goal: right 1.4 / left 1.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.3 mm, left 3.7 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 54.0 | 46 |
| shaft - shaft (surface) | 46.0 | 20 |
| shaft - camera pole | 98.6 | 20 |
| shaft - camera | 113.5 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 130.7 | 102.2 |
| camera | 283.3 | 281.8 |
| depth limit | 15.0 | 14.8 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 10.42 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 55.6 s, right: DEGRADED -> NOMINAL (clear)
  - t = 10.42 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 56.84 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.1 % of the nominal commands.
- ServoJ commands streamed: 8127; late control ticks: 0.
- Controller replies read: {'right': 4174, 'left': 3953}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
