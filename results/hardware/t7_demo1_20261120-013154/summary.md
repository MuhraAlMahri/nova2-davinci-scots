# Simulation: task t7 (2026-11-20 01:34)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 67.7 s** (both tips settled within 4.3 mm of the plan's end); plan 69.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.8 mm, left 1.1 mm (to the task goal: right 0.8 / left 1.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.4 mm, left 4.9 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 72.0 | 46 |
| shaft - shaft (surface) | 30.3 | 20 |
| shaft - camera pole | 98.5 | 20 |
| shaft - camera | 114.2 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 117.3 | 101.9 |
| camera | 263.2 | 281.5 |
| depth limit | 15.0 | 25.7 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 19.42 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 46.28 s, right: DEGRADED -> NOMINAL (clear)
  - t = 19.48 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 49.04 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 7255; late control ticks: 0.
- Controller replies read: {'right': 3604, 'left': 3650}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
