# Simulation: task t7 (2026-11-23 11:28)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; L17 scan decision: cut (b aligned 0.85); plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 55.5 s** (both tips settled within 4.3 mm of the plan's end); plan 56.6 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.7 mm, left 1.7 mm (to the task goal: right 1.7 / left 1.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 17.2 mm, left 2.9 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 60.9 | 46 |
| shaft - shaft (surface) | 30.5 | 20 |
| shaft - camera pole | 98.7 | 20 |
| shaft - camera | 105.8 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 115.4 | 102.2 |
| camera | 264.1 | 280.7 |
| depth limit | 16.4 | 14.5 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 6:
  - t = 0.1 s, right: NOMINAL -> DEGRADED (residual)
  - t = 0.28 s, right: DEGRADED -> NOMINAL (clear)
  - t = 19.76 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 35.18 s, right: DEGRADED -> NOMINAL (clear)
  - t = 19.86 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 36.38 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 2:
  - right: residual: first at t = 0.1 s, 5 ticks
  - right: schedule: first at t = 0.12 s, 8 ticks
- SCOTS filter changed 0.3 % of the nominal commands.
- ServoJ commands streamed: 5968; late control ticks: 0.
- Controller replies read: {'right': 2984, 'left': 2984}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
