# Simulation: task t7 (2026-11-23 11:37)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; L17 scan decision: cut (b aligned 0.85); plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 57.38 s** (both tips settled within 4.3 mm of the plan's end); plan 56.6 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.8 mm, left 2.1 mm (to the task goal: right 1.8 / left 2.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 19.2 mm, left 2.8 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 62.8 | 46 |
| shaft - shaft (surface) | 31.1 | 20 |
| shaft - camera pole | 99.9 | 20 |
| shaft - camera | 104.4 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 115.8 | 103.3 |
| camera | 262.9 | 280.7 |
| depth limit | 16.7 | 14.6 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 6:
  - t = 0.1 s, right: NOMINAL -> DEGRADED (residual)
  - t = 0.24 s, right: DEGRADED -> NOMINAL (clear)
  - t = 19.78 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 37.06 s, right: DEGRADED -> NOMINAL (clear)
  - t = 19.82 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 38.16 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 2:
  - right: residual: first at t = 0.1 s, 5 ticks
  - right: schedule: first at t = 0.12 s, 170 ticks
- SCOTS filter changed 0.2 % of the nominal commands.
- ServoJ commands streamed: 6010; late control ticks: 0.
- Controller replies read: {'right': 3005, 'left': 3005}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
