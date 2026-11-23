# Simulation: task t6 (2026-11-20 12:48)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 99.36 s** (both tips settled within 4.3 mm of the plan's end); plan 99.8 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.1 mm, left 2.9 mm (to the task goal: right 2.1 / left 2.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 10.2 mm, left 4.2 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 59.5 | 46 |
| shaft - shaft (surface) | 51.5 | 20 |
| shaft - camera pole | 97.0 | 20 |
| shaft - camera | 112.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 130.3 | 100.5 |
| camera | 282.7 | 280.2 |
| depth limit | 15.6 | 14.7 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 6:
  - t = 0.2 s, right: NOMINAL -> DEGRADED (residual)
  - t = 0.3 s, right: DEGRADED -> NOMINAL (clear)
  - t = 8.98 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 89.06 s, right: DEGRADED -> NOMINAL (clear)
  - t = 8.92 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 90.16 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 1:
  - right: residual: first at t = 0.2 s, 5 ticks
- SCOTS filter changed 0.1 % of the nominal commands.
- ServoJ commands streamed: 10284; late control ticks: 0.
- Controller replies read: {'right': 5142, 'left': 5142}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
