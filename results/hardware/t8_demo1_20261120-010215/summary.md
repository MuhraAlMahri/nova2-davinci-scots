# Simulation: task t8 (2026-11-20 01:04)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (side cut (geometric; certified by plan.check)).
- **Task time: 70.48 s** (both tips settled within 4.3 mm of the plan's end); plan 70.6 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.3 mm, left 2.2 mm (to the task goal: right 0.3 / left 2.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 12.2 mm, left 8.4 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 53.7 | 46 |
| shaft - shaft (surface) | 45.7 | 20 |
| shaft - camera pole | 97.3 | 20 |
| shaft - camera | 117.9 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 130.6 | 100.8 |
| camera | 284.2 | 281.9 |
| depth limit | 14.2 | 25.7 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 10:
  - t = 0.2 s, right: NOMINAL -> DEGRADED (residual)
  - t = 0.3 s, right: DEGRADED -> NOMINAL (clear)
  - t = 0.36 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 0.42 s, right: DEGRADED -> NOMINAL (clear)
  - t = 9.14 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 57.38 s, right: DEGRADED -> NOMINAL (clear)
  - t = 0.2 s, left: NOMINAL -> DEGRADED (residual)
  - t = 0.3 s, left: DEGRADED -> NOMINAL (clear)
  - t = 9.2 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 61.22 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 3:
  - right: residual: first at t = 0.2 s, 5 ticks
  - right: schedule: first at t = 0.36 s, 3 ticks
  - left: residual: first at t = 0.2 s, 5 ticks
- SCOTS filter changed 2.8 % of the nominal commands.
- ServoJ commands streamed: 7384; late control ticks: 0.
- Controller replies read: {'right': 3692, 'left': 3692}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
