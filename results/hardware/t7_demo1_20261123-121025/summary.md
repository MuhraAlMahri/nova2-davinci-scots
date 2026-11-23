# Simulation: task t7 (2026-11-23 12:12)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; L17 scan decision: cut (b aligned 0.85); plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 60.56 s** (both tips settled within 4.3 mm of the plan's end); plan 61.9 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.6 mm, left 1.8 mm (to the task goal: right 1.6 / left 1.8 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 11.4 mm, left 4.8 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 72.8 | 46 |
| shaft - shaft (surface) | 31.6 | 20 |
| shaft - camera pole | 99.2 | 20 |
| shaft - camera | 114.4 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 116.6 | 102.7 |
| camera | 262.4 | 280.5 |
| depth limit | 14.4 | 14.1 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 6:
  - t = 0.2 s, right: NOMINAL -> DEGRADED (residual)
  - t = 0.3 s, right: DEGRADED -> NOMINAL (clear)
  - t = 17.64 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 42.26 s, right: DEGRADED -> NOMINAL (clear)
  - t = 17.66 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 43.42 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 1:
  - right: residual: first at t = 0.2 s, 5 ticks
- SCOTS filter changed 0.2 % of the nominal commands.
- ServoJ commands streamed: 6494; late control ticks: 0.
- Controller replies read: {'right': 3247, 'left': 3247}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
