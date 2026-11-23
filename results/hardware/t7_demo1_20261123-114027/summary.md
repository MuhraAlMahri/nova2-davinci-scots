# Simulation: task t7 (2026-11-23 11:42)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; L17 scan decision: cut (b aligned 0.85); plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 60.62 s** (both tips settled within 4.3 mm of the plan's end); plan 53.0 s, run x1.15 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.4 mm, left 2.5 mm (to the task goal: right 2.4 / left 2.5 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 16.1 mm, left 6.4 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 63.0 | 46 |
| shaft - shaft (surface) | 31.4 | 20 |
| shaft - camera pole | 97.8 | 20 |
| shaft - camera | 104.0 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 116.7 | 101.2 |
| camera | 262.2 | 280.3 |
| depth limit | 14.5 | 14.3 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 20.44 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 39.08 s, right: DEGRADED -> NOMINAL (clear)
  - t = 20.46 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 40.6 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 1:
  - right: schedule: first at t = 30.18 s, 89 ticks
- SCOTS filter changed 0.2 % of the nominal commands.
- ServoJ commands streamed: 6480; late control ticks: 0.
- Controller replies read: {'right': 3241, 'left': 3239}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
