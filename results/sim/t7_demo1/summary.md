# Simulation: task t7 (2026-11-23 17:17)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; L17 scan decision: cut (b aligned 0.85); plan: planned, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 109.28 s** (both tips settled within 4.3 mm of the plan's end); plan 109.9 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.0 mm, left 1.4 mm (to the task goal: right 1.0 / left 1.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 14.7 mm, left 5.0 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 63.3 | 46 |
| shaft - shaft (surface) | 32.0 | 20 |
| shaft - camera pole | 99.4 | 20 |
| shaft - camera | 106.9 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 115.7 | 103.0 |
| camera | 263.1 | 281.3 |
| depth limit | 16.0 | 15.2 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 14:
  - t = 25.04 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 33.16 s, right: DEGRADED -> NOMINAL (clear)
  - t = 36.0 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 44.02 s, right: DEGRADED -> NOMINAL (clear)
  - t = 46.96 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 54.64 s, right: DEGRADED -> NOMINAL (clear)
  - t = 57.52 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 65.34 s, right: DEGRADED -> NOMINAL (clear)
  - t = 68.16 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 76.02 s, right: DEGRADED -> NOMINAL (clear)
  - t = 78.88 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 86.78 s, right: DEGRADED -> NOMINAL (clear)
  - t = 19.9 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 91.84 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 1:
  - right: schedule: first at t = 29.2 s, 74 ticks
- SCOTS filter changed 0.1 % of the nominal commands.
- ServoJ commands streamed: 11340; late control ticks: 0.
- Controller replies read: {'right': 5670, 'left': 5670}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
