# Simulation: task t7 (2026-11-23 17:56)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; L17 scan decision: cut (b aligned 0.85); plan: planned, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 80.04 s** (both tips settled within 4.3 mm of the plan's end); plan 70.7 s, run x1.15 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.0 mm, left 2.5 mm (to the task goal: right 2.0 / left 2.5 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 9.8 mm, left 6.7 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 63.3 | 46 |
| shaft - shaft (surface) | 26.8 | 20 |
| shaft - camera pole | 97.5 | 20 |
| shaft - camera | 105.5 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 115.6 | 100.9 |
| camera | 262.7 | 280.5 |
| depth limit | 14.8 | 15.2 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 6:
  - t = 27.66 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 49.08 s, right: DEGRADED -> NOMINAL (clear)
  - t = 21.44 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 34.64 s, left: DEGRADED -> NOMINAL (clear)
  - t = 52.86 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 58.98 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.4 % of the nominal commands.
- ServoJ commands streamed: 8466; late control ticks: 0.
- Controller replies read: {'right': 4233, 'left': 4233}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
