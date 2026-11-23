# Simulation: task t7 (2026-11-23 11:34)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; L17 scan decision: cut (b aligned 0.85); plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 56.16 s** (both tips settled within 4.3 mm of the plan's end); plan 56.6 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.2 mm, left 2.2 mm (to the task goal: right 1.2 / left 2.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 17.0 mm, left 5.0 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 63.2 | 46 |
| shaft - shaft (surface) | 32.0 | 20 |
| shaft - camera pole | 99.4 | 20 |
| shaft - camera | 105.4 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 115.9 | 103.0 |
| camera | 263.1 | 280.5 |
| depth limit | 15.6 | 14.9 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 19.58 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 35.92 s, right: DEGRADED -> NOMINAL (clear)
  - t = 19.68 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 36.86 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 1:
  - right: schedule: first at t = 27.84 s, 86 ticks
- SCOTS filter changed 0.2 % of the nominal commands.
- ServoJ commands streamed: 6010; late control ticks: 0.
- Controller replies read: {'right': 3005, 'left': 3005}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
