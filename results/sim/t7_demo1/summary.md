# Simulation: task t7 (2026-11-23 11:17)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; L17 scan decision: cut (b aligned 0.85); plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 51.7 s** (both tips settled within 4.3 mm of the plan's end); plan 53.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.9 mm, left 1.2 mm (to the task goal: right 0.9 / left 1.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.4 mm, left 5.2 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 72.2 | 46 |
| shaft - shaft (surface) | 27.2 | 20 |
| shaft - camera pole | 98.9 | 20 |
| shaft - camera | 106.5 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 116.9 | 102.4 |
| camera | 262.8 | 280.7 |
| depth limit | 15.6 | 15.3 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 17.68 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 33.32 s, right: DEGRADED -> NOMINAL (clear)
  - t = 17.72 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 34.34 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.3 % of the nominal commands.
- ServoJ commands streamed: 5602; late control ticks: 0.
- Controller replies read: {'right': 2801, 'left': 2801}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
