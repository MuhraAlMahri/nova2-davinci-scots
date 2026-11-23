# Simulation: task t7 (2026-11-23 11:25)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; L17 scan decision: cut (b aligned 0.85); plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 55.26 s** (both tips settled within 4.3 mm of the plan's end); plan 56.6 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.3 mm, left 0.9 mm (to the task goal: right 1.3 / left 0.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 9.3 mm, left 5.2 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 61.9 | 46 |
| shaft - shaft (surface) | 32.0 | 20 |
| shaft - camera pole | 98.7 | 20 |
| shaft - camera | 106.3 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 117.0 | 102.1 |
| camera | 263.1 | 281.3 |
| depth limit | 15.6 | 14.9 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 19.58 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 35.12 s, right: DEGRADED -> NOMINAL (clear)
  - t = 19.68 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 36.16 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.3 % of the nominal commands.
- ServoJ commands streamed: 5962; late control ticks: 0.
- Controller replies read: {'right': 2981, 'left': 2981}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
