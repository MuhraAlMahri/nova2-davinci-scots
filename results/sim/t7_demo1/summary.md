# Simulation: task t7 (2026-11-24 15:03)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; L17 scan decision: cut (b aligned 0.85); plan: planned, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 94.9 s** (both tips settled within 4.3 mm of the plan's end); plan 96.2 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.2 mm, left 1.6 mm (to the task goal: right 1.2 / left 1.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.9 mm, left 5.4 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 69.4 | 46 |
| shaft - shaft (surface) | 23.5 | 20 |
| shaft - camera pole | 98.7 | 20 |
| shaft - camera | 107.5 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 117.8 | 102.1 |
| camera | 263.1 | 272.8 |
| depth limit | 16.1 | 14.8 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 6:
  - t = 24.24 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 73.26 s, right: DEGRADED -> NOMINAL (clear)
  - t = 19.22 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 31.58 s, left: DEGRADED -> NOMINAL (clear)
  - t = 51.16 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 58.72 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 2.4 % of the nominal commands.
- ServoJ commands streamed: 9924; late control ticks: 0.
- Controller replies read: {'right': 4962, 'left': 4962}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
