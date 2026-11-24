# Simulation: task t9 (2026-11-24 11:50)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; L17 scan decision: cut (b aligned 0.85); plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, swap back, t9_work forward; certified by plan.check)).
- **Task time: 90.92 s** (both tips settled within 4.3 mm of the plan's end); plan 91.4 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.7 mm, left 2.2 mm (to the task goal: right 0.7 / left 2.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.9 mm, left 5.0 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 56.4 | 46 |
| shaft - shaft (surface) | 31.3 | 20 |
| shaft - camera pole | 97.4 | 20 |
| shaft - camera | 112.8 | 20 |
| shaft - obstacle (pencil) | 23.6 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 117.8 | 100.9 |
| camera | 263.1 | 280.7 |
| pencil | 43.3 | 27.1 |
| depth limit | 16.7 | 15.2 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 33.7 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 78.8 s, right: DEGRADED -> NOMINAL (clear)
  - t = 33.7 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 79.94 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.1 % of the nominal commands.
- ServoJ commands streamed: 9444; late control ticks: 0.
- Controller replies read: {'right': 4722, 'left': 4722}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
