# Simulation: task t7 (2026-11-23 12:18)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; L17 scan decision: cut (b aligned 0.85); plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 65.3 s** (both tips settled within 4.3 mm of the plan's end); plan 66.6 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.3 mm, left 1.6 mm (to the task goal: right 0.3 / left 1.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.6 mm, left 4.8 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 71.7 | 46 |
| shaft - shaft (surface) | 30.0 | 20 |
| shaft - camera pole | 99.0 | 20 |
| shaft - camera | 105.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 116.9 | 102.4 |
| camera | 263.5 | 280.5 |
| depth limit | 15.3 | 14.9 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 6:
  - t = 23.08 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 31.84 s, right: DEGRADED -> NOMINAL (clear)
  - t = 34.28 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 43.04 s, right: DEGRADED -> NOMINAL (clear)
  - t = 17.74 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 48.02 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.2 % of the nominal commands.
- ServoJ commands streamed: 7105; late control ticks: 0.
- Controller replies read: {'right': 3621, 'left': 3483}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
