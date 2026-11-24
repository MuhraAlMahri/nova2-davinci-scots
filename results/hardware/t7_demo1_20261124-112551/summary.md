# Simulation: task t7 (2026-11-24 11:28)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; L17 scan decision: cut (b aligned 0.85); plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 79.96 s** (both tips settled within 4.3 mm of the plan's end); plan 70.7 s, run x1.15 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.5 mm, left 2.9 mm (to the task goal: right 2.5 / left 2.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.5 mm, left 6.7 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 62.8 | 46 |
| shaft - shaft (surface) | 25.1 | 20 |
| shaft - camera pole | 97.6 | 20 |
| shaft - camera | 105.4 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 115.6 | 101.0 |
| camera | 262.0 | 279.7 |
| depth limit | 15.0 | 14.2 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 6:
  - t = 27.72 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 49.2 s, right: DEGRADED -> NOMINAL (clear)
  - t = 21.46 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 34.76 s, left: DEGRADED -> NOMINAL (clear)
  - t = 52.86 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 59.14 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.3 % of the nominal commands.
- ServoJ commands streamed: 8479; late control ticks: 0.
- Controller replies read: {'right': 4236, 'left': 4243}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
