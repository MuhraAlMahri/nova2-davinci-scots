# Simulation: task t7 (2026-11-24 11:31)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; L17 scan decision: cut (b aligned 0.85); plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 80.1 s** (both tips settled within 4.3 mm of the plan's end); plan 70.7 s, run x1.15 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.4 mm, left 3.1 mm (to the task goal: right 2.4 / left 3.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.7 mm, left 7.0 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 63.5 | 46 |
| shaft - shaft (surface) | 25.8 | 20 |
| shaft - camera pole | 97.4 | 20 |
| shaft - camera | 105.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 116.2 | 100.8 |
| camera | 261.7 | 279.7 |
| depth limit | 14.4 | 14.2 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 6:
  - t = 27.76 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 49.08 s, right: DEGRADED -> NOMINAL (clear)
  - t = 21.46 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 34.74 s, left: DEGRADED -> NOMINAL (clear)
  - t = 52.9 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 59.18 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.3 % of the nominal commands.
- ServoJ commands streamed: 8480; late control ticks: 0.
- Controller replies read: {'right': 4237, 'left': 4243}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
