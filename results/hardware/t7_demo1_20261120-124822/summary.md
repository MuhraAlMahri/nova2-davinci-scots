# Simulation: task t7 (2026-11-20 12:50)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 60.58 s** (both tips settled within 4.3 mm of the plan's end); plan 61.9 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.4 mm, left 1.2 mm (to the task goal: right 1.4 / left 1.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.3 mm, left 4.9 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 71.7 | 46 |
| shaft - shaft (surface) | 31.4 | 20 |
| shaft - camera pole | 99.0 | 20 |
| shaft - camera | 113.8 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 117.3 | 102.5 |
| camera | 263.1 | 281.2 |
| depth limit | 14.5 | 14.2 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 17.66 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 42.14 s, right: DEGRADED -> NOMINAL (clear)
  - t = 17.68 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 43.4 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.2 % of the nominal commands.
- ServoJ commands streamed: 6508; late control ticks: 0.
- Controller replies read: {'right': 3250, 'left': 3258}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
