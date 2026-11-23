# Simulation: task t7 (2026-11-23 12:05)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; L17 scan decision: cut (b aligned 0.85); plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap_t7 forward, t7_work forward, swap_t7 back; certified by plan.check)).
- **Task time: 61.4 s** (both tips settled within 4.3 mm of the plan's end); plan 62.9 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.1 mm, left 1.2 mm (to the task goal: right 0.1 / left 1.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.2 mm, left 4.5 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 77.2 | 46 |
| shaft - shaft (surface) | 25.6 | 20 |
| shaft - camera pole | 84.2 | 20 |
| shaft - camera | 64.3 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 131.2 | 85.4 |
| camera | 265.0 | 280.2 |
| depth limit | 15.9 | 14.7 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 6:
  - t = 21.8 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 37.54 s, right: DEGRADED -> NOMINAL (clear)
  - t = 37.66 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 45.18 s, right: DEGRADED -> NOMINAL (clear)
  - t = 28.66 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 40.96 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.2 % of the nominal commands.
- ServoJ commands streamed: 6734; late control ticks: 0.
- Controller replies read: {'right': 3435, 'left': 3298}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
