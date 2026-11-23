# Simulation: task t7 (2026-11-23 12:01)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; L17 scan decision: cut (b aligned 0.85); plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap_t7 forward, t7_work forward, swap_t7 back; certified by plan.check)).
- **Task time: 61.62 s** (both tips settled within 4.3 mm of the plan's end); plan 62.9 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.3 mm, left 1.4 mm (to the task goal: right 1.3 / left 1.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.0 mm, left 4.3 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 77.7 | 46 |
| shaft - shaft (surface) | 25.6 | 20 |
| shaft - camera pole | 85.4 | 20 |
| shaft - camera | 65.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 130.9 | 86.7 |
| camera | 264.5 | 280.3 |
| depth limit | 16.7 | 14.8 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 21.8 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 37.4 s, right: DEGRADED -> NOMINAL (clear)
  - t = 28.6 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 40.88 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.1 % of the nominal commands.
- ServoJ commands streamed: 6592; late control ticks: 0.
- Controller replies read: {'right': 3296, 'left': 3296}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
