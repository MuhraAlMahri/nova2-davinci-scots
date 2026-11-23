# Simulation: task t7 (2026-11-23 11:07)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; L17 scan decision: cut (b aligned 0.85); plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 60.64 s** (both tips settled within 4.3 mm of the plan's end); plan 61.9 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.3 mm, left 1.4 mm (to the task goal: right 1.3 / left 1.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.5 mm, left 5.0 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 72.0 | 46 |
| shaft - shaft (surface) | 31.3 | 20 |
| shaft - camera pole | 98.8 | 20 |
| shaft - camera | 95.6 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 116.9 | 102.3 |
| camera | 262.9 | 280.5 |
| depth limit | 15.8 | 14.4 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 17.78 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 42.24 s, right: DEGRADED -> NOMINAL (clear)
  - t = 17.68 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 43.4 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.2 % of the nominal commands.
- ServoJ commands streamed: 7402; late control ticks: 0.
- Controller replies read: {'right': 3756, 'left': 3646}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
