# Simulation: task t7 (2026-11-23 11:47)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; L17 scan decision: cut (b aligned 0.85); plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 55.3 s** (both tips settled within 4.3 mm of the plan's end); plan 56.6 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.1 mm, left 2.8 mm (to the task goal: right 2.1 / left 2.8 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 9.9 mm, left 5.0 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 61.2 | 46 |
| shaft - shaft (surface) | 32.1 | 20 |
| shaft - camera pole | 98.5 | 20 |
| shaft - camera | 105.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 115.9 | 101.8 |
| camera | 262.4 | 280.2 |
| depth limit | 15.0 | 14.9 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 19.62 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 35.02 s, right: DEGRADED -> NOMINAL (clear)
  - t = 19.64 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 36.24 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.3 % of the nominal commands.
- ServoJ commands streamed: 5976; late control ticks: 0.
- Controller replies read: {'right': 2986, 'left': 2990}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
