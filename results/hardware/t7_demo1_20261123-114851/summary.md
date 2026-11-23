# Simulation: task t7 (2026-11-23 11:50)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; L17 scan decision: cut (b aligned 0.85); plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 55.46 s** (both tips settled within 4.3 mm of the plan's end); plan 56.6 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.4 mm, left 1.6 mm (to the task goal: right 1.4 / left 1.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 10.8 mm, left 5.0 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 61.7 | 46 |
| shaft - shaft (surface) | 32.3 | 20 |
| shaft - camera pole | 98.8 | 20 |
| shaft - camera | 105.2 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 115.5 | 102.2 |
| camera | 262.6 | 280.7 |
| depth limit | 15.8 | 14.1 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 19.68 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 35.04 s, right: DEGRADED -> NOMINAL (clear)
  - t = 19.66 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 36.32 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.3 % of the nominal commands.
- ServoJ commands streamed: 5974; late control ticks: 0.
- Controller replies read: {'right': 2986, 'left': 2988}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
