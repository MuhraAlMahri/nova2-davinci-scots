# Simulation: task t7 (2026-11-23 11:39)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; L17 scan decision: cut (b aligned 0.85); plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap forward, t7_work forward, swap back; certified by plan.check)).
- **Task time: 60.96 s** (both tips settled within 4.3 mm of the plan's end); plan 53.0 s, run x1.15 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.9 mm, left 1.5 mm (to the task goal: right 1.9 / left 1.5 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 17.3 mm, left 6.9 mm.

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 63.2 | 46 |
| shaft - shaft (surface) | 31.5 | 20 |
| shaft - camera pole | 98.5 | 20 |
| shaft - camera | 104.5 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 116.5 | 101.9 |
| camera | 262.0 | 280.8 |
| depth limit | 14.3 | 14.9 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 20.38 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 39.44 s, right: DEGRADED -> NOMINAL (clear)
  - t = 20.42 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 41.12 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 1:
  - right: schedule: first at t = 30.04 s, 124 ticks
- SCOTS filter changed 0.2 % of the nominal commands.
- ServoJ commands streamed: 6470; late control ticks: 0.
- Controller replies read: {'right': 3235, 'left': 3235}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
