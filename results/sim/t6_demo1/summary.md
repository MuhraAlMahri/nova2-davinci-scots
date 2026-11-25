# Simulation: task t6 (2026-11-25 14:04)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 103.84 s** (both tips settled within 4.3 mm of the plan's end); plan 104.2 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.7 mm, left 1.7 mm (to the task goal: right 1.7 / left 1.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.2 mm, left 4.9 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 104.2 s, both arms moving 11.5 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 58.4 | 46 |
| shaft - shaft (surface) | 50.4 | 20 |
| shaft - camera pole | 98.0 | 20 |
| shaft - camera | 113.0 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 129.9 | 101.5 |
| camera | 284.2 | 280.9 |
| depth limit | 16.2 | 15.4 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 6.24 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 87.36 s, right: DEGRADED -> NOMINAL (clear)
  - t = 7.72 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 95.72 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 10724; late control ticks: 0.
- Controller replies read: {'right': 5362, 'left': 5362}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
