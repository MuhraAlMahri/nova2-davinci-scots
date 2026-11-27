# Simulation: task cut (2026-11-27 15:44)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 108.38 s** (both tips settled within 4.3 mm of the plan's end); plan 108.7 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.4 mm, left 3.0 mm (to the task goal: right 0.4 / left 3.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.7 mm, left 5.5 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 108.7 s, both arms moving 19.9 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 53.0 | 46 |
| shaft - shaft (surface) | 45.0 | 20 |
| shaft - camera pole | 217.0 | 20 |
| shaft - camera | 114.4 | 20 |
| shaft - obstacle (pencil) | 26.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 310.1 | 283.3 |
| camera | 352.3 | 335.1 |
| plate | 45.6 | 31.9 |
| slider | 89.0 | 72.2 |
| depth limit | 17.2 | 15.2 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 8:
  - t = 5.84 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 72.36 s, right: DEGRADED -> NOMINAL (clear)
  - t = 8.3 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 72.44 s, left: DEGRADED -> NOMINAL (clear)
  - t = 83.86 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 91.84 s, left: DEGRADED -> NOMINAL (clear)
  - t = 91.94 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 91.96 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 11174; late control ticks: 0.
- Controller replies read: {'right': 5587, 'left': 5587}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
