# Simulation: task probe (2026-11-27 15:41)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 74.26 s** (both tips settled within 4.3 mm of the plan's end); plan 74.5 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.4 mm, left 1.1 mm (to the task goal: right 2.5 / left 1.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.1 mm, left 3.9 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 74.5 s, both arms moving 9.9 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 87.3 | 46 |
| shaft - shaft (surface) | 79.3 | 20 |
| shaft - camera pole | 227.5 | 20 |
| shaft - camera | 115.8 | 20 |
| shaft - obstacle (pencil) | 53.8 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 311.6 | 284.0 |
| camera | 352.6 | 337.8 |
| plate | 77.0 | 94.1 |
| slider | 105.9 | 85.3 |
| depth limit | 12.4 | 129.4 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 8:
  - t = 7.24 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 14.82 s, right: DEGRADED -> NOMINAL (clear)
  - t = 24.68 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 32.18 s, right: DEGRADED -> NOMINAL (clear)
  - t = 41.82 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 49.38 s, right: DEGRADED -> NOMINAL (clear)
  - t = 59.12 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 66.74 s, right: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.2 % of the nominal commands.
- ServoJ commands streamed: 7752; late control ticks: 0.
- Controller replies read: {'right': 3876, 'left': 3876}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
