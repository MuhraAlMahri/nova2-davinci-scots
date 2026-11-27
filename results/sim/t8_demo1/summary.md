# Simulation: task t8 (2026-11-27 15:51)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 68.54 s** (both tips settled within 4.3 mm of the plan's end); plan 68.9 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.5 mm, left 0.9 mm (to the task goal: right 0.6 / left 0.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.4 mm, left 4.9 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 68.9 s, both arms moving 10.6 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 51.0 | 46 |
| shaft - shaft (surface) | 43.0 | 20 |
| shaft - camera pole | 230.2 | 20 |
| shaft - camera | 130.6 | 20 |
| shaft - obstacle (pencil) | 26.8 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 310.3 | 284.7 |
| camera | 351.1 | 337.5 |
| plate | 45.6 | 79.6 |
| slider | 89.0 | 86.3 |
| depth limit | 17.2 | 15.4 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 5.84 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 52.06 s, right: DEGRADED -> NOMINAL (clear)
  - t = 7.72 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 60.42 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.1 % of the nominal commands.
- ServoJ commands streamed: 7192; late control ticks: 0.
- Controller replies read: {'right': 3596, 'left': 3596}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
