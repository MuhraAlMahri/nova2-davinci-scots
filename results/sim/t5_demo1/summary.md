# Simulation: task t5 (2026-11-27 15:46)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 70.9 s** (both tips settled within 4.3 mm of the plan's end); plan 71.3 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.0 mm, left 0.9 mm (to the task goal: right 1.2 / left 0.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.8 mm, left 4.8 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 71.3 s, both arms moving 10.9 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 50.1 | 46 |
| shaft - shaft (surface) | 42.1 | 20 |
| shaft - camera pole | 226.4 | 20 |
| shaft - camera | 124.0 | 20 |
| shaft - obstacle (pencil) | 25.9 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 310.1 | 284.4 |
| camera | 352.6 | 336.9 |
| plate | 44.7 | 81.1 |
| slider | 88.1 | 86.3 |
| depth limit | 17.2 | 15.2 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 5.84 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 53.26 s, right: DEGRADED -> NOMINAL (clear)
  - t = 8.9 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 61.64 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.1 % of the nominal commands.
- ServoJ commands streamed: 7432; late control ticks: 0.
- Controller replies read: {'right': 3716, 'left': 3716}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
