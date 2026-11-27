# Simulation: task t5 (2026-11-27 16:58)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 71.02 s** (both tips settled within 4.3 mm of the plan's end); plan 71.3 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.9 mm, left 0.4 mm (to the task goal: right 0.9 / left 0.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.7 mm, left 3.7 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 71.3 s, both arms moving 10.9 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 53.7 | 46 |
| shaft - shaft (surface) | 45.7 | 20 |
| shaft - camera pole | 226.1 | 20 |
| shaft - camera | 124.8 | 20 |
| shaft - obstacle (pencil) | 33.0 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 309.7 | 284.3 |
| camera | 352.3 | 337.7 |
| plate | 44.3 | 95.7 |
| depth limit | 15.5 | 14.4 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 5.76 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 53.36 s, right: DEGRADED -> NOMINAL (clear)
  - t = 8.98 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 61.8 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 5.4 % of the nominal commands.
- ServoJ commands streamed: 9780; late control ticks: 0.
- Controller replies read: {'right': 4964, 'left': 4816}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
