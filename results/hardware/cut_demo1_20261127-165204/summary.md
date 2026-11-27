# Simulation: task cut (2026-11-27 16:55)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 108.84 s** (both tips settled within 4.3 mm of the plan's end); plan 108.7 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.8 mm, left 2.5 mm (to the task goal: right 0.7 / left 2.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.2 mm, left 5.6 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 108.7 s, both arms moving 19.9 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 53.5 | 46 |
| shaft - shaft (surface) | 45.5 | 20 |
| shaft - camera pole | 216.5 | 20 |
| shaft - camera | 112.2 | 20 |
| shaft - obstacle (pencil) | 33.2 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 309.5 | 282.2 |
| camera | 352.3 | 333.7 |
| plate | 44.1 | 42.6 |
| depth limit | 15.9 | 14.4 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 6:
  - t = 5.8 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 72.44 s, right: DEGRADED -> NOMINAL (clear)
  - t = 8.38 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 72.6 s, left: DEGRADED -> NOMINAL (clear)
  - t = 84.04 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 91.88 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 5.7 % of the nominal commands.
- ServoJ commands streamed: 12434; late control ticks: 0.
- Controller replies read: {'right': 6295, 'left': 6139}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
