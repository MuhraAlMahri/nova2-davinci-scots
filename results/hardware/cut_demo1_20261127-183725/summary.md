# Simulation: task cut (2026-11-27 18:41)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 123.28 s** (both tips settled within 4.3 mm of the plan's end); plan 123.1 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.4 mm, left 2.9 mm (to the task goal: right 1.5 / left 3.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 6.0 mm, left 6.8 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 123.1 s, both arms moving 6.8 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 53.2 | 46 |
| shaft - shaft (surface) | 45.2 | 20 |
| shaft - camera pole | 225.3 | 20 |
| shaft - camera | 113.0 | 20 |
| shaft - obstacle (pencil) | 37.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 310.3 | 281.4 |
| camera | 352.2 | 333.4 |
| plate | 64.4 | 41.7 |
| depth limit | 14.1 | 14.5 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 12:
  - t = 15.92 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 29.52 s, right: DEGRADED -> NOMINAL (clear)
  - t = 40.92 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 54.4 s, right: DEGRADED -> NOMINAL (clear)
  - t = 66.02 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 79.5 s, right: DEGRADED -> NOMINAL (clear)
  - t = 8.3 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 86.98 s, left: DEGRADED -> NOMINAL (clear)
  - t = 98.36 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 105.66 s, left: DEGRADED -> NOMINAL (clear)
  - t = 105.74 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 106.3 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 1:
  - right: wrist: first at t = 23.78 s, 303 ticks
- SCOTS filter changed 0.6 % of the nominal commands.
- ServoJ commands streamed: 14938; late control ticks: 0.
- Controller replies read: {'right': 7531, 'left': 7407}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
