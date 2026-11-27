# Simulation: task cut (2026-11-27 18:23)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 123.28 s** (both tips settled within 4.3 mm of the plan's end); plan 123.1 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.3 mm, left 2.0 mm (to the task goal: right 1.3 / left 2.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.0 mm, left 6.1 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 123.1 s, both arms moving 6.8 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 54.4 | 46 |
| shaft - shaft (surface) | 46.4 | 20 |
| shaft - camera pole | 225.2 | 20 |
| shaft - camera | 113.0 | 20 |
| shaft - obstacle (pencil) | 37.6 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 310.4 | 281.3 |
| camera | 352.2 | 333.5 |
| plate | 64.4 | 41.6 |
| depth limit | 16.2 | 14.4 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 14:
  - t = 15.94 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 29.52 s, right: DEGRADED -> NOMINAL (clear)
  - t = 40.92 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 54.5 s, right: DEGRADED -> NOMINAL (clear)
  - t = 65.92 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 79.5 s, right: DEGRADED -> NOMINAL (clear)
  - t = 8.38 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 87.0 s, left: DEGRADED -> NOMINAL (clear)
  - t = 98.44 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 105.68 s, left: DEGRADED -> NOMINAL (clear)
  - t = 105.72 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 105.74 s, left: DEGRADED -> NOMINAL (clear)
  - t = 105.76 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 106.3 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.1 % of the nominal commands.
- ServoJ commands streamed: 14938; late control ticks: 0.
- Controller replies read: {'right': 7531, 'left': 7407}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
