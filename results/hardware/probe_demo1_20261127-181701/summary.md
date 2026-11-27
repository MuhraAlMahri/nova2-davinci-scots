# Simulation: task probe (2026-11-27 18:19)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 73.86 s** (both tips settled within 4.3 mm of the plan's end); plan 74.1 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.6 mm, left 0.9 mm (to the task goal: right 0.6 / left 0.8 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.5 mm, left 2.7 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 74.1 s, both arms moving 9.9 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 86.9 | 46 |
| shaft - shaft (surface) | 78.9 | 20 |
| shaft - camera pole | 227.0 | 20 |
| shaft - camera | 116.0 | 20 |
| shaft - obstacle (pencil) | 60.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 311.5 | 283.8 |
| camera | 352.6 | 337.0 |
| plate | 71.6 | 111.5 |
| depth limit | 11.8 | 130.0 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 8:
  - t = 7.04 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 14.74 s, right: DEGRADED -> NOMINAL (clear)
  - t = 24.36 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 32.12 s, right: DEGRADED -> NOMINAL (clear)
  - t = 41.6 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 49.2 s, right: DEGRADED -> NOMINAL (clear)
  - t = 58.94 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 66.66 s, right: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.4 % of the nominal commands.
- ServoJ commands streamed: 9886; late control ticks: 0.
- Controller replies read: {'right': 5130, 'left': 4756}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
