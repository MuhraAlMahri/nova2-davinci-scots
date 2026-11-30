# Simulation: task probe (2026-11-30 16:11)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 73.84 s** (both tips settled within 4.3 mm of the plan's end); plan 74.1 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.1 mm, left 0.8 mm (to the task goal: right 1.0 / left 0.8 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.0 mm, left 2.7 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 74.1 s, both arms moving 9.9 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 86.2 | 46 |
| shaft - shaft (surface) | 78.2 | 20 |
| shaft - camera pole | 227.6 | 20 |
| shaft - camera | 116.6 | 20 |
| shaft - obstacle (pencil) | 59.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 310.5 | 283.9 |
| camera | 352.8 | 337.0 |
| plate | 71.9 | 111.6 |
| depth limit | 11.6 | 130.0 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 8:
  - t = 7.08 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 14.72 s, right: DEGRADED -> NOMINAL (clear)
  - t = 24.5 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 32.2 s, right: DEGRADED -> NOMINAL (clear)
  - t = 41.52 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 49.28 s, right: DEGRADED -> NOMINAL (clear)
  - t = 58.84 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 66.64 s, right: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.3 % of the nominal commands.
- ServoJ commands streamed: 10062; late control ticks: 0.
- Controller replies read: {'right': 5106, 'left': 4956}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
