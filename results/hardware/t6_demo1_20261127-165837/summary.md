# Simulation: task t6 (2026-11-27 17:02)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 103.96 s** (both tips settled within 4.3 mm of the plan's end); plan 104.2 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.9 mm, left 0.6 mm (to the task goal: right 1.7 / left 0.8 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.6 mm, left 2.8 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 104.2 s, both arms moving 11.5 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 57.9 | 46 |
| shaft - shaft (surface) | 49.9 | 20 |
| shaft - camera pole | 223.8 | 20 |
| shaft - camera | 121.4 | 20 |
| shaft - obstacle (pencil) | 33.2 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 308.8 | 284.5 |
| camera | 352.4 | 337.8 |
| plate | 44.4 | 93.4 |
| depth limit | 15.8 | 14.5 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 6.28 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 87.44 s, right: DEGRADED -> NOMINAL (clear)
  - t = 7.8 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 95.88 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 7.2 % of the nominal commands.
- ServoJ commands streamed: 13074; late control ticks: 0.
- Controller replies read: {'right': 6612, 'left': 6462}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
