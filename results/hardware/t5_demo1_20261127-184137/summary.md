# Simulation: task t5 (2026-11-27 18:44)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 71.02 s** (both tips settled within 4.3 mm of the plan's end); plan 71.3 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.1 mm, left 0.4 mm (to the task goal: right 1.2 / left 0.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.1 mm, left 2.7 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 71.3 s, both arms moving 10.9 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 53.5 | 46 |
| shaft - shaft (surface) | 45.5 | 20 |
| shaft - camera pole | 235.8 | 20 |
| shaft - camera | 132.5 | 20 |
| shaft - obstacle (pencil) | 34.4 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 309.3 | 284.3 |
| camera | 351.6 | 337.7 |
| plate | 44.7 | 95.7 |
| depth limit | 15.9 | 14.4 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 5.8 s, right: NOMINAL -> DEGRADED (slow zone)
  - t = 53.34 s, right: DEGRADED -> NOMINAL (clear)
  - t = 8.98 s, left: NOMINAL -> DEGRADED (slow zone)
  - t = 61.78 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 0
- SCOTS filter changed 0.7 % of the nominal commands.
- ServoJ commands streamed: 9764; late control ticks: 0.
- Controller replies read: {'right': 4948, 'left': 4816}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
