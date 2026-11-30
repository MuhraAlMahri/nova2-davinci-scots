# Simulation: task probe (2026-11-30 16:58)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 35.48 s** (both tips settled within 4.3 mm of the plan's end); plan 35.3 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.8 mm, left 2.1 mm (to the task goal: right 1.7 / left 2.0 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 6.0 mm, left 4.7 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 35.3 s, both arms moving 9.4 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 86.4 | 46 |
| shaft - shaft (surface) | 78.4 | 20 |
| shaft - camera pole | 226.5 | 20 |
| shaft - camera | 115.5 | 20 |
| shaft - obstacle (pencil) | 59.5 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 308.5 | 282.8 |
| camera | 348.1 | 335.8 |
| plate | 70.9 | 110.7 |
| depth limit | 12.1 | 129.4 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 2.0 % of the nominal commands.
- ServoJ commands streamed: 6180; late control ticks: 0.
- Controller replies read: {'right': 3164, 'left': 3016}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
