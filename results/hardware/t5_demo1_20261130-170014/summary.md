# Simulation: task t5 (2026-11-30 17:01)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 22.42 s** (both tips settled within 4.3 mm of the plan's end); plan 22.8 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.4 mm, left 2.7 mm (to the task goal: right 2.3 / left 2.8 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 7.5 mm, left 4.7 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 22.8 s, both arms moving 6.1 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 61.0 | 46 |
| shaft - shaft (surface) | 53.0 | 20 |
| shaft - camera pole | 246.0 | 20 |
| shaft - camera | 144.0 | 20 |
| shaft - obstacle (pencil) | 34.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 307.5 | 281.6 |
| camera | 350.7 | 334.7 |
| plate | 42.0 | 92.5 |
| depth limit | 13.8 | 19.5 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 20.3 % of the nominal commands.
- ServoJ commands streamed: 4916; late control ticks: 0.
- Controller replies read: {'right': 2524, 'left': 2392}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
