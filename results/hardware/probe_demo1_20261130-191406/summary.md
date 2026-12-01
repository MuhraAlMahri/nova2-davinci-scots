# Simulation: task probe (2026-11-30 19:15)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 35.48 s** (both tips settled within 4.3 mm of the plan's end); plan 35.3 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.7 mm, left 2.3 mm (to the task goal: right 1.6 / left 2.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 6.0 mm, left 4.9 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 35.3 s, both arms moving 9.4 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 78.6 | 20 |
| tip - tip (centres) | 86.6 | 28 |
| shaft - shaft (surface) | 78.6 | 20 |
| shaft - camera pole | 226.6 | 20 |
| shaft - camera | 115.5 | 20 |
| shaft - obstacle (pencil) | 52.5 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 308.7 | 282.6 |
| camera | 348.1 | 335.2 |
| plate | 71.2 | 93.4 |
| plate sponge | 117.3 | 95.5 |
| depth limit | 12.0 | 128.9 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 2.0 % of the nominal commands.
- ServoJ commands streamed: 6478; late control ticks: 0.
- Controller replies read: {'right': 3162, 'left': 3316}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
