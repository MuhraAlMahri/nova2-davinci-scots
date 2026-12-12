# Simulation: task t5 (2026-12-12 22:40)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 29.46 s** (both tips settled within 4.3 mm of the plan's end); plan 29.6 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.7 mm, left 2.3 mm (to the task goal: right 1.7 / left 2.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 7.6 mm, left 5.2 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 29.6 s, both arms moving 10.1 s; right of way held: knife (right) 2.0 s, gripper (left) 0.0 s.

- plan t 0.2 s: right of way to the **knife (right)** (closest to its target; to target: knife 53.5 mm, gripper 74.3 mm)
- plan t 0.2 s: gripper (left) makes way toward [394, 205, 166]
- plan t 2.2 s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 34.0 | 20 |
| tip - tip (centres) | 42.0 | 28 |
| shaft - shaft (surface) | 34.0 | 7 |
| shaft - camera pole | 123.2 | 7 |
| shaft - camera | 36.6 | 7 |
| instrument housing, nearest (right housing-camera) | 50.1 | 7 |
| shaft - obstacle (pencil) | 20.4 | 7 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 161.3 | 128.6 |
| camera | 202.2 | 197.7 |
| plate | 25.6 | 24.4 |
| depth limit | 15.6 | 14.4 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.2 % of the nominal commands.
- ServoJ commands streamed: 4608; late control ticks: 0.
- Controller replies read: {'right': 2502, 'left': 2106}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
