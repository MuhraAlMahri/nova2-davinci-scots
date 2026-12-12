# Simulation: task t5 (2026-12-12 19:10)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 29.42 s** (both tips settled within 4.3 mm of the plan's end); plan 29.6 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.6 mm, left 2.4 mm (to the task goal: right 1.6 / left 2.5 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 7.7 mm, left 5.2 mm.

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
| shaft - camera pole | 123.9 | 7 |
| shaft - camera | 42.2 | 7 |
| instrument housing, nearest (right housing-camera) | 60.4 | 7 |
| shaft - obstacle (pencil) | 21.5 | 7 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 161.4 | 129.3 |
| camera | 202.3 | 197.5 |
| plate | 25.5 | 26.5 |
| depth limit | 15.5 | 16.5 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 4621; late control ticks: 0.
- Controller replies read: {'right': 2515, 'left': 2106}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
