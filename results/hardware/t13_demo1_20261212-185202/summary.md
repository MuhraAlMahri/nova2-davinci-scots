# Simulation: task t13 (2026-12-12 18:53)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 25.12 s** (both tips settled within 4.3 mm of the plan's end); plan 25.3 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.6 mm, left 3.3 mm (to the task goal: right 0.5 / left 3.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 10.8 mm, left 9.8 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 25.3 s, both arms moving 12.2 s; right of way held: knife (right) 0.1 s, gripper (left) 0.6 s.

- plan t 2.3 s: right of way to the **knife (right)** (closest to its target; to target: knife 2.0 mm, gripper 15.3 mm)
- plan t 2.3 s: gripper (left) makes way toward [392, 121, 168]
- plan t 2.4 s: knife (right) at its goal, roles released
- plan t 11.4 s: right of way to the **gripper (left)** (closest to its target; to target: knife 69.1 mm, gripper 16.3 mm)
- plan t 11.4 s: knife (right) makes way toward [268, 93, 170]
- plan t 12.0 s: gripper (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 34.1 | 20 |
| tip - tip (centres) | 42.1 | 28 |
| shaft - shaft (surface) | 34.1 | 7 |
| shaft - camera pole | 125.6 | 7 |
| shaft - camera | 43.4 | 7 |
| instrument housing, nearest (right housing-camera) | 58.6 | 7 |
| shaft - obstacle (pencil) | 20.5 | 7 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 161.7 | 131.0 |
| camera | 204.1 | 197.4 |
| plate | 24.5 | 25.0 |
| depth limit | 14.5 | 15.0 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.2 % of the nominal commands.
- ServoJ commands streamed: 4207; late control ticks: 0.
- Controller replies read: {'right': 2306, 'left': 1901}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
