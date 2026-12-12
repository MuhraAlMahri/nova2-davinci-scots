# Simulation: task swap (2026-12-12 17:13)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 4 legs at 40 mm/s cap; plan: cache, demo 4 legs from the back end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 33.92 s** (both tips settled within 4.3 mm of the plan's end); plan 33.8 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.6 mm, left 1.6 mm (to the task goal: right 2.6 / left 1.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.3 mm, left 5.6 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 9.5 s, both arms moving 5.3 s; right of way held: knife (right) 1.7 s, gripper (left) 4.3 s.

- plan t 0.0 s: right of way to the **knife (right)** (closest to its target; to target: knife 40.4 mm, gripper 123.1 mm)
- plan t 0.0 s: gripper (left) makes way toward [394, 212, 165]
- plan t 1.5 s: gripper (left) makes way toward [393, 212, 205]
- plan t 1.7 s: knife (right) at its goal, roles released
- plan t 3.3 s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 115.0 mm)
- plan t 3.3 s: knife (right) makes way toward [259, 209, 160]
- plan t 7.6 s: gripper (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 44.2 | 20 |
| tip - tip (centres) | 52.5 | 28 |
| shaft - shaft (surface) | 44.2 | 7 |
| shaft - camera pole | 112.5 | 7 |
| shaft - camera | 29.5 | 7 |
| instrument housing, nearest (left housing-camera) | 45.0 | 7 |
| shaft - obstacle (pencil) | 103.2 | 7 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 132.3 | 122.1 |
| camera | 167.3 | 191.4 |
| plate | 107.2 | 111.7 |
| depth limit | 97.2 | 101.7 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 4932; late control ticks: 0.
- Controller replies read: {'right': 2727, 'left': 2205}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
