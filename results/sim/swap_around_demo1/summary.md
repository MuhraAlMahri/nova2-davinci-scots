# Simulation: task swap_around (2026-11-27 15:38)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 21.3 s** (both tips settled within 4.3 mm of the plan's end); plan 21.7 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.7 mm, left 0.3 mm (to the task goal: right 1.5 / left 0.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.4 mm, left 3.8 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 21.7 s, both arms moving 18.5 s; right of way held: knife (right) 8.5 s, gripper (left) 10.5 s.

- plan t 0.0 s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 s: gripper (left) makes way toward [443, 111, 140]
- plan t 3.2 s: gripper (left) makes way toward [442, 71, 140]
- plan t 4.6 s: knife (right) at its goal, roles released
- plan t 4.8 s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 151.1 mm)
- plan t 4.8 s: knife (right) makes way toward [351, 172, 140]
- plan t 6.6 s: knife (right) makes way toward [271, 172, 140]
- plan t 10.6 s: knife (right) makes way toward [352, 172, 140]
- plan t 12.4 s: gripper (left) at its goal, roles released
- plan t 12.4 s: right of way to the **knife (right)** (closest to its target; to target: knife 81.9 mm, gripper 0.0 mm)
- plan t 12.4 s: gripper (left) makes way toward [358, 49, 140]
- plan t 16.3 s: knife (right) at its goal, roles released
- plan t 17.4 s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 58.7 mm)
- plan t 17.4 s: knife (right) makes way toward [418, 135, 140]
- plan t 19.4 s: knife (right) makes way toward [378, 135, 140]
- plan t 20.3 s: gripper (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 74.0 | 46 |
| shaft - shaft (surface) | 56.3 | 20 |
| shaft - camera pole | 161.3 | 20 |
| shaft - camera | 49.6 | 20 |
| shaft - obstacle (pencil) | 73.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 270.4 | 284.7 |
| camera | 330.3 | 337.8 |
| plate | 93.1 | 94.8 |
| slider | 77.1 | 86.3 |
| depth limit | 130.0 | 130.0 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 2.0 % of the nominal commands.
- ServoJ commands streamed: 2474; late control ticks: 0.
- Controller replies read: {'right': 1237, 'left': 1237}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
