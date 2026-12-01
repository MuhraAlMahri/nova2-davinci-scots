# Simulation: task swap (2026-12-01 14:29)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 4 legs at 40 mm/s cap; plan: planned, demo 4 legs from the back end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 34.04 s** (both tips settled within 4.3 mm of the plan's end); plan 34.0 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 3.2 mm, left 1.8 mm (to the task goal: right 3.3 / left 1.8 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.2 mm, left 5.9 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 11.8 s, both arms moving 9.1 s; right of way held: knife (right) 3.6 s, gripper (left) 5.6 s.

- plan t 0.0 s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 s: gripper (left) makes way toward [443, 111, 140]
- plan t 2.9 s: gripper (left) makes way toward [442, 112, 100]
- plan t 3.6 s: knife (right) at its goal, roles released
- plan t 3.9 s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 147.3 mm)
- plan t 3.9 s: knife (right) makes way toward [360, 178, 147]
- plan t 5.4 s: knife (right) makes way toward [319, 178, 147]
- plan t 6.8 s: knife (right) makes way toward [279, 177, 147]
- plan t 9.5 s: gripper (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 46.1 | 20 |
| tip - tip (centres) | 54.6 | 28 |
| shaft - shaft (surface) | 46.1 | 20 |
| shaft - camera pole | 164.9 | 20 |
| shaft - camera | 55.5 | 20 |
| shaft - obstacle (pencil) | 82.9 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 261.5 | 283.8 |
| camera | 319.0 | 336.8 |
| plate | 95.9 | 94.6 |
| plate sponge | 86.9 | 96.8 |
| depth limit | 128.8 | 107.9 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 5307; late control ticks: 0.
- Controller replies read: {'right': 2650, 'left': 2657}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
