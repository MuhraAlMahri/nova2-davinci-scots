# Simulation: task swap (2026-12-11 17:09)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 11.46 s** (both tips settled within 4.3 mm of the plan's end); plan 11.8 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 3.3 mm, left 1.4 mm (to the task goal: right 3.4 / left 1.5 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.5 mm, left 6.5 mm.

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
| instruments, nearest surfaces | 60.9 | 20 |
| tip - tip (centres) | 68.9 | 28 |
| shaft - shaft (surface) | 60.9 | 20 |
| shaft - camera pole | 165.5 | 20 |
| shaft - camera | 55.8 | 20 |
| shaft - obstacle (pencil) | 83.0 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 260.8 | 284.6 |
| camera | 317.9 | 337.8 |
| plate | 94.2 | 94.6 |
| plate sponge | 87.0 | 97.4 |
| depth limit | 127.8 | 107.1 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 1484; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
