# Simulation: task t13 (2026-12-12 19:17)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 89.88 s** (both tips settled within 4.3 mm of the plan's end); plan 25.5 s, run x3.6 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.4 mm, left 0.9 mm (to the task goal: right 1.4 / left 0.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 10.5 mm, left 9.5 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 25.5 s, both arms moving 11.6 s; right of way held: knife (right) 0.0 s, gripper (left) 0.4 s.

- plan t 11.5 s: right of way to the **gripper (left)** (closest to its target; to target: knife 56.4 mm, gripper 9.5 mm)
- plan t 11.5 s: knife (right) makes way toward [255, 112, 173]
- plan t 11.9 s: gripper (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 25.8 | 20 |
| tip - tip (centres) | 33.8 | 28 |
| shaft - shaft (surface) | 25.8 | 7 |
| shaft - camera pole | 127.0 | 7 |
| shaft - camera | 42.9 | 7 |
| instrument housing, nearest (right housing-camera) | 57.6 | 7 |
| shaft - obstacle (pencil) | 22.5 | 7 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 163.4 | 133.0 |
| camera | 204.8 | 199.1 |
| plate | 26.5 | 26.9 |
| depth limit | 16.5 | 16.9 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 9484; late control ticks: 0.
- Controller replies read: {'right': 4742, 'left': 4742}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
