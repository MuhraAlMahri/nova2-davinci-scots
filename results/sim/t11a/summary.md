# Simulation: task t11a (2026-12-11 20:05)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 68.66 s** (both tips settled within 4.3 mm of the plan's end); plan 19.7 s, run x3.6 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.1 mm, left 0.9 mm (to the task goal: right 1.1 / left 0.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.0 mm, left 3.8 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 19.7 s, both arms moving 9.4 s; right of way held: knife (right) 0.2 s, gripper (left) 0.0 s.

- plan t 1.8 s: right of way to the **knife (right)** (closest to its target; to target: knife 4.1 mm, gripper 42.6 mm)
- plan t 1.8 s: gripper (left) makes way toward [397, -18, 110]
- plan t 2.0 s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 31.3 | 20 |
| tip - tip (centres) | 39.3 | 28 |
| shaft - shaft (surface) | 31.3 | 7 |
| shaft - camera pole | 232.2 | 7 |
| shaft - camera | 119.0 | 7 |
| shaft - obstacle (pencil) | 15.4 | 7 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 448.6 | 419.4 |
| camera | 450.4 | 430.0 |
| plate | 45.9 | 95.8 |
| plate b | 40.8 | 66.5 |
| plate c | 49.7 | 63.1 |
| plate d | 87.7 | 69.2 |
| plate sponge | 86.3 | 67.1 |
| depth limit | 16.2 | 13.3 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 7396; late control ticks: 0.
- Controller replies read: {'right': 3698, 'left': 3698}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
