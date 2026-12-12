# Simulation: task t5 (2026-12-12 16:13)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 104.74 s** (both tips settled within 4.3 mm of the plan's end); plan 29.6 s, run x3.6 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.4 mm, left 1.4 mm (to the task goal: right 1.3 / left 1.0 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.1 mm, left 3.7 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 29.6 s, both arms moving 10.1 s; right of way held: knife (right) 2.0 s, gripper (left) 0.0 s.

- plan t 0.2 s: right of way to the **knife (right)** (closest to its target; to target: knife 53.5 mm, gripper 74.3 mm)
- plan t 0.2 s: gripper (left) makes way toward [394, 205, 166]
- plan t 2.2 s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 28.3 | 20 |
| tip - tip (centres) | 36.3 | 28 |
| shaft - shaft (surface) | 28.3 | 7 |
| shaft - camera pole | 126.0 | 7 |
| shaft - camera | 43.3 | 7 |
| instrument housing, nearest (right housing-camera) | 62.8 | 7 |
| shaft - obstacle (pencil) | 21.6 | 7 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 163.7 | 132.1 |
| camera | 204.8 | 199.1 |
| plate | 25.8 | 25.6 |
| depth limit | 15.8 | 15.6 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 10960; late control ticks: 0.
- Controller replies read: {'right': 5480, 'left': 5480}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
