# Simulation: task swap (2026-12-12 00:16)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 32.78 s** (both tips settled within 4.3 mm of the plan's end); plan 9.3 s, run x3.6 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.7 mm, left 1.2 mm (to the task goal: right 1.7 / left 1.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.5 mm, left 3.6 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 9.3 s, both arms moving 5.3 s; right of way held: knife (right) 1.7 s, gripper (left) 4.3 s.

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
| instruments, nearest surfaces | 48.1 | 20 |
| tip - tip (centres) | 56.1 | 28 |
| shaft - shaft (surface) | 48.1 | 7 |
| shaft - camera pole | 113.1 | 7 |
| shaft - camera | 32.4 | 7 |
| shaft - obstacle (pencil) | 105.1 | 7 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 133.9 | 124.0 |
| camera | 201.3 | 190.9 |
| plate | 109.1 | 113.0 |
| depth limit | 99.1 | 103.0 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 3652; late control ticks: 0.
- Controller replies read: {'right': 1826, 'left': 1826}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
