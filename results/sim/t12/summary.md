# Simulation: task t12 (2026-12-12 19:22)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (sequence (t12_swap forward, t12_work forward, t12_swap back; certified by plan.check)).
- **Task time: 173.94 s** (both tips settled within 4.3 mm of the plan's end); plan 48.6 s, run x3.6 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.1 mm, left 1.4 mm (to the task goal: right 0.8 / left 1.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.0 mm, left 3.7 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 48.6 s, both arms moving 10.1 s; right of way held: knife (right) 4.3 s, gripper (left) 4.3 s.

- plan t 0.0 (t12_swap (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 55.7 mm, gripper 103.2 mm)
- plan t 0.0 (t12_swap (forward)) s: gripper (left) makes way toward [394, 212, 165]
- plan t 1.9 (t12_swap (forward)) s: gripper (left) makes way toward [395, 172, 165]
- plan t 2.3 (t12_swap (forward)) s: knife (right) at its goal, roles released
- plan t 3.0 (t12_swap (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 110.3 mm)
- plan t 3.0 (t12_swap (forward)) s: knife (right) makes way toward [291, 213, 165]
- plan t 7.3 (t12_swap (forward)) s: gripper (left) at its goal, roles released
- plan t 0.0 (t12_swap (back)) s: right of way to the **knife (right)** (closest to its target; to target: knife 55.7 mm, gripper 103.2 mm)
- plan t 0.0 (t12_swap (back)) s: gripper (left) makes way toward [335, 117, 165]
- plan t 2.0 (t12_swap (back)) s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 23.5 | 20 |
| tip - tip (centres) | 45.5 | 28 |
| shaft - shaft (surface) | 19.0 | 7 |
| shaft - camera pole | 110.1 | 7 |
| shaft - camera | 17.7 | 7 |
| instrument housing, nearest (right housing-camera) | 46.9 | 7 |
| shaft - obstacle (pencil) | 19.7 | 7 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 122.7 | 124.0 |
| camera | 197.4 | 197.7 |
| plate | 27.9 | 23.7 |
| depth limit | 17.9 | 13.7 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 17800; late control ticks: 0.
- Controller replies read: {'right': 8900, 'left': 8900}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
