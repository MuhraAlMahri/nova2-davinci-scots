# Simulation: task t10 (2026-12-01 07:01)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (sequence (swap_around forward, t10_work forward, swap_around back; certified by plan.check)).
- **Task time: 142.86 s** (both tips settled within 4.3 mm of the plan's end); plan 39.9 s, run x3.6 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.6 mm, left 0.9 mm (to the task goal: right 1.6 / left 0.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.8 mm, left 3.7 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 39.9 s, both arms moving 24.2 s; right of way held: knife (right) 12.3 s, gripper (left) 3.2 s.

- plan t 0.0 (swap_around (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap_around (forward)) s: gripper (left) makes way toward [379, 79, 140]
- plan t 3.8 (swap_around (forward)) s: gripper (left) makes way toward [419, 79, 140]
- plan t 4.6 (swap_around (forward)) s: knife (right) at its goal, roles released
- plan t 6.5 (t10_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 6.5 (t10_work (forward)) s: regrip
- plan t 10.7 (t10_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 10.7 (t10_work (forward)) s: gripper (left) makes way toward [327, 9, 45] (lets go of the sponge: no spot stays clear of the knife long enough)
- plan t 10.7 (t10_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 28.0 mm, gripper 18.0 mm)
- plan t 10.7 (t10_work (forward)) s: gripper (left) makes way toward [327, 49, 87]
- plan t 12.1 (t10_work (forward)) s: knife (right) at its goal, roles released
- plan t 12.1 (t10_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 85.0 mm, gripper 19.3 mm)
- plan t 12.1 (t10_work (forward)) s: gripper (left) makes way toward [287, 36, 38]
- plan t 15.2 (t10_work (forward)) s: knife (right) at its goal, roles released
- plan t 0.0 (swap_around (back)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap_around (back)) s: gripper (left) makes way toward [358, 49, 140]
- plan t 3.2 (swap_around (back)) s: knife (right) at its goal, roles released
- plan t 3.9 (swap_around (back)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 73.5 mm)
- plan t 3.9 (swap_around (back)) s: knife (right) makes way toward [289, 174, 140]
- plan t 5.2 (swap_around (back)) s: knife (right) makes way toward [289, 93, 140]
- plan t 7.1 (swap_around (back)) s: gripper (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 28.4 | 20 |
| tip - tip (centres) | 47.9 | 28 |
| shaft - shaft (surface) | 24.8 | 20 |
| shaft - camera pole | 162.3 | 20 |
| shaft - camera | 49.8 | 20 |
| shaft - obstacle (pencil) | 28.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 271.5 | 283.0 |
| camera | 328.7 | 336.3 |
| plate | 45.9 | 94.8 |
| plate sponge | 86.7 | 96.7 |
| depth limit | 15.5 | 17.7 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.4 % of the nominal commands.
- ServoJ commands streamed: 14668; late control ticks: 0.
- Controller replies read: {'right': 7334, 'left': 7334}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
