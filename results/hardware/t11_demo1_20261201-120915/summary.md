# Simulation: task t11 (2026-12-01 12:11)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap_around forward, t11_work forward, swap_around back; certified by plan.check)).
- **Task time: 56.86 s** (both tips settled within 4.3 mm of the plan's end); plan 57.0 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.4 mm, left 2.2 mm (to the task goal: right 2.3 / left 2.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 6.6 mm, left 5.6 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 57.0 s, both arms moving 19.9 s; right of way held: knife (right) 7.8 s, gripper (left) 7.8 s.

- plan t 0.0 (swap_around (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap_around (forward)) s: gripper (left) makes way toward [379, 79, 140]
- plan t 3.8 (swap_around (forward)) s: gripper (left) makes way toward [419, 79, 140]
- plan t 4.6 (swap_around (forward)) s: knife (right) at its goal, roles released
- plan t 7.0 (t11_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 7.0 (t11_work (forward)) s: regrip
- plan t 12.9 (t11_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 12.9 (t11_work (forward)) s: regrip
- plan t 34.8 (t11_work (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 130.0 mm)
- plan t 34.8 (t11_work (forward)) s: knife (right) makes way toward [351, 172, 140]
- plan t 36.2 (t11_work (forward)) s: knife (right) makes way toward [311, 172, 140]
- plan t 39.4 (t11_work (forward)) s: gripper (left) at its goal, roles released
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
| instruments, nearest surfaces | 28.7 | 20 |
| tip - tip (centres) | 46.9 | 28 |
| shaft - shaft (surface) | 28.6 | 20 |
| shaft - camera pole | 158.5 | 20 |
| shaft - camera | 46.2 | 20 |
| shaft - obstacle (pencil) | 29.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 267.7 | 280.6 |
| camera | 327.7 | 334.3 |
| plate | 48.9 | 48.6 |
| plate sponge | 86.3 | 95.1 |
| depth limit | 14.4 | 16.7 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 1.8 % of the nominal commands.
- ServoJ commands streamed: 8586; late control ticks: 0.
- Controller replies read: {'right': 4195, 'left': 4391}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
