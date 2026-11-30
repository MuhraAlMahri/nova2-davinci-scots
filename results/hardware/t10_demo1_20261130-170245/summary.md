# Simulation: task t10 (2026-11-30 17:04)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap_around forward, t10_work forward, swap_around back; certified by plan.check)).
- **Task time: 41.66 s** (both tips settled within 4.3 mm of the plan's end); plan 41.8 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.4 mm, left 2.8 mm (to the task goal: right 1.3 / left 2.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 7.6 mm, left 6.0 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 41.8 s, both arms moving 28.2 s; right of way held: knife (right) 11.4 s, gripper (left) 7.8 s.

- plan t 0.0 (swap_around (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap_around (forward)) s: gripper (left) makes way toward [443, 111, 140]
- plan t 3.0 (swap_around (forward)) s: gripper (left) makes way toward [443, 72, 140]
- plan t 3.3 (swap_around (forward)) s: knife (right) at its goal, roles released
- plan t 3.4 (swap_around (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 154.5 mm)
- plan t 3.4 (swap_around (forward)) s: knife (right) makes way toward [329, 177, 140]
- plan t 5.7 (swap_around (forward)) s: knife (right) makes way toward [289, 177, 140]
- plan t 7.1 (swap_around (forward)) s: knife (right) makes way toward [329, 177, 140]
- plan t 8.8 (swap_around (forward)) s: gripper (left) at its goal, roles released
- plan t 6.2 (t10_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 6.2 (t10_work (forward)) s: regrip
- plan t 6.3 (t10_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 2.0 mm, gripper 17.0 mm)
- plan t 6.3 (t10_work (forward)) s: gripper (left) makes way toward [347, 80, 68]
- plan t 6.7 (t10_work (forward)) s: knife (right) at its goal, roles released
- plan t 10.3 (t10_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 10.3 (t10_work (forward)) s: gripper (left) makes way toward [327, 9, 45] (lets go of the sponge: no spot stays clear of the knife long enough)
- plan t 10.3 (t10_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 29.0 mm, gripper 18.0 mm)
- plan t 10.3 (t10_work (forward)) s: gripper (left) makes way toward [327, 49, 87]
- plan t 11.3 (t10_work (forward)) s: knife (right) at its goal, roles released
- plan t 11.3 (t10_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 89.0 mm, gripper 13.6 mm)
- plan t 11.3 (t10_work (forward)) s: gripper (left) makes way toward [349, 9, 47]
- plan t 14.6 (t10_work (forward)) s: knife (right) at its goal, roles released
- plan t 0.0 (swap_around (back)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap_around (back)) s: gripper (left) makes way toward [358, 49, 140]
- plan t 3.4 (swap_around (back)) s: knife (right) at its goal, roles released
- plan t 4.9 (swap_around (back)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 64.3 mm)
- plan t 4.9 (swap_around (back)) s: knife (right) makes way toward [289, 174, 140]
- plan t 6.3 (swap_around (back)) s: knife (right) makes way toward [289, 93, 140]
- plan t 7.3 (swap_around (back)) s: gripper (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 60.8 | 46 |
| shaft - shaft (surface) | 28.3 | 20 |
| shaft - camera pole | 158.0 | 20 |
| shaft - camera | 47.7 | 20 |
| shaft - obstacle (pencil) | 31.9 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 263.0 | 282.6 |
| camera | 326.1 | 335.5 |
| plate | 39.4 | 98.7 |
| depth limit | 15.0 | 18.3 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 2.0 % of the nominal commands.
- ServoJ commands streamed: 6788; late control ticks: 0.
- Controller replies read: {'right': 3447, 'left': 3341}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
