# Simulation: task t12 (2026-12-12 17:23)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap_around forward, t12_work forward, swap_around back; certified by plan.check)).
- **Task time: 59.1 s** (both tips settled within 4.3 mm of the plan's end); plan 59.2 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.1 mm, left 1.5 mm (to the task goal: right 1.9 / left 1.8 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.4 mm, left 7.4 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 59.2 s, both arms moving 9.0 s; right of way held: knife (right) 5.2 s, gripper (left) 3.8 s.

- plan t 0.0 (swap_around (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 31.3 mm, gripper 123.1 mm)
- plan t 0.0 (swap_around (forward)) s: gripper (left) makes way toward [394, 212, 165]
- plan t 1.2 (swap_around (forward)) s: knife (right) at its goal, roles released
- plan t 3.0 (swap_around (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 102.1 mm)
- plan t 3.0 (swap_around (forward)) s: knife (right) makes way toward [256, 194, 165]
- plan t 6.2 (swap_around (forward)) s: knife (right) makes way toward [296, 194, 165]
- plan t 6.8 (swap_around (forward)) s: gripper (left) at its goal, roles released
- plan t 1.8 (t12_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 73.0 mm, gripper 86.1 mm)
- plan t 1.8 (t12_work (forward)) s: gripper (left) makes way toward [345, 117, 165]
- plan t 4.5 (t12_work (forward)) s: gripper (left) makes way toward [385, 117, 165]
- plan t 4.6 (t12_work (forward)) s: knife (right) at its goal, roles released
- plan t 9.3 (t12_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 9.3 (t12_work (forward)) s: regrip
- plan t 14.4 (t12_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 14.4 (t12_work (forward)) s: regrip
- plan t 21.6 (t12_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 21.6 (t12_work (forward)) s: regrip
- plan t 0.0 (swap_around (back)) s: right of way to the **knife (right)** (closest to its target; to target: knife 31.3 mm, gripper 123.1 mm)
- plan t 0.0 (swap_around (back)) s: gripper (left) makes way toward [305, 117, 165]
- plan t 1.2 (swap_around (back)) s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 29.1 | 20 |
| tip - tip (centres) | 42.5 | 28 |
| shaft - shaft (surface) | 32.8 | 7 |
| shaft - camera pole | 110.7 | 7 |
| shaft - camera | 18.7 | 7 |
| instrument housing, nearest (right housing-camera) | 32.3 | 7 |
| shaft - obstacle (pencil) | 17.9 | 7 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 142.9 | 125.6 |
| camera | 199.8 | 197.4 |
| plate | 25.4 | 21.9 |
| depth limit | 15.4 | 11.9 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.3 % of the nominal commands.
- ServoJ commands streamed: 7580; late control ticks: 0.
- Controller replies read: {'right': 3994, 'left': 3586}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
