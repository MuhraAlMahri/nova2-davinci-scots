# Simulation: task t1_2 (2026-11-25 13:36)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap_around forward, swap_around back; certified by plan.check)).
- **Task time: 27.84 s** (both tips settled within 4.3 mm of the plan's end); plan 28.2 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.1 mm, left 1.4 mm (to the task goal: right 1.1 / left 1.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.5 mm, left 4.2 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 28.2 s, both arms moving 19.0 s; right of way held: knife (right) 12.7 s, gripper (left) 7.0 s.

- plan t 0.0 (swap_around (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap_around (forward)) s: gripper (left) makes way toward [419, 292, 140]
- plan t 3.2 (swap_around (forward)) s: gripper (left) makes way toward [418, 252, 140]
- plan t 4.6 (swap_around (forward)) s: knife (right) at its goal, roles released
- plan t 5.4 (swap_around (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 139.1 mm)
- plan t 5.4 (swap_around (forward)) s: knife (right) makes way toward [330, 356, 140]
- plan t 7.0 (swap_around (forward)) s: knife (right) makes way toward [290, 356, 140]
- plan t 9.0 (swap_around (forward)) s: knife (right) makes way toward [251, 356, 140]
- plan t 11.0 (swap_around (forward)) s: knife (right) makes way toward [291, 356, 140]
- plan t 12.4 (swap_around (forward)) s: gripper (left) at its goal, roles released
- plan t 13.0 (swap_around (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 72.8 mm, gripper 0.0 mm)
- plan t 13.0 (swap_around (forward)) s: gripper (left) makes way toward [255, 231, 140]
- plan t 16.5 (swap_around (forward)) s: knife (right) at its goal, roles released
- plan t 0.0 (swap_around (back)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap_around (back)) s: gripper (left) makes way toward [265, 230, 140]
- plan t 2.0 (swap_around (back)) s: gripper (left) makes way toward [300, 211, 140]
- plan t 4.6 (swap_around (back)) s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 78.0 | 46 |
| shaft - shaft (surface) | 41.6 | 20 |
| shaft - camera pole | 82.8 | 20 |
| shaft - camera | 107.8 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 85.5 | 101.6 |
| camera | 281.3 | 281.7 |
| depth limit | 130.0 | 130.0 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 3124; late control ticks: 0.
- Controller replies read: {'right': 1562, 'left': 1562}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
