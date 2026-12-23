# Simulation: task t11b (2026-12-11 20:33)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (sequence (swap_around forward, t11b_work forward, swap_around back; certified by plan.check)).
- **Task time: None s** (both tips settled within 4.3 mm of the plan's end); plan 71.8 s, run x3.6 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 91.1 mm, left 136.7 mm (to the task goal: right 91.1 / left 136.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.1 mm, left 23.2 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 71.8 s, both arms moving 17.1 s; right of way held: knife (right) 6.6 s, gripper (left) 5.8 s.

- plan t 0.0 (swap_around (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 123.1 mm)
- plan t 0.0 (swap_around (forward)) s: gripper (left) makes way toward [409, -47, 140]
- plan t 3.0 (swap_around (forward)) s: gripper (left) makes way toward [435, -77, 140]
- plan t 3.4 (swap_around (forward)) s: knife (right) at its goal, roles released
- plan t 4.3 (swap_around (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 111.2 mm)
- plan t 4.3 (swap_around (forward)) s: knife (right) makes way toward [341, 35, 140]
- plan t 6.1 (swap_around (forward)) s: knife (right) makes way toward [301, 35, 140]
- plan t 8.4 (swap_around (forward)) s: gripper (left) at its goal, roles released
- plan t 7.3 (t11b_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 7.3 (t11b_work (forward)) s: regrip
- plan t 14.1 (t11b_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 14.1 (t11b_work (forward)) s: regrip
- plan t 29.1 (t11b_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 29.1 (t11b_work (forward)) s: regrip
- plan t 0.0 (swap_around (back)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 123.1 mm)
- plan t 0.0 (swap_around (back)) s: gripper (left) makes way toward [359, -62, 140]
- plan t 3.2 (swap_around (back)) s: knife (right) at its goal, roles released
- plan t 4.2 (swap_around (back)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 45.9 mm)
- plan t 4.2 (swap_around (back)) s: knife (right) makes way toward [279, 37, 140]
- plan t 5.5 (swap_around (back)) s: knife (right) makes way toward [279, -24, 140]
- plan t 5.9 (swap_around (back)) s: gripper (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 22.9 | 16 |
| tip - tip (centres) | 34.0 | 24 |
| shaft - shaft (surface) | 22.2 | 7 |
| shaft - camera pole | 189.4 | 7 |
| shaft - camera | 79.2 | 7 |
| shaft - obstacle (pencil) | 17.3 | 7 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 406.9 | 421.1 |
| camera | 420.4 | 431.1 |
| plate | 94.9 | 97.7 |
| plate b | 55.0 | 63.7 |
| plate c | 43.2 | 44.1 |
| plate d | 47.3 | 44.7 |
| plate sponge | 68.2 | 77.2 |
| depth limit | 15.6 | 13.3 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, BACKUP_RETRACT, DEGRADED, NOMINAL.
- Supervisor transitions: 5:
  - t = 250.48 s, right: NOMINAL -> BACKUP_RETRACT (progress (no plan progress: retract, hold and end the task))
  - t = 250.5 s, right: BACKUP_RETRACT -> BACKUP_HOLD (retract finished)
  - t = 227.46 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 250.48 s, left: DEGRADED -> BACKUP_RETRACT (progress (no plan progress: retract, hold and end the task))
  - t = 250.5 s, left: BACKUP_RETRACT -> BACKUP_HOLD (retract finished)
- Monitor failures: 3:
  - right: progress: first at t = 250.48 s, 52 ticks
  - left: schedule: first at t = 227.46 s, 1203 ticks
  - left: progress: first at t = 250.48 s, 52 ticks
- SCOTS filter changed 5.2 % of the nominal commands.
- ServoJ commands streamed: 25050; late control ticks: 0.
- Controller replies read: {'right': 12525, 'left': 12525}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
