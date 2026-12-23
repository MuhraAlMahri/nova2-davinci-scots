# Simulation: task t11 (2026-12-11 19:24)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (sequence (swap_around forward, t11_work forward, swap_around back; certified by plan.check)).
- **Task time: None s** (both tips settled within 4.3 mm of the plan's end); plan 38.1 s, run x3.6 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 99.4 mm, left 136.9 mm (to the task goal: right 99.4 / left 136.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.8 mm, left 20.3 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 38.1 s, both arms moving 22.7 s; right of way held: knife (right) 6.6 s, gripper (left) 6.7 s.

- plan t 0.0 (swap_around (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 123.1 mm)
- plan t 0.0 (swap_around (forward)) s: gripper (left) makes way toward [409, -47, 140]
- plan t 3.3 (swap_around (forward)) s: gripper (left) makes way toward [434, -78, 140]
- plan t 3.4 (swap_around (forward)) s: knife (right) at its goal, roles released
- plan t 3.4 (swap_around (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 132.7 mm)
- plan t 3.4 (swap_around (forward)) s: knife (right) makes way toward [345, 39, 140]
- plan t 4.9 (swap_around (forward)) s: knife (right) makes way toward [304, 38, 140]
- plan t 6.2 (swap_around (forward)) s: knife (right) makes way toward [265, 38, 140]
- plan t 8.3 (swap_around (forward)) s: gripper (left) at its goal, roles released
- plan t 6.9 (t11_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 6.9 (t11_work (forward)) s: regrip
- plan t 13.6 (t11_work (forward)) s: cut_ends
- plan t 0.0 (swap_around (back)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 123.1 mm)
- plan t 0.0 (swap_around (back)) s: gripper (left) makes way toward [359, -62, 140]
- plan t 3.2 (swap_around (back)) s: knife (right) at its goal, roles released
- plan t 4.2 (swap_around (back)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 49.5 mm)
- plan t 4.2 (swap_around (back)) s: knife (right) makes way toward [279, 37, 140]
- plan t 5.5 (swap_around (back)) s: knife (right) makes way toward [279, -44, 140]
- plan t 6.0 (swap_around (back)) s: gripper (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 31.7 | 20 |
| tip - tip (centres) | 59.5 | 28 |
| shaft - shaft (surface) | 33.5 | 7 |
| shaft - camera pole | 183.6 | 7 |
| shaft - camera | 74.1 | 7 |
| shaft - obstacle (pencil) | 17.7 | 7 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 404.0 | 421.1 |
| camera | 418.3 | 431.1 |
| plate | 95.0 | 97.7 |
| plate b | 55.2 | 87.3 |
| plate c | 43.5 | 89.3 |
| plate d | 47.6 | 98.7 |
| plate sponge | 66.6 | 77.2 |
| depth limit | 15.9 | 13.5 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, BACKUP_RETRACT, DEGRADED, NOMINAL.
- Supervisor transitions: 5:
  - t = 127.7 s, right: NOMINAL -> BACKUP_RETRACT (progress (no plan progress: retract, hold and end the task))
  - t = 127.72 s, right: BACKUP_RETRACT -> BACKUP_HOLD (retract finished)
  - t = 105.88 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 127.7 s, left: DEGRADED -> BACKUP_RETRACT (progress (no plan progress: retract, hold and end the task))
  - t = 127.72 s, left: BACKUP_RETRACT -> BACKUP_HOLD (retract finished)
- Monitor failures: 3:
  - right: progress: first at t = 127.7 s, 52 ticks
  - left: schedule: first at t = 105.88 s, 1143 ticks
  - left: progress: first at t = 127.7 s, 52 ticks
- SCOTS filter changed 9.4 % of the nominal commands.
- ServoJ commands streamed: 12772; late control ticks: 0.
- Controller replies read: {'right': 6386, 'left': 6386}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
