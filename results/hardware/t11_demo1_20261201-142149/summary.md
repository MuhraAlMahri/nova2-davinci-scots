# Simulation: task t11 (2026-12-01 14:24)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap_around forward, t11_work forward, swap_around back; certified by plan.check)).
- **Task time: 63.76 s** (both tips settled within 4.3 mm of the plan's end); plan 57.7 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 3.3 mm, left 3.2 mm (to the task goal: right 3.2 / left 3.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 9.2 mm, left 9.6 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 57.7 s, both arms moving 22.2 s; right of way held: knife (right) 11.3 s, gripper (left) 3.5 s.

- plan t 0.0 (swap_around (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap_around (forward)) s: gripper (left) makes way toward [379, 79, 140]
- plan t 3.8 (swap_around (forward)) s: gripper (left) makes way toward [419, 79, 140]
- plan t 4.6 (swap_around (forward)) s: knife (right) at its goal, roles released
- plan t 7.8 (t11_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 7.8 (t11_work (forward)) s: regrip
- plan t 15.1 (t11_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 15.1 (t11_work (forward)) s: regrip
- plan t 30.3 (t11_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 30.3 (t11_work (forward)) s: cut_ends
- plan t 30.3 (t11_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 14.3 mm, gripper 15.5 mm)
- plan t 30.3 (t11_work (forward)) s: gripper (left) makes way toward [384, 141, 50]
- plan t 31.0 (t11_work (forward)) s: knife (right) at its goal, roles released
- plan t 31.0 (t11_work (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 27.0 mm, gripper 8.5 mm)
- plan t 31.0 (t11_work (forward)) s: knife (right) makes way toward [411, 30, 32]
- plan t 31.3 (t11_work (forward)) s: gripper (left) at its goal, roles released
- plan t 32.9 (t11_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 68.3 mm, gripper 178.2 mm)
- plan t 32.9 (t11_work (forward)) s: gripper (left) makes way toward [431, 37, 36]
- plan t 35.7 (t11_work (forward)) s: knife (right) at its goal, roles released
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
| instruments, nearest surfaces | 28.3 | 20 |
| tip - tip (centres) | 44.3 | 28 |
| shaft - shaft (surface) | 28.1 | 20 |
| shaft - camera pole | 159.2 | 20 |
| shaft - camera | 46.6 | 20 |
| shaft - obstacle (pencil) | 30.2 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 275.2 | 280.7 |
| camera | 329.2 | 333.6 |
| plate | 49.0 | 50.3 |
| plate sponge | 90.5 | 95.8 |
| depth limit | 15.0 | 11.6 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 72:
  - t = 2.26 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 40 mm/s))
  - t = 2.78 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 2.8 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 3.0 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 44 mm/s))
  - t = 3.52 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 3.54 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 3.62 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 52 mm/s))
  - t = 4.16 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 4.18 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 4.22 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 52 mm/s))
  - t = 4.74 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 4.76 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 4.82 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 53 mm/s))
  - t = 5.34 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 5.36 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 5.42 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 53 mm/s))
  - t = 5.94 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 5.96 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 6.04 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 53 mm/s))
  - t = 6.56 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 6.58 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 6.64 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 51 mm/s))
  - t = 7.16 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 7.18 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 7.28 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 46 mm/s))
  - t = 7.8 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 7.82 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 7.92 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 46 mm/s))
  - t = 8.46 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 8.48 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 28.9 s, right: NOMINAL -> BACKUP_HOLD (shafts (shaft-shaft))
  - t = 29.42 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 29.44 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 2.26 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 40 mm/s))
  - t = 2.78 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 2.8 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 3.0 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 44 mm/s))
  - t = 3.52 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 3.54 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 3.62 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 52 mm/s))
  - t = 4.16 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 4.18 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 4.22 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 52 mm/s))
  - t = 4.74 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 4.76 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 4.82 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 53 mm/s))
  - t = 5.34 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 5.36 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 5.42 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 53 mm/s))
  - t = 5.94 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 5.96 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 6.04 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 53 mm/s))
  - t = 6.56 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 6.58 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 6.64 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 51 mm/s))
  - t = 7.16 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 7.18 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 7.28 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 46 mm/s))
  - t = 7.8 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 7.82 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 7.92 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 46 mm/s))
  - t = 8.46 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 8.48 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 9.5 s, left: NOMINAL -> DEGRADED (residual)
  - t = 9.6 s, left: DEGRADED -> NOMINAL (clear)
  - t = 10.3 s, left: NOMINAL -> DEGRADED (residual)
  - t = 10.4 s, left: DEGRADED -> NOMINAL (clear)
  - t = 14.3 s, left: NOMINAL -> DEGRADED (residual)
  - t = 14.4 s, left: DEGRADED -> NOMINAL (clear)
  - t = 28.9 s, left: NOMINAL -> BACKUP_HOLD (shafts (shaft-shaft))
  - t = 29.42 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 29.44 s, left: RECOVERY -> NOMINAL (new operator command)
- Monitor failures: 5:
  - right: tip_separation: first at t = 2.26 s, 10 ticks
  - right: shafts: first at t = 28.9 s, 1 ticks
  - left: tip_separation: first at t = 2.26 s, 10 ticks
  - left: residual: first at t = 9.5 s, 15 ticks
  - left: shafts: first at t = 28.9 s, 1 ticks
- SCOTS filter changed 0.6 % of the nominal commands.
- ServoJ commands streamed: 7675; late control ticks: 0.
- Controller replies read: {'right': 3920, 'left': 3755}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
