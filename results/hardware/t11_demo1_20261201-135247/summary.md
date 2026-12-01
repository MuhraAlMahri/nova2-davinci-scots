# Simulation: task t11 (2026-12-01 13:55)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap_around forward, t11_work forward, swap_around back; certified by plan.check)).
- **Task time: 78.14 s** (both tips settled within 4.3 mm of the plan's end); plan 72.1 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.3 mm, left 1.8 mm (to the task goal: right 2.2 / left 2.0 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 9.7 mm, left 9.8 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 72.1 s, both arms moving 15.0 s; right of way held: knife (right) 7.8 s, gripper (left) 3.2 s.

- plan t 0.0 (swap_around (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap_around (forward)) s: gripper (left) makes way toward [379, 79, 140]
- plan t 3.8 (swap_around (forward)) s: gripper (left) makes way toward [419, 79, 140]
- plan t 4.6 (swap_around (forward)) s: knife (right) at its goal, roles released
- plan t 7.8 (t11_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 7.8 (t11_work (forward)) s: regrip
- plan t 14.7 (t11_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 14.7 (t11_work (forward)) s: regrip
- plan t 30.6 (t11_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 30.6 (t11_work (forward)) s: regrip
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
| instruments, nearest surfaces | 30.3 | 20 |
| tip - tip (centres) | 45.2 | 28 |
| shaft - shaft (surface) | 27.9 | 20 |
| shaft - camera pole | 158.9 | 20 |
| shaft - camera | 46.4 | 20 |
| shaft - obstacle (pencil) | 30.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 274.9 | 280.5 |
| camera | 330.5 | 335.4 |
| plate | 48.4 | 58.3 |
| plate sponge | 89.1 | 94.2 |
| depth limit | 15.6 | 12.3 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 76:
  - t = 2.32 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 39 mm/s))
  - t = 2.84 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 2.86 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 3.0 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 43 mm/s))
  - t = 3.52 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 3.54 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 3.62 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 50 mm/s))
  - t = 4.16 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 4.18 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 4.22 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 50 mm/s))
  - t = 4.74 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 4.76 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 4.82 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 52 mm/s))
  - t = 5.34 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 5.36 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 5.42 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 51 mm/s))
  - t = 5.94 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 5.96 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 6.02 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 52 mm/s))
  - t = 6.54 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 6.56 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 6.66 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 49 mm/s))
  - t = 7.18 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 7.2 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 20.72 s, right: NOMINAL -> BACKUP_HOLD (shafts (shaft-shaft))
  - t = 21.24 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 21.26 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 39.5 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 29 mm/s))
  - t = 40.02 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 40.04 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 44.1 s, right: NOMINAL -> DEGRADED (residual)
  - t = 44.2 s, right: DEGRADED -> NOMINAL (clear)
  - t = 59.9 s, right: NOMINAL -> BACKUP_HOLD (shafts (shaft-plate))
  - t = 60.42 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 60.44 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 77.7 s, right: NOMINAL -> DEGRADED (residual)
  - t = 77.8 s, right: DEGRADED -> NOMINAL (clear)
  - t = 2.32 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 39 mm/s))
  - t = 2.84 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 2.86 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 3.0 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 43 mm/s))
  - t = 3.52 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 3.54 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 3.62 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 50 mm/s))
  - t = 4.16 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 4.18 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 4.22 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 50 mm/s))
  - t = 4.74 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 4.76 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 4.82 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 52 mm/s))
  - t = 5.34 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 5.36 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 5.42 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 51 mm/s))
  - t = 5.94 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 5.96 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 6.02 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 52 mm/s))
  - t = 6.54 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 6.56 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 6.66 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 49 mm/s))
  - t = 7.18 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 7.2 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 8.4 s, left: NOMINAL -> DEGRADED (residual)
  - t = 8.5 s, left: DEGRADED -> NOMINAL (clear)
  - t = 13.2 s, left: NOMINAL -> DEGRADED (residual)
  - t = 13.3 s, left: DEGRADED -> NOMINAL (clear)
  - t = 20.72 s, left: NOMINAL -> BACKUP_HOLD (shafts (shaft-shaft))
  - t = 21.24 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 21.26 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 39.5 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 29 mm/s))
  - t = 40.02 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 40.04 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 59.9 s, left: NOMINAL -> BACKUP_HOLD (shafts (shaft-plate))
  - t = 60.42 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 60.44 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 73.7 s, left: NOMINAL -> DEGRADED (residual)
  - t = 73.8 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 6:
  - right: tip_separation: first at t = 2.32 s, 9 ticks
  - right: shafts: first at t = 20.72 s, 2 ticks
  - right: residual: first at t = 44.1 s, 10 ticks
  - left: tip_separation: first at t = 2.32 s, 9 ticks
  - left: residual: first at t = 8.4 s, 15 ticks
  - left: shafts: first at t = 20.72 s, 2 ticks
- SCOTS filter changed 0.9 % of the nominal commands.
- ServoJ commands streamed: 9117; late control ticks: 0.
- Controller replies read: {'right': 4640, 'left': 4477}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
