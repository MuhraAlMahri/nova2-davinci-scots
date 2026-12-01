# Simulation: task t11 (2026-12-01 11:05)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap_around forward, t11_work forward, swap_around back; certified by plan.check)).
- **Task time: None s** (both tips settled within 4.3 mm of the plan's end); plan 59.5 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 8.0 mm, left 66.3 mm (to the task goal: right 7.9 / left 66.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 9.3 mm, left 30.9 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 59.5 s, both arms moving 19.9 s; right of way held: knife (right) 11.7 s, gripper (left) 7.8 s.

- plan t 0.0 (swap_around (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap_around (forward)) s: gripper (left) makes way toward [379, 79, 140]
- plan t 3.8 (swap_around (forward)) s: gripper (left) makes way toward [419, 79, 140]
- plan t 4.6 (swap_around (forward)) s: knife (right) at its goal, roles released
- plan t 6.6 (t11_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 6.6 (t11_work (forward)) s: regrip
- plan t 11.4 (t11_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 11.4 (t11_work (forward)) s: regrip
- plan t 29.9 (t11_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 1.0 mm, gripper 0.0 mm)
- plan t 29.9 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 30.0 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 30.1 (t11_work (forward)) s: knife (right) at its goal, roles released
- plan t 30.8 (t11_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 94.6 mm, gripper 0.0 mm)
- plan t 30.8 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 30.9 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 31.0 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 31.1 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 31.2 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 31.3 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 31.4 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 31.5 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 31.6 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 31.7 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 31.8 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 31.9 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 32.0 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 32.1 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 32.2 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 32.3 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 32.4 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 32.5 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 32.6 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 32.7 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 32.8 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 32.9 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 33.0 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 33.1 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 33.2 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 33.3 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 33.4 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 33.5 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 33.6 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 33.7 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 33.8 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 33.9 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 34.0 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 34.1 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 34.2 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 34.3 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 34.4 (t11_work (forward)) s: gripper (left) makes way toward [450, 113, 81]
- plan t 34.5 (t11_work (forward)) s: knife (right) at its goal, roles released
- plan t 36.3 (t11_work (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 124.5 mm)
- plan t 36.3 (t11_work (forward)) s: knife (right) makes way toward [339, 144, 140]
- plan t 37.6 (t11_work (forward)) s: knife (right) makes way toward [300, 144, 140]
- plan t 38.9 (t11_work (forward)) s: knife (right) makes way toward [279, 175, 153]
- plan t 40.9 (t11_work (forward)) s: gripper (left) at its goal, roles released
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
| instruments, nearest surfaces | 23.6 | 20 |
| tip - tip (centres) | 48.8 | 28 |
| shaft - shaft (surface) | 27.9 | 20 |
| shaft - camera pole | 159.1 | 20 |
| shaft - camera | 46.6 | 20 |
| shaft - obstacle (pencil) | 29.9 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 281.5 | 284.7 |
| camera | 329.5 | 337.8 |
| plate | 47.8 | 59.9 |
| plate sponge | 101.1 | 97.6 |
| depth limit | 15.3 | 16.5 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, BACKUP_RETRACT, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 93:
  - t = 2.32 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 38 mm/s))
  - t = 2.84 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 2.86 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 3.0 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 42 mm/s))
  - t = 3.52 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 3.54 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 3.62 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 53 mm/s))
  - t = 4.16 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 4.18 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 4.22 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 49 mm/s))
  - t = 4.74 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 4.76 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 4.82 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 51 mm/s))
  - t = 5.34 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 5.36 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 5.42 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 51 mm/s))
  - t = 5.94 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 5.96 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 6.02 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 52 mm/s))
  - t = 6.54 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 6.56 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 6.68 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 47 mm/s))
  - t = 7.2 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 7.22 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 7.32 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 48 mm/s))
  - t = 7.84 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 7.86 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 7.92 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 46 mm/s))
  - t = 8.46 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 8.48 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 20.64 s, right: NOMINAL -> BACKUP_HOLD (shafts (shaft-shaft))
  - t = 21.16 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 21.18 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 37.6 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 28 mm/s))
  - t = 38.12 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 38.14 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 42.06 s, right: NOMINAL -> BACKUP_HOLD (tip_separation)
  - t = 42.58 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 42.6 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 50.78 s, right: NOMINAL -> BACKUP_HOLD (shafts (shaft-plate))
  - t = 51.3 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 51.32 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 2.32 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 38 mm/s))
  - t = 2.84 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 2.86 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 3.0 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 42 mm/s))
  - t = 3.52 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 3.54 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 3.62 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 53 mm/s))
  - t = 4.16 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 4.18 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 4.22 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 49 mm/s))
  - t = 4.74 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 4.76 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 4.82 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 51 mm/s))
  - t = 5.34 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 5.36 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 5.42 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 51 mm/s))
  - t = 5.94 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 5.96 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 6.02 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 52 mm/s))
  - t = 6.54 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 6.56 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 6.68 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 47 mm/s))
  - t = 7.2 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 7.22 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 7.32 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 48 mm/s))
  - t = 7.84 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 7.86 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 7.92 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 46 mm/s))
  - t = 8.46 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 8.48 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 9.5 s, left: NOMINAL -> DEGRADED (residual)
  - t = 9.6 s, left: DEGRADED -> NOMINAL (clear)
  - t = 10.3 s, left: NOMINAL -> DEGRADED (residual)
  - t = 10.4 s, left: DEGRADED -> NOMINAL (clear)
  - t = 14.3 s, left: NOMINAL -> DEGRADED (residual)
  - t = 14.4 s, left: DEGRADED -> NOMINAL (clear)
  - t = 20.64 s, left: NOMINAL -> BACKUP_HOLD (shafts (shaft-shaft))
  - t = 21.16 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 21.18 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 37.6 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 28 mm/s))
  - t = 38.12 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 38.14 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 38.6 s, left: NOMINAL -> BACKUP_RETRACT (domain (p=[-421.9, -498.8, 18.5]))
  - t = 42.06 s, left: BACKUP_RETRACT -> BACKUP_HOLD (tip_separation)
  - t = 42.58 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 42.6 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 42.6 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 44.92 s, left: DEGRADED -> NOMINAL (clear)
  - t = 50.78 s, left: NOMINAL -> BACKUP_HOLD (shafts (shaft-plate))
  - t = 51.3 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 51.32 s, left: RECOVERY -> NOMINAL (new operator command)
- Monitor failures: 7:
  - right: tip_separation: first at t = 2.32 s, 12 ticks
  - right: shafts: first at t = 20.64 s, 2 ticks
  - left: tip_separation: first at t = 2.32 s, 12 ticks
  - left: residual: first at t = 9.5 s, 15 ticks
  - left: shafts: first at t = 20.64 s, 2 ticks
  - left: domain: first at t = 38.6 s, 5 ticks
  - left: schedule: first at t = 40.3 s, 231 ticks
- SCOTS filter changed 2.8 % of the nominal commands.
- ServoJ commands streamed: 7516; late control ticks: 0.
- Controller replies read: {'right': 3705, 'left': 3809}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
