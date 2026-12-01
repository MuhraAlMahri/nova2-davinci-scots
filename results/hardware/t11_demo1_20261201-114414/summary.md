# Simulation: task t11 (2026-12-01 11:45)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap_around forward, t11_work forward, swap_around back; certified by plan.check)).
- **Task time: 35.24 s** (both tips settled within 4.3 mm of the plan's end); plan 34.3 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.5 mm, left 2.5 mm (to the task goal: right 2.4 / left 2.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 6.4 mm, left 5.4 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 34.3 s, both arms moving 20.1 s; right of way held: knife (right) 8.1 s, gripper (left) 3.2 s.

- plan t 0.0 (swap_around (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap_around (forward)) s: gripper (left) makes way toward [379, 79, 140]
- plan t 3.8 (swap_around (forward)) s: gripper (left) makes way toward [419, 79, 140]
- plan t 4.6 (swap_around (forward)) s: knife (right) at its goal, roles released
- plan t 7.0 (t11_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 7.0 (t11_work (forward)) s: regrip
- plan t 12.4 (t11_work (forward)) s: cut_ends
- plan t 13.7 (t11_work (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 9.0 mm, gripper 105.2 mm)
- plan t 13.7 (t11_work (forward)) s: gripper (left) makes way toward [273, 43, 42]
- plan t 14.0 (t11_work (forward)) s: knife (right) at its goal, roles released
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
| tip - tip (centres) | 46.7 | 28 |
| shaft - shaft (surface) | 29.8 | 20 |
| shaft - camera pole | 160.1 | 20 |
| shaft - camera | 47.5 | 20 |
| shaft - obstacle (pencil) | 30.5 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 274.9 | 281.6 |
| camera | 329.7 | 334.6 |
| plate | 49.2 | 94.8 |
| plate sponge | 89.7 | 96.2 |
| depth limit | 15.4 | 17.1 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 22:
  - t = 2.34 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 37 mm/s))
  - t = 2.86 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 2.88 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 15.94 s, right: NOMINAL -> BACKUP_HOLD (shafts (shaft-shaft))
  - t = 16.46 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 16.48 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 34.8 s, right: NOMINAL -> DEGRADED (residual)
  - t = 34.9 s, right: DEGRADED -> NOMINAL (clear)
  - t = 2.34 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 37 mm/s))
  - t = 2.86 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 2.88 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 5.2 s, left: NOMINAL -> DEGRADED (residual)
  - t = 5.3 s, left: DEGRADED -> NOMINAL (clear)
  - t = 9.2 s, left: NOMINAL -> DEGRADED (residual)
  - t = 9.3 s, left: DEGRADED -> NOMINAL (clear)
  - t = 14.5 s, left: NOMINAL -> DEGRADED (residual)
  - t = 14.6 s, left: DEGRADED -> NOMINAL (clear)
  - t = 15.94 s, left: NOMINAL -> BACKUP_HOLD (shafts (shaft-shaft))
  - t = 16.46 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 16.48 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 30.4 s, left: NOMINAL -> DEGRADED (residual)
  - t = 30.5 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 6:
  - right: tip_separation: first at t = 2.34 s, 1 ticks
  - right: shafts: first at t = 15.94 s, 1 ticks
  - right: residual: first at t = 34.8 s, 5 ticks
  - left: tip_separation: first at t = 2.34 s, 1 ticks
  - left: residual: first at t = 5.2 s, 20 ticks
  - left: shafts: first at t = 15.94 s, 1 ticks
- SCOTS filter changed 1.3 % of the nominal commands.
- ServoJ commands streamed: 5285; late control ticks: 0.
- Controller replies read: {'right': 2511, 'left': 2774}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
