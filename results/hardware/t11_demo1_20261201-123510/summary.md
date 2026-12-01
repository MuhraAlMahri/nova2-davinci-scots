# Simulation: task t11 (2026-12-01 12:37)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap_around forward, t11_work forward, swap_around back; certified by plan.check)).
- **Task time: 70.62 s** (both tips settled within 4.3 mm of the plan's end); plan 69.7 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.9 mm, left 2.3 mm (to the task goal: right 1.8 / left 2.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 6.6 mm, left 5.7 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 69.7 s, both arms moving 15.3 s; right of way held: knife (right) 7.8 s, gripper (left) 3.2 s.

- plan t 0.0 (swap_around (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap_around (forward)) s: gripper (left) makes way toward [379, 79, 140]
- plan t 3.8 (swap_around (forward)) s: gripper (left) makes way toward [419, 79, 140]
- plan t 4.6 (swap_around (forward)) s: knife (right) at its goal, roles released
- plan t 7.0 (t11_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 7.0 (t11_work (forward)) s: regrip
- plan t 12.9 (t11_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 12.9 (t11_work (forward)) s: regrip
- plan t 27.4 (t11_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 27.4 (t11_work (forward)) s: regrip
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
| instruments, nearest surfaces | 28.8 | 20 |
| tip - tip (centres) | 46.3 | 28 |
| shaft - shaft (surface) | 27.7 | 20 |
| shaft - camera pole | 158.7 | 20 |
| shaft - camera | 46.2 | 20 |
| shaft - obstacle (pencil) | 29.8 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 274.6 | 281.6 |
| camera | 330.4 | 335.3 |
| plate | 48.7 | 57.9 |
| plate sponge | 88.8 | 95.5 |
| depth limit | 14.4 | 16.6 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 16:
  - t = 35.9 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 30 mm/s))
  - t = 36.42 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 36.44 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 52.42 s, right: NOMINAL -> BACKUP_HOLD (shafts (shaft-plate))
  - t = 52.94 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 52.96 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 70.2 s, right: NOMINAL -> DEGRADED (residual)
  - t = 70.3 s, right: DEGRADED -> NOMINAL (clear)
  - t = 35.9 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 30 mm/s))
  - t = 36.42 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 36.44 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 52.42 s, left: NOMINAL -> BACKUP_HOLD (shafts (shaft-plate))
  - t = 52.94 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 52.96 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 65.8 s, left: NOMINAL -> DEGRADED (residual)
  - t = 65.9 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 6:
  - right: tip_separation: first at t = 35.9 s, 1 ticks
  - right: shafts: first at t = 52.42 s, 1 ticks
  - right: residual: first at t = 70.2 s, 5 ticks
  - left: tip_separation: first at t = 35.9 s, 1 ticks
  - left: shafts: first at t = 52.42 s, 1 ticks
  - left: residual: first at t = 65.8 s, 5 ticks
- SCOTS filter changed 1.8 % of the nominal commands.
- ServoJ commands streamed: 8970; late control ticks: 0.
- Controller replies read: {'right': 4485, 'left': 4485}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
