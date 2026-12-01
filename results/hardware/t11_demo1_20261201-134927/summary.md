# Simulation: task t11 (2026-12-01 13:52)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap_around forward, t11_work forward, swap_around back; certified by plan.check)).
- **Task time: 74.16 s** (both tips settled within 4.3 mm of the plan's end); plan 72.1 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.2 mm, left 1.7 mm (to the task goal: right 2.0 / left 1.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 7.2 mm, left 5.2 mm.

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
| instruments, nearest surfaces | 28.8 | 20 |
| tip - tip (centres) | 44.4 | 28 |
| shaft - shaft (surface) | 27.0 | 20 |
| shaft - camera pole | 158.6 | 20 |
| shaft - camera | 46.1 | 20 |
| shaft - obstacle (pencil) | 29.0 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 275.5 | 281.4 |
| camera | 330.2 | 335.8 |
| plate | 48.0 | 57.8 |
| plate sponge | 90.1 | 95.0 |
| depth limit | 14.5 | 12.2 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 32:
  - t = 16.06 s, right: NOMINAL -> BACKUP_HOLD (shafts (shaft-shaft))
  - t = 16.58 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 16.6 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 23.58 s, right: NOMINAL -> BACKUP_HOLD (shafts (shaft-shaft))
  - t = 24.1 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 24.12 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 35.46 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 29 mm/s))
  - t = 35.98 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 36.0 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 40.1 s, right: NOMINAL -> DEGRADED (residual)
  - t = 40.2 s, right: DEGRADED -> NOMINAL (clear)
  - t = 55.86 s, right: NOMINAL -> BACKUP_HOLD (shafts (shaft-plate))
  - t = 56.38 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 56.4 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 73.7 s, right: NOMINAL -> DEGRADED (residual)
  - t = 73.8 s, right: DEGRADED -> NOMINAL (clear)
  - t = 16.06 s, left: NOMINAL -> BACKUP_HOLD (shafts (shaft-shaft))
  - t = 16.58 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 16.6 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 23.58 s, left: NOMINAL -> BACKUP_HOLD (shafts (shaft-shaft))
  - t = 24.1 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 24.12 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 35.46 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 29 mm/s))
  - t = 35.98 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 36.0 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 48.5 s, left: NOMINAL -> DEGRADED (residual)
  - t = 48.6 s, left: DEGRADED -> NOMINAL (clear)
  - t = 55.86 s, left: NOMINAL -> BACKUP_HOLD (shafts (shaft-plate))
  - t = 56.38 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 56.4 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 69.3 s, left: NOMINAL -> DEGRADED (residual)
  - t = 69.4 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 6:
  - right: shafts: first at t = 16.06 s, 3 ticks
  - right: tip_separation: first at t = 35.46 s, 1 ticks
  - right: residual: first at t = 40.1 s, 10 ticks
  - left: shafts: first at t = 16.06 s, 3 ticks
  - left: tip_separation: first at t = 35.46 s, 1 ticks
  - left: residual: first at t = 48.5 s, 10 ticks
- SCOTS filter changed 0.7 % of the nominal commands.
- ServoJ commands streamed: 9268; late control ticks: 0.
- Controller replies read: {'right': 4715, 'left': 4553}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
