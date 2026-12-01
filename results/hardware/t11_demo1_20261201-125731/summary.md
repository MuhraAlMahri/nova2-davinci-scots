# Simulation: task t11 (2026-12-01 12:59)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap_around forward, t11_work forward, swap_around back; certified by plan.check)).
- **Task time: 73.68 s** (both tips settled within 4.3 mm of the plan's end); plan 73.2 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.9 mm, left 1.4 mm (to the task goal: right 2.8 / left 1.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.8 mm, left 5.4 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 73.2 s, both arms moving 15.3 s; right of way held: knife (right) 7.8 s, gripper (left) 3.2 s.

- plan t 0.0 (swap_around (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 (swap_around (forward)) s: gripper (left) makes way toward [379, 79, 140]
- plan t 3.8 (swap_around (forward)) s: gripper (left) makes way toward [419, 79, 140]
- plan t 4.6 (swap_around (forward)) s: knife (right) at its goal, roles released
- plan t 7.6 (t11_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 7.6 (t11_work (forward)) s: regrip
- plan t 14.8 (t11_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 14.8 (t11_work (forward)) s: regrip
- plan t 30.2 (t11_work (forward)) s: right of way to the **knife (right)** (support: the cut comes too close to the pressing gripper, the gripper lets go)
- plan t 30.2 (t11_work (forward)) s: regrip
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
| instruments, nearest surfaces | 28.5 | 20 |
| tip - tip (centres) | 45.7 | 28 |
| shaft - shaft (surface) | 28.0 | 20 |
| shaft - camera pole | 159.0 | 20 |
| shaft - camera | 46.4 | 20 |
| shaft - obstacle (pencil) | 27.9 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 275.7 | 280.8 |
| camera | 330.1 | 335.6 |
| plate | 45.7 | 57.0 |
| plate sponge | 90.3 | 94.4 |
| depth limit | 15.3 | 12.7 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 10:
  - t = 55.14 s, right: NOMINAL -> BACKUP_HOLD (shafts (shaft-plate))
  - t = 55.66 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 55.68 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 73.2 s, right: NOMINAL -> DEGRADED (residual)
  - t = 73.3 s, right: DEGRADED -> NOMINAL (clear)
  - t = 55.14 s, left: NOMINAL -> BACKUP_HOLD (shafts (shaft-plate))
  - t = 55.66 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 55.68 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 68.8 s, left: NOMINAL -> DEGRADED (residual)
  - t = 68.9 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 4:
  - right: shafts: first at t = 55.14 s, 1 ticks
  - right: residual: first at t = 73.2 s, 5 ticks
  - left: shafts: first at t = 55.14 s, 1 ticks
  - left: residual: first at t = 68.8 s, 5 ticks
- SCOTS filter changed 0.6 % of the nominal commands.
- ServoJ commands streamed: 9312; late control ticks: 0.
- Controller replies read: {'right': 4656, 'left': 4656}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
