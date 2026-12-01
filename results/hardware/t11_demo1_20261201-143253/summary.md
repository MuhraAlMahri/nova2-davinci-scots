# Simulation: task t11 (2026-12-01 14:35)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (swap_around forward, t11_work forward, swap_around back; certified by plan.check)).
- **Task time: 58.18 s** (both tips settled within 4.3 mm of the plan's end); plan 57.7 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 3.3 mm, left 2.1 mm (to the task goal: right 3.1 / left 2.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 6.4 mm, left 5.7 mm.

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
| instruments, nearest surfaces | 28.9 | 20 |
| tip - tip (centres) | 43.6 | 28 |
| shaft - shaft (surface) | 27.9 | 20 |
| shaft - camera pole | 160.0 | 20 |
| shaft - camera | 47.2 | 20 |
| shaft - obstacle (pencil) | 30.5 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 275.5 | 280.5 |
| camera | 329.8 | 334.2 |
| plate | 49.0 | 51.6 |
| plate sponge | 90.3 | 95.2 |
| depth limit | 15.6 | 12.5 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 20:
  - t = 2.34 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 37 mm/s))
  - t = 2.86 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 2.88 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 57.7 s, right: NOMINAL -> DEGRADED (residual)
  - t = 57.8 s, right: DEGRADED -> NOMINAL (clear)
  - t = 2.34 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 37 mm/s))
  - t = 2.86 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 2.88 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 5.2 s, left: NOMINAL -> DEGRADED (residual)
  - t = 5.3 s, left: DEGRADED -> NOMINAL (clear)
  - t = 9.2 s, left: NOMINAL -> DEGRADED (residual)
  - t = 9.3 s, left: DEGRADED -> NOMINAL (clear)
  - t = 14.5 s, left: NOMINAL -> DEGRADED (residual)
  - t = 14.6 s, left: DEGRADED -> NOMINAL (clear)
  - t = 50.6 s, left: NOMINAL -> DEGRADED (residual)
  - t = 50.7 s, left: DEGRADED -> NOMINAL (clear)
  - t = 53.3 s, left: NOMINAL -> DEGRADED (residual)
  - t = 53.4 s, left: DEGRADED -> NOMINAL (clear)
  - t = 53.7 s, left: NOMINAL -> DEGRADED (residual)
  - t = 53.8 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 4:
  - right: tip_separation: first at t = 2.34 s, 1 ticks
  - right: residual: first at t = 57.7 s, 5 ticks
  - left: tip_separation: first at t = 2.34 s, 1 ticks
  - left: residual: first at t = 5.2 s, 30 ticks
- SCOTS filter changed 1.0 % of the nominal commands.
- ServoJ commands streamed: 7602; late control ticks: 0.
- Controller replies read: {'right': 3885, 'left': 3717}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
