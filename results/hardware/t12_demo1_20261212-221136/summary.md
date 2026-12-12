# Simulation: task t12 (2026-12-12 22:13)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 40 mm/s cap; plan: cache, demo 1 legs from the forward end, re-checked (sequence (t12_swap forward, t12_work forward, t12_swap back; certified by plan.check)).
- **Task time: 53.06 s** (both tips settled within 4.3 mm of the plan's end); plan 52.8 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.4 mm, left 3.9 mm (to the task goal: right 2.1 / left 4.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 7.5 mm, left 5.3 mm.

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 52.8 s, both arms moving 10.1 s; right of way held: knife (right) 4.3 s, gripper (left) 4.3 s.

- plan t 0.0 (t12_swap (forward)) s: right of way to the **knife (right)** (closest to its target; to target: knife 55.7 mm, gripper 103.2 mm)
- plan t 0.0 (t12_swap (forward)) s: gripper (left) makes way toward [394, 212, 165]
- plan t 1.9 (t12_swap (forward)) s: gripper (left) makes way toward [395, 172, 165]
- plan t 2.3 (t12_swap (forward)) s: knife (right) at its goal, roles released
- plan t 3.0 (t12_swap (forward)) s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 110.3 mm)
- plan t 3.0 (t12_swap (forward)) s: knife (right) makes way toward [291, 213, 165]
- plan t 7.3 (t12_swap (forward)) s: gripper (left) at its goal, roles released
- plan t 0.0 (t12_swap (back)) s: right of way to the **knife (right)** (closest to its target; to target: knife 55.7 mm, gripper 103.2 mm)
- plan t 0.0 (t12_swap (back)) s: gripper (left) makes way toward [335, 117, 165]
- plan t 2.0 (t12_swap (back)) s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 26.6 | 20 |
| tip - tip (centres) | 45.2 | 28 |
| shaft - shaft (surface) | 17.7 | 7 |
| shaft - camera pole | 106.8 | 7 |
| shaft - camera | 17.2 | 7 |
| instrument housing, nearest (right housing-camera) | 49.8 | 7 |
| shaft - obstacle (pencil) | 18.8 | 7 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 120.3 | 121.2 |
| camera | 197.2 | 196.5 |
| plate | 25.6 | 22.8 |
| depth limit | 15.6 | 12.8 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 8:
  - t = 9.7 s, right: NOMINAL -> BACKUP_HOLD (shafts (shaft-camera))
  - t = 10.22 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 10.24 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 9.7 s, left: NOMINAL -> BACKUP_HOLD (shafts (shaft-camera))
  - t = 10.22 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 10.24 s, left: RECOVERY -> NOMINAL (new operator command)
  - t = 50.5 s, left: NOMINAL -> DEGRADED (residual)
  - t = 50.6 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 3:
  - right: shafts: first at t = 9.7 s, 1 ticks
  - left: shafts: first at t = 9.7 s, 1 ticks
  - left: residual: first at t = 50.5 s, 5 ticks
- SCOTS filter changed 0.1 % of the nominal commands.
- ServoJ commands streamed: 7075; late control ticks: 0.
- Controller replies read: {'right': 3795, 'left': 3280}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
