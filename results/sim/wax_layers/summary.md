# Simulation: task wax_layers (2026-12-23 14:34)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way when stuck or a conflict is predicted; certified by plan.check)).
- **Task time: 135.5 s** (both tips settled within 4.3 mm of the plan's end); plan 135.5 s, run x1.0 slower under the 30 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.8 mm, left 1.2 mm (to the task goal: right 0.8 / left 1.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 11.1 mm, left 10.9 mm.

- Shaft offset sideways at the pivot (rcm): right 1.787 mm, left 1.735 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 135.5 s, both arms moving 104.7 s; right of way held: knife (right) 0.9 s, nozzle (left) 2.4 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2863491 of 3093048 cells certified; pfaces, pFaces = numpy: True): 106758 pairs certified, 3827 refused.

- plan t 19.7 s: right of way to the **nozzle (left)** (closest to its target; to target: knife 122.0 mm, gripper 1.0 mm)
- plan t 19.7 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 20.1 s: nozzle (left) at its goal, roles released
- plan t 30.5 s: right of way to the **nozzle (left)** (closest to its target; to target: knife 122.2 mm, gripper 1.0 mm)
- plan t 30.5 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 30.9 s: nozzle (left) at its goal, roles released
- plan t 49.3 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 49.4 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 49.6 s: knife (right) at its goal, roles released
- plan t 63.5 s: right of way to the **nozzle (left)** (closest to its target; to target: knife 122.2 mm, gripper 1.0 mm)
- plan t 63.5 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 63.9 s: nozzle (left) at its goal, roles released
- plan t 72.6 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 72.7 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 72.9 s: knife (right) at its goal, roles released
- plan t 77.3 s: right of way to the **nozzle (left)** (closest to its target; to target: knife 122.2 mm, gripper 1.0 mm)
- plan t 77.3 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 77.7 s: nozzle (left) at its goal, roles released
- plan t 96.0 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 96.1 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 96.3 s: knife (right) at its goal, roles released
- plan t 110.9 s: right of way to the **nozzle (left)** (closest to its target; to target: knife 120.5 mm, gripper 1.0 mm)
- plan t 110.9 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 111.3 s: nozzle (left) at its goal, roles released
- plan t 121.9 s: right of way to the **nozzle (left)** (closest to its target; to target: knife 120.6 mm, gripper 1.0 mm)
- plan t 121.9 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 122.3 s: nozzle (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 27.6 | 20 |
| tip - tip (centres) | 41.9 | 28 |
| shaft - shaft (surface) | 27.7 | 7 |
| shaft - camera pole | 77.8 | 10 |
| shaft - camera | 31.6 | 10 |
| instrument housing, nearest (right housing-camera) | 24.4 | 10 |
| shaft - obstacle (pencil) | 42.2 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 127.1 | 164.0 |
| camera | 210.7 | 259.4 |
| plate | 46.2 | 46.9 |
| wax stand | 22.2 | 22.9 |
| depth limit | 36.2 | 36.9 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, NOMINAL, RECOVERY.
- Supervisor transitions: 6:
  - t = 25.58 s, right: NOMINAL -> BACKUP_HOLD (tip_separation (closing 28 mm/s))
  - t = 26.1 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 26.12 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 25.58 s, left: NOMINAL -> BACKUP_HOLD (tip_separation (closing 28 mm/s))
  - t = 26.1 s, left: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 26.12 s, left: RECOVERY -> NOMINAL (new operator command)
- Monitor failures: 2:
  - right: tip_separation: first at t = 25.58 s, 1 ticks
  - left: tip_separation: first at t = 25.58 s, 1 ticks
- SCOTS filter changed 5.6 % of the nominal commands.
- ServoJ commands streamed: 13864; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
