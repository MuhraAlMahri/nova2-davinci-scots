# Simulation: task wax_layers (2026-12-24 08:22)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way when stuck or a conflict is predicted; certified by plan.check)).
- **Task time: 583.96 s** (both tips settled within 1.1 mm of the plan's end); plan 582.1 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.2 mm, left 0.6 mm (to the task goal: right 0.2 / left 0.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 12.4 mm, left 13.3 mm.

- Shaft offset sideways at the pivot (rcm): right 2.049 mm, left 1.823 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 582.1 s, both arms moving 509.5 s; right of way held: knife (right) 37.9 s, nozzle (left) 88.8 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2743470 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.

- plan t 55.5 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 55.6 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 55.8 s: knife (right) at its goal, roles released
- plan t 75.1 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 75.2 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 80.6 s: nozzle (left) at its goal, roles released
- plan t 102.0 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 102.1 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 102.2 s: knife (right) at its goal, roles released
- plan t 121.4 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 121.5 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 126.1 s: nozzle (left) at its goal, roles released
- plan t 146.7 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 146.8 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 147.0 s: knife (right) at its goal, roles released
- plan t 163.3 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 163.4 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 166.5 s: nozzle (left) at its goal, roles released
- plan t 179.9 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 180.0 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 197.9 s: right of way to the **knife (right)** (flip)
- plan t 198.0 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 215.9 s: knife (right) at its goal, roles released
- plan t 238.2 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 238.3 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 244.3 s: nozzle (left) at its goal, roles released
- plan t 263.6 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 263.7 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 263.9 s: knife (right) at its goal, roles released
- plan t 281.6 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 281.7 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 288.1 s: nozzle (left) at its goal, roles released
- plan t 309.6 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 309.7 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 309.9 s: knife (right) at its goal, roles released
- plan t 327.6 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 327.7 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 333.0 s: nozzle (left) at its goal, roles released
- plan t 354.3 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 354.4 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 354.6 s: knife (right) at its goal, roles released
- plan t 370.9 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 371.0 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 374.6 s: nozzle (left) at its goal, roles released
- plan t 383.5 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 383.6 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 401.8 s: right of way to the **knife (right)** (flip)
- plan t 401.9 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 419.2 s: knife (right) at its goal, roles released
- plan t 441.2 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 441.3 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 447.2 s: nozzle (left) at its goal, roles released
- plan t 466.6 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 466.7 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 466.8 s: knife (right) at its goal, roles released
- plan t 484.0 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 484.1 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 490.4 s: nozzle (left) at its goal, roles released
- plan t 512.1 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 512.2 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 512.4 s: knife (right) at its goal, roles released
- plan t 530.1 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 530.2 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 535.1 s: nozzle (left) at its goal, roles released
- plan t 555.6 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 555.7 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 555.9 s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 27.4 | 20 |
| tip - tip (centres) | 38.6 | 28 |
| shaft - shaft (surface) | 27.5 | 7 |
| shaft - camera pole | 74.2 | 10 |
| shaft - camera | 21.9 | 10 |
| instrument housing, nearest (right housing-camera) | 15.7 | 10 |
| shaft - obstacle (pencil) | 39.2 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 130.8 | 170.0 |
| camera | 222.8 | 249.7 |
| plate | 43.2 | 45.3 |
| wax stand | 19.2 | 25.5 |
| depth limit | 33.2 | 35.3 |

## Monitor and supervisor events

- Modes seen: BACKUP_HOLD, DEGRADED, NOMINAL, RECOVERY.
- Supervisor transitions: 15:
  - t = 390.7 s, right: NOMINAL -> BACKUP_HOLD (rcm_lateral (outside the certified offsets))
  - t = 391.22 s, right: BACKUP_HOLD -> RECOVERY (monitors clear)
  - t = 391.24 s, right: RECOVERY -> NOMINAL (new operator command)
  - t = 439.54 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 439.76 s, right: DEGRADED -> NOMINAL (clear)
  - t = 124.48 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 124.72 s, left: DEGRADED -> NOMINAL (clear)
  - t = 125.04 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 125.5 s, left: DEGRADED -> NOMINAL (clear)
  - t = 125.64 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 126.64 s, left: DEGRADED -> NOMINAL (clear)
  - t = 331.46 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 331.86 s, left: DEGRADED -> NOMINAL (clear)
  - t = 332.1 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 332.2 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 3:
  - right: rcm_lateral: first at t = 390.7 s, 1 ticks
  - right: schedule: first at t = 439.54 s, 11 ticks
  - left: schedule: first at t = 124.48 s, 110 ticks
- SCOTS filter changed 17.7 % of the nominal commands.
- ServoJ commands streamed: 58663; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
