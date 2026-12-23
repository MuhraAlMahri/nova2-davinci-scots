# Simulation: task wax_layers (2026-12-24 02:49)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right synthesized (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way when stuck or a conflict is predicted; certified by plan.check)).
- **Task time: 481.72 s** (both tips settled within 1.1 mm of the plan's end); plan 479.9 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.5 mm, left 0.3 mm (to the task goal: right 0.5 / left 0.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 12.8 mm, left 12.3 mm.

- Shaft offset sideways at the pivot (rcm): right 1.867 mm, left 1.979 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 479.9 s, both arms moving 389.2 s; right of way held: knife (right) 12.7 s, nozzle (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2743470 of 3093048 cells certified; numpy, pFaces = numpy: None): 6210925 pairs certified, 7170733 refused.

- plan t 51.8 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 51.9 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 53.1 s: knife (right) at its goal, roles released
- plan t 95.7 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 95.8 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 97.2 s: knife (right) at its goal, roles released
- plan t 137.2 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 137.3 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 139.8 s: knife (right) at its goal, roles released
- plan t 174.1 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 174.2 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 174.7 s: knife (right) at its goal, roles released
- plan t 209.3 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 209.4 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 210.5 s: knife (right) at its goal, roles released
- plan t 251.6 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 251.7 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 252.7 s: knife (right) at its goal, roles released
- plan t 294.9 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 295.0 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 295.5 s: knife (right) at its goal, roles released
- plan t 328.9 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 329.0 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 329.4 s: knife (right) at its goal, roles released
- plan t 364.3 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 364.4 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 365.8 s: knife (right) at its goal, roles released
- plan t 409.0 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 409.1 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 410.3 s: knife (right) at its goal, roles released
- plan t 454.6 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 454.7 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 455.1 s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 27.3 | 20 |
| tip - tip (centres) | 42.0 | 28 |
| shaft - shaft (surface) | 27.2 | 7 |
| shaft - camera pole | 78.0 | 10 |
| shaft - camera | 35.2 | 10 |
| instrument housing, nearest (right housing-camera) | 27.1 | 10 |
| shaft - obstacle (pencil) | 41.9 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 132.0 | 170.4 |
| camera | 222.8 | 264.5 |
| plate | 45.9 | 47.9 |
| wax stand | 21.9 | 23.9 |
| depth limit | 35.9 | 37.9 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 15.64 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 16.0 s, right: DEGRADED -> NOMINAL (clear)
  - t = 144.78 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 145.0 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 2:
  - right: schedule: first at t = 15.64 s, 18 ticks
  - left: schedule: first at t = 144.78 s, 11 ticks
- SCOTS filter changed 16.5 % of the nominal commands.
- ServoJ commands streamed: 48334; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
