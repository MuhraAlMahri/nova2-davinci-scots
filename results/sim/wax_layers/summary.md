# Simulation: task wax_layers (2026-12-23 21:37)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right synthesized (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way when stuck or a conflict is predicted; certified by plan.check)).
- **Task time: 402.96 s** (both tips settled within 2.2 mm of the plan's end); plan 401.7 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.7 mm, left 1.3 mm (to the task goal: right 0.7 / left 1.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 14.0 mm, left 12.0 mm.

- Shaft offset sideways at the pivot (rcm): right 1.813 mm, left 1.823 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 401.7 s, both arms moving 319.8 s; right of way held: knife (right) 11.6 s, nozzle (left) 3.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2743470 of 3093048 cells certified; numpy, pFaces = numpy: None): 1956357 pairs certified, 144712 refused.

- plan t 49.8 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 49.9 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 50.9 s: knife (right) at its goal, roles released
- plan t 85.3 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 85.4 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 86.4 s: knife (right) at its goal, roles released
- plan t 119.3 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 119.4 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 121.7 s: knife (right) at its goal, roles released
- plan t 178.1 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 178.2 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 179.1 s: knife (right) at its goal, roles released
- plan t 212.7 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 212.8 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 213.7 s: knife (right) at its goal, roles released
- plan t 246.3 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 246.4 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 248.5 s: knife (right) at its goal, roles released
- plan t 279.4 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 279.5 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 279.7 s: knife (right) at its goal, roles released
- plan t 307.5 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 307.6 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 308.5 s: knife (right) at its goal, roles released
- plan t 321.2 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 321.3 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 324.2 s: nozzle (left) at its goal, roles released
- plan t 344.6 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 344.7 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 345.7 s: knife (right) at its goal, roles released
- plan t 380.1 s: right of way to the **knife (right)** (stuck: closest to its goal)
- plan t 380.2 s: nozzle (left) makes way toward [420, 100, 125] (back where it waits)
- plan t 380.5 s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 27.6 | 20 |
| tip - tip (centres) | 40.6 | 28 |
| shaft - shaft (surface) | 27.6 | 7 |
| shaft - camera pole | 75.3 | 10 |
| shaft - camera | 30.7 | 10 |
| instrument housing, nearest (right housing-camera) | 26.2 | 10 |
| shaft - obstacle (pencil) | 43.5 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 129.6 | 171.0 |
| camera | 223.4 | 259.6 |
| plate | 47.5 | 48.6 |
| wax stand | 23.5 | 24.6 |
| depth limit | 37.5 | 38.6 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 16:
  - t = 13.16 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 13.24 s, right: DEGRADED -> NOMINAL (clear)
  - t = 13.5 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 15.58 s, right: DEGRADED -> NOMINAL (clear)
  - t = 15.72 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 15.94 s, right: DEGRADED -> NOMINAL (clear)
  - t = 146.96 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 147.18 s, right: DEGRADED -> NOMINAL (clear)
  - t = 147.44 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 147.96 s, right: DEGRADED -> NOMINAL (clear)
  - t = 148.96 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 149.0 s, right: DEGRADED -> NOMINAL (clear)
  - t = 149.66 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 149.96 s, right: DEGRADED -> NOMINAL (clear)
  - t = 274.0 s, right: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 274.02 s, right: DEGRADED -> NOMINAL (clear)
- Monitor failures: 1:
  - right: schedule: first at t = 13.16 s, 174 ticks
- SCOTS filter changed 11.2 % of the nominal commands.
- ServoJ commands streamed: 40638; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
