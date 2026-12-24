# Simulation: task tube_cut (2026-12-24 08:05)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way when stuck or a conflict is predicted; certified by plan.check)).
- **Task time: 118.94 s** (both tips settled within 1.1 mm of the plan's end); plan 119.6 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.2 mm, left 0.3 mm (to the task goal: right 0.2 / left 0.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 6.4 mm, left 13.9 mm.

- Shaft offset sideways at the pivot (rcm): right 1.804 mm, left 1.65 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 119.6 s, both arms moving 24.4 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2730016 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 26.3 | 20 |
| tip - tip (centres) | 39.2 | 28 |
| shaft - shaft (surface) | 26.2 | 7 |
| shaft - camera pole | 104.7 | 10 |
| shaft - camera | 41.3 | 10 |
| instrument housing, nearest (right housing-camera) | 15.9 | 10 |
| shaft - obstacle (pencil) | 17.0 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 181.1 | 186.2 |
| camera | 273.7 | 230.1 |
| plate | 21.0 | 21.3 |
| depth limit | 10.0 | 10.3 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 8:
  - t = 36.66 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 37.44 s, left: DEGRADED -> NOMINAL (clear)
  - t = 83.86 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 87.3 s, left: DEGRADED -> NOMINAL (clear)
  - t = 88.66 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 88.8 s, left: DEGRADED -> NOMINAL (clear)
  - t = 88.92 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 93.78 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 1:
  - left: schedule: first at t = 36.66 s, 461 ticks
- SCOTS filter changed 4.2 % of the nominal commands.
- ServoJ commands streamed: 12332; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
