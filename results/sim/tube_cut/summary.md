# Simulation: task tube_cut (2026-12-24 02:10)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way when stuck or a conflict is predicted; certified by plan.check)).
- **Task time: 110.16 s** (both tips settled within 1.1 mm of the plan's end); plan 111.5 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.2 mm, left 0.4 mm (to the task goal: right 0.2 / left 0.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.6 mm, left 12.2 mm.

- Shaft offset sideways at the pivot (rcm): right 1.804 mm, left 1.818 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 111.5 s, both arms moving 22.4 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2730016 of 3093048 cells certified; numpy, pFaces = numpy: None): 408138 pairs certified, 2114 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 26.5 | 20 |
| tip - tip (centres) | 41.7 | 28 |
| shaft - shaft (surface) | 26.5 | 7 |
| shaft - camera pole | 107.5 | 10 |
| shaft - camera | 41.8 | 10 |
| instrument housing, nearest (right housing-camera) | 17.4 | 10 |
| shaft - obstacle (pencil) | 17.1 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 180.9 | 186.0 |
| camera | 273.7 | 230.2 |
| plate | 21.1 | 30.3 |
| depth limit | 10.1 | 19.3 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 2:
  - t = 31.06 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 31.3 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 1:
  - left: schedule: first at t = 31.06 s, 12 ticks
- SCOTS filter changed 9.2 % of the nominal commands.
- ServoJ commands streamed: 11454; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
