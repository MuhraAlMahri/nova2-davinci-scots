# Simulation: task tube_cut (2026-12-23 14:41)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way when stuck or a conflict is predicted; certified by plan.check)).
- **Task time: 39.12 s** (both tips settled within 4.3 mm of the plan's end); plan 40.4 s, run x1.0 slower under the 30 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.0 mm, left 2.1 mm (to the task goal: right 2.0 / left 2.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.7 mm, left 7.5 mm.

- Shaft offset sideways at the pivot (rcm): right 1.787 mm, left 1.637 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 40.4 s, both arms moving 6.7 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2849897 of 3093048 cells certified; pfaces, pFaces = numpy: True): 14147 pairs certified, 23 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 27.8 | 20 |
| tip - tip (centres) | 44.1 | 28 |
| shaft - shaft (surface) | 27.7 | 7 |
| shaft - camera pole | 107.5 | 10 |
| shaft - camera | 41.8 | 10 |
| instrument housing, nearest (right housing-camera) | 19.7 | 10 |
| shaft - obstacle (pencil) | 19.6 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 180.4 | 183.3 |
| camera | 273.7 | 227.7 |
| plate | 23.6 | 31.6 |
| depth limit | 12.6 | 20.6 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 6.3 % of the nominal commands.
- ServoJ commands streamed: 4342; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
