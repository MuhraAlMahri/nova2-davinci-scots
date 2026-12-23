# Simulation: task tube_cut (2026-12-23 21:16)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way when stuck or a conflict is predicted; certified by plan.check)).
- **Task time: 98.38 s** (both tips settled within 2.2 mm of the plan's end); plan 99.5 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.7 mm, left 0.9 mm (to the task goal: right 0.7 / left 0.9 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.4 mm, left 12.4 mm.

- Shaft offset sideways at the pivot (rcm): right 1.787 mm, left 1.785 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 99.5 s, both arms moving 19.4 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2730016 of 3093048 cells certified; numpy, pFaces = numpy: None): 160131 pairs certified, 4399 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 26.4 | 20 |
| tip - tip (centres) | 35.8 | 28 |
| shaft - shaft (surface) | 26.3 | 7 |
| shaft - camera pole | 104.7 | 10 |
| shaft - camera | 41.8 | 10 |
| instrument housing, nearest (right housing-camera) | 18.5 | 10 |
| shaft - obstacle (pencil) | 19.4 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 181.5 | 186.2 |
| camera | 273.7 | 229.8 |
| plate | 23.4 | 32.2 |
| depth limit | 12.4 | 21.2 |

## Monitor and supervisor events

- Modes seen: DEGRADED, NOMINAL.
- Supervisor transitions: 4:
  - t = 24.14 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 24.3 s, left: DEGRADED -> NOMINAL (clear)
  - t = 24.96 s, left: NOMINAL -> DEGRADED (schedule (behind / off the plan))
  - t = 25.86 s, left: DEGRADED -> NOMINAL (clear)
- Monitor failures: 1:
  - left: schedule: first at t = 24.14 s, 53 ticks
- SCOTS filter changed 11.1 % of the nominal commands.
- ServoJ commands streamed: 10286; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
