# Simulation: task rope_cut (2026-12-24 01:30)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right synthesized (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way when stuck or a conflict is predicted; certified by plan.check)).
- **Task time: 27.74 s** (both tips settled within 1.1 mm of the plan's end); plan 28.5 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.2 mm, left 0.4 mm (to the task goal: right 0.5 / left 0.5 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.4 mm, left 2.1 mm.

- Shaft offset sideways at the pivot (rcm): right 1.787 mm, left 1.637 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 28.5 s, both arms moving 8.5 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2759568 of 3093048 cells certified; numpy, pFaces = numpy: None): 149162 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 30.4 | 20 |
| tip - tip (centres) | 43.5 | 28 |
| shaft - shaft (surface) | 30.4 | 7 |
| shaft - camera pole | 143.4 | 10 |
| shaft - camera | 70.0 | 10 |
| instrument housing, nearest (right housing-camera) | 63.9 | 10 |
| shaft - obstacle (pencil) | 19.2 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 164.9 | 211.1 |
| camera | 204.8 | 199.1 |
| plate | 23.2 | 77.4 |
| depth limit | 12.2 | 66.4 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 10.4 % of the nominal commands.
- ServoJ commands streamed: 3154; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
