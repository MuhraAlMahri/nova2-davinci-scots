# Simulation: task rope_cut (2026-12-23 20:40)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right synthesized (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way when stuck or a conflict is predicted; certified by plan.check)).
- **Task time: 26.24 s** (both tips settled within 2.2 mm of the plan's end); plan 27.5 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.6 mm, left 0.3 mm (to the task goal: right 0.8 / left 0.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 2.7 mm, left 2.4 mm.

- Shaft offset sideways at the pivot (rcm): right 1.787 mm, left 1.637 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 27.5 s, both arms moving 7.4 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2759244 of 3093048 cells certified; pfaces, pFaces = numpy: True): 41049 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 30.4 | 20 |
| tip - tip (centres) | 41.5 | 28 |
| shaft - shaft (surface) | 30.4 | 7 |
| shaft - camera pole | 143.0 | 10 |
| shaft - camera | 70.0 | 10 |
| instrument housing, nearest (right housing-camera) | 63.7 | 10 |
| shaft - obstacle (pencil) | 19.7 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 165.1 | 210.4 |
| camera | 204.8 | 199.1 |
| plate | 23.7 | 77.6 |
| depth limit | 12.7 | 66.6 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 13.6 % of the nominal commands.
- ServoJ commands streamed: 3054; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
