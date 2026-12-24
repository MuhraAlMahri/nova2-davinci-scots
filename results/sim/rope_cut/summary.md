# Simulation: task rope_cut (2026-12-24 08:06)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way when stuck or a conflict is predicted; certified by plan.check)).
- **Task time: 28.5 s** (both tips settled within 1.1 mm of the plan's end); plan 29.8 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.4 mm, left 0.2 mm (to the task goal: right 0.5 / left 0.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 2.6 mm, left 2.1 mm.

- Shaft offset sideways at the pivot (rcm): right 1.787 mm, left 1.637 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 29.8 s, both arms moving 9.2 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2759568 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 30.9 | 20 |
| tip - tip (centres) | 44.0 | 28 |
| shaft - shaft (surface) | 30.9 | 7 |
| shaft - camera pole | 143.1 | 10 |
| shaft - camera | 69.8 | 10 |
| instrument housing, nearest (right housing-camera) | 63.9 | 10 |
| shaft - obstacle (pencil) | 18.2 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 165.1 | 210.8 |
| camera | 204.8 | 199.1 |
| plate | 22.2 | 77.3 |
| depth limit | 11.2 | 66.3 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 2.0 % of the nominal commands.
- ServoJ commands streamed: 3284; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
