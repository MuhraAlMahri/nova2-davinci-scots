# Simulation: task rope_cut (2026-12-24 21:02)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: online (joint SCOTS every 0.1 s).
- **Task time: 33.96 s** (both tips settled within 1.1 mm of the plan's end); plan 34.3 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.3 mm, left 0.3 mm (to the task goal: right 0.6 / left 0.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 1.6 mm, left 1.6 mm.

- Shaft offset sideways at the pivot (rcm): right 1.787 mm, left 1.637 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 34.3 s, both arms moving 28.1 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2759568 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 30.9 | 20 |
| tip - tip (centres) | 44.0 | 28 |
| shaft - shaft (surface) | 30.8 | 7 |
| shaft - camera pole | 143.1 | 10 |
| shaft - camera | 68.2 | 10 |
| instrument housing, nearest (right housing-camera) | 63.1 | 10 |
| shaft - obstacle (pencil) | 18.0 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 164.4 | 210.9 |
| camera | 204.8 | 199.2 |
| plate | 22.0 | 77.4 |
| depth limit | 11.0 | 66.4 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 3732; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
