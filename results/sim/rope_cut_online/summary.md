# Simulation: task rope_cut (2026-12-24 22:10)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: online (joint SCOTS every 0.1 s).
- **Task time: 29.92 s** (both tips settled within 1.1 mm of the plan's end); plan 30.9 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.0 mm, left 0.4 mm (to the task goal: right 1.1 / left 1.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.2 mm, left 0.8 mm.

- Shaft offset sideways at the pivot (rcm): right 1.787 mm, left 1.637 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 30.9 s, both arms moving 10.0 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2759568 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 30.9 | 20 |
| tip - tip (centres) | 44.7 | 28 |
| shaft - shaft (surface) | 30.8 | 7 |
| shaft - camera pole | 142.7 | 10 |
| shaft - camera | 67.2 | 10 |
| instrument housing, nearest (right housing-camera) | 64.2 | 10 |
| shaft - obstacle (pencil) | 17.2 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 164.6 | 211.3 |
| camera | 204.8 | 198.8 |
| plate | 21.2 | 77.6 |
| depth limit | 10.2 | 66.6 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 1.3 % of the nominal commands.
- ServoJ commands streamed: 3392; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
