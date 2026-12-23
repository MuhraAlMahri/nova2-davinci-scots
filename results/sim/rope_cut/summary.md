# Simulation: task rope_cut (2026-12-23 14:41)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way when stuck or a conflict is predicted; certified by plan.check)).
- **Task time: 7.22 s** (both tips settled within 4.3 mm of the plan's end); plan 8.8 s, run x1.0 slower under the 30 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.7 mm, left 0.4 mm (to the task goal: right 1.9 / left 0.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 6.4 mm, left 3.6 mm.

- Shaft offset sideways at the pivot (rcm): right 1.48 mm, left 1.369 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 8.8 s, both arms moving 3.2 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2880419 of 3093048 cells certified; pfaces, pFaces = numpy: True): 2122 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 32.8 | 20 |
| tip - tip (centres) | 43.0 | 28 |
| shaft - shaft (surface) | 32.9 | 7 |
| shaft - camera pole | 143.4 | 10 |
| shaft - camera | 70.0 | 10 |
| instrument housing, nearest (right housing-camera) | 62.8 | 10 |
| shaft - obstacle (pencil) | 20.1 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 165.1 | 211.2 |
| camera | 204.8 | 199.6 |
| plate | 24.1 | 76.8 |
| depth limit | 13.1 | 65.8 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 8.0 % of the nominal commands.
- ServoJ commands streamed: 1184; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
