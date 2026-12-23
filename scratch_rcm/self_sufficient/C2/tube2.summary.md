# Simulation: task tube_cut (2026-12-22 21:54)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way only when stuck; certified by plan.check)).
- **Task time: 39.22 s** (both tips settled within 4.3 mm of the plan's end); plan 40.5 s, run x1.0 slower under the 30 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.6 mm, left 1.1 mm (to the task goal: right 1.6 / left 1.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.0 mm, left 5.7 mm.

- Shaft offset sideways at the pivot (rcm): right 1.787 mm, left 1.637 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way only when stuck)

- Plan 40.5 s, both arms moving 7.0 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2849897 of 3093048 cells certified; pfaces, pFaces = numpy: True): 14614 pairs certified, 12 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 27.3 | 20 |
| tip - tip (centres) | 43.1 | 28 |
| shaft - shaft (surface) | 27.2 | 7 |
| shaft - camera pole | 107.5 | 10 |
| shaft - camera | 41.8 | 10 |
| instrument housing, nearest (right housing-camera) | 19.5 | 10 |
| shaft - obstacle (pencil) | 19.9 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 180.4 | 184.1 |
| camera | 273.7 | 228.4 |
| plate | 23.9 | 30.6 |
| depth limit | 12.9 | 19.6 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 5.3 % of the nominal commands.
- ServoJ commands streamed: 4352; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
