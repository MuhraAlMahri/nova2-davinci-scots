# Simulation: task rope_cut (2026-12-23 01:46)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way only when stuck; certified by plan.check)).
- **Task time: 5.48 s** (both tips settled within 4.3 mm of the plan's end); plan 7.1 s, run x1.0 slower under the 30 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.2 mm, left 1.8 mm (to the task goal: right 1.5 / left 1.8 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 3.7 mm, left 3.2 mm.

- Shaft offset sideways at the pivot (rcm): right 1.48 mm, left 1.369 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way only when stuck)

- Plan 7.1 s, both arms moving 4.9 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2880419 of 3093048 cells certified; pfaces, pFaces = numpy: True): 3169 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 37.0 | 20 |
| tip - tip (centres) | 45.0 | 28 |
| shaft - shaft (surface) | 37.0 | 7 |
| shaft - camera pole | 143.4 | 10 |
| shaft - camera | 70.0 | 10 |
| instrument housing, nearest (right housing-camera) | 63.6 | 10 |
| shaft - obstacle (pencil) | 20.1 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 165.1 | 211.2 |
| camera | 204.8 | 199.7 |
| plate | 24.1 | 77.2 |
| depth limit | 13.1 | 66.2 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 10.3 % of the nominal commands.
- ServoJ commands streamed: 1014; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
