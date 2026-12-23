# Simulation: task rope_cut (2026-12-22 20:24)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: planned (coop (pairs chosen by the relative SCOTS controller, right of way only when stuck; certified by plan.check)).
- **Task time: 6.34 s** (both tips settled within 4.3 mm of the plan's end); plan 6.6 s, run x1.0 slower under the 30 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.2 mm, left 1.7 mm (to the task goal: right 1.6 / left 1.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.4 mm, left 3.9 mm.

- Shaft offset sideways at the pivot (rcm): right 1.48 mm, left 1.369 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way only when stuck)

- Plan 6.6 s, both arms moving 4.4 s; right of way held: knife (right) 0.0 s, gripper (left) 0.0 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2880419 of 3093048 cells certified; pfaces, pFaces = numpy: True): 1871 pairs certified, 0 refused.


## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 35.3 | 20 |
| tip - tip (centres) | 43.4 | 28 |
| shaft - shaft (surface) | 35.4 | 7 |
| shaft - camera pole | 143.4 | 10 |
| shaft - camera | 70.0 | 10 |
| instrument housing, nearest (right housing-camera) | 63.5 | 10 |
| shaft - obstacle (pencil) | 20.1 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 165.1 | 211.1 |
| camera | 204.8 | 198.8 |
| plate | 24.1 | 77.5 |
| depth limit | 13.1 | 66.5 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 11.9 % of the nominal commands.
- ServoJ commands streamed: 964; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
