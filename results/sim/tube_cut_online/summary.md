# Simulation: task tube_cut (2026-12-27 21:46)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: online (joint SCOTS every 0.1 s).
- **Task time: 134.16 s** (both tips settled within 1.1 mm of the plan's end); plan 135.2 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.0 mm, left 0.1 mm (to the task goal: right 0.8 / left 0.4 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.2 mm, left 0.7 mm.

- Shaft offset sideways at the pivot (rcm): right 1.804 mm, left 1.755 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 135.2 s, both arms moving 28.5 s; right of way held: knife (right) 0.0 s, gripper (left) 9.5 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 15.0 mm apart; 2.5 mm cells; 2777209 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.

- plan t 58.1 s: right of way to the **gripper (left)** (stuck: closest to its goal)
- plan t 58.2 s: knife (right) makes way toward [250, 115, 115] (back where it waits)
- plan t 67.6 s: gripper (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 17.7 | 15 |
| tip - tip (centres) | 26.6 | 23 |
| shaft - shaft (surface) | 17.7 | 7 |
| shaft - camera pole | 105.3 | 10 |
| shaft - camera | 41.0 | 10 |
| instrument housing, nearest (right housing-camera) | 17.3 | 10 |
| shaft - obstacle (pencil) | 18.7 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 181.3 | 186.0 |
| camera | 273.2 | 230.5 |
| plate | 22.7 | 25.3 |
| depth limit | 11.7 | 14.3 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 13822; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
