# Simulation: task tube_cut (2026-12-28 15:42)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: online (joint SCOTS every 0.1 s).
- **Task time: 129.8 s** (both tips settled within 1.1 mm of the plan's end); plan 130.9 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.0 mm, left 0.0 mm (to the task goal: right 0.3 / left 0.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.3 mm, left 0.3 mm.

- Shaft offset sideways at the pivot (rcm): right 0.001 mm, left 0.002 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 130.9 s, both arms moving 25.0 s; right of way held: knife (right) 0.0 s, gripper (left) 9.6 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 15.0 mm apart; 2.5 mm cells; 2777209 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.

- plan t 54.2 s: right of way to the **gripper (left)** (stuck: closest to its goal)
- plan t 54.3 s: knife (right) makes way toward [250, 115, 115] (back where it waits)
- plan t 63.8 s: gripper (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 17.6 | 15 |
| tip - tip (centres) | 27.6 | 23 |
| shaft - shaft (surface) | 17.6 | 7 |
| shaft - camera pole | 106.3 | 10 |
| shaft - camera | 41.6 | 10 |
| instrument housing, nearest (right housing-camera) | 18.6 | 10 |
| shaft - obstacle (pencil) | 20.0 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 182.1 | 186.8 |
| camera | 273.5 | 231.2 |
| plate | 24.0 | 26.3 |
| depth limit | 13.0 | 15.3 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 13392; late control ticks: 0.
- Controller replies read: {'right': 6696, 'left': 6696}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
