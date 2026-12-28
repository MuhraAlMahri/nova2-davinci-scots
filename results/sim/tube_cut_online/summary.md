# Simulation: task tube_cut (2026-12-28 17:38)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: online (joint SCOTS every 0.1 s).
- **Task time: 136.5 s** (both tips settled within 1.1 mm of the plan's end); plan 137.6 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.0 mm, left 0.0 mm (to the task goal: right 0.3 / left 0.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.4 mm, left 0.4 mm.

- Shaft offset sideways at the pivot (rcm): right 0.001 mm, left 0.002 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 137.6 s, both arms moving 32.7 s; right of way held: knife (right) 0.0 s, gripper (left) 13.4 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 15.0 mm apart; 2.5 mm cells; 2777209 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.

- plan t 57.6 s: right of way to the **gripper (left)** (stuck: closest to its goal)
- plan t 57.7 s: knife (right) makes way toward [250, 115, 115] (back where it waits)
- plan t 71.0 s: gripper (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 18.0 | 15 |
| tip - tip (centres) | 27.5 | 23 |
| shaft - shaft (surface) | 18.0 | 7 |
| shaft - camera pole | 105.9 | 10 |
| shaft - camera | 41.6 | 10 |
| instrument housing, nearest (right housing-camera) | 18.6 | 10 |
| shaft - obstacle (pencil) | 19.9 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 182.6 | 186.8 |
| camera | 273.7 | 231.0 |
| plate | 23.9 | 26.7 |
| depth limit | 12.9 | 15.7 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 13426; late control ticks: 318.
- Controller replies read: {'right': 6713, 'left': 6713}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
