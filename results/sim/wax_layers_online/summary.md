# Simulation: task wax_layers (2027-01-01 23:19)

- Robot: simulated tip plants (dry run); nothing was sent to a real arm.
- Controllers: right cache (numpy); left cache (numpy); plan: online (joint SCOTS every 0.1 s).
- **Task time: 358.28 s** (both tips settled within 1.1 mm of the plan's end); plan 358.5 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.9 mm, left 0.1 mm (to the task goal: right 0.4 / left 0.6 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 1.1 mm, left 0.6 mm.

- Shaft offset sideways at the pivot (rcm): right 0.893 mm, left 0.952 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 358.5 s, both arms moving 355.5 s; right of way held: knife (right) 0.0 s, nozzle (left) 0.3 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 4.0 mm apart; 2.5 mm cells; 2893395 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.

- plan t 62.1 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 62.2 s: knife (right) makes way toward [264, 181, 140] (back where it waits)
- plan t 62.4 s: nozzle (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 6.3 | 4 |
| tip - tip (centres) | 19.3 | 12 |
| shaft - shaft (surface) | 8.3 | 4 |
| shaft - camera pole | 136.9 | 10 |
| shaft - camera | 73.0 | 10 |
| instrument housing, nearest (right housing-camera) | 38.9 | 10 |
| shaft - obstacle (pencil) | 41.2 | 10 |
| right arm's own parts (none close, at 0.0 s; >= 20 shown as 20) | 20.0 | 10 |
| left arm's own parts (Link2-Link5, at 11.5 s; >= 20 shown as 20) | 16.7 | 10 |
| right wrist point to the J1-J2 plane (shoulder singularity) | 215.3 | 50 |
| left wrist point to the J1-J2 plane (shoulder singularity) | 182.6 | 50 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 160.0 | 183.8 |
| camera | 227.5 | 265.6 |
| plate | 45.2 | 50.8 |
| wax stand | 21.2 | 27.0 |
| depth limit | 35.2 | 40.8 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 36152; late control ticks: 0.
- Controller replies read: -; rejected commands: -.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
