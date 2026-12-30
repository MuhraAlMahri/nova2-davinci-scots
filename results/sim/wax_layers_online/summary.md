# Simulation: task wax_layers (2026-12-31 00:16)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: online (joint SCOTS every 0.1 s).
- **Task time: 348.66 s** (both tips settled within 1.1 mm of the plan's end); plan 348.8 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.3 mm, left 0.0 mm (to the task goal: right 0.2 / left 0.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.3 mm, left 0.2 mm.

- Shaft offset sideways at the pivot (rcm): right 0.001 mm, left 0.002 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 348.8 s, both arms moving 334.2 s; right of way held: knife (right) 0.0 s, nozzle (left) 1.3 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 4.0 mm apart; 2.5 mm cells; 2886082 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.

- plan t 196.2 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 196.3 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 196.5 s: nozzle (left) at its goal, roles released
- plan t 280.0 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 280.1 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 280.6 s: nozzle (left) at its goal, roles released
- plan t 310.3 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 310.4 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 310.7 s: nozzle (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 8.8 | 4 |
| tip - tip (centres) | 20.6 | 12 |
| shaft - shaft (surface) | 10.9 | 4 |
| shaft - camera pole | 87.3 | 10 |
| shaft - camera | 39.1 | 10 |
| instrument housing, nearest (right housing-camera) | 26.7 | 10 |
| shaft - obstacle (pencil) | 42.7 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 134.6 | 165.9 |
| camera | 223.9 | 260.6 |
| plate | 46.7 | 51.2 |
| wax stand | 22.7 | 27.2 |
| depth limit | 36.7 | 41.2 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 35182; late control ticks: 0.
- Controller replies read: {'right': 17591, 'left': 17591}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
