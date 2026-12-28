# Simulation: task wax_layers (2026-12-28 15:36)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: online (joint SCOTS every 0.1 s).
- **Task time: 402.5 s** (both tips settled within 1.1 mm of the plan's end); plan 398.2 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.0 mm, left 0.5 mm (to the task goal: right 0.3 / left 0.7 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.4 mm, left 1.2 mm.

- Shaft offset sideways at the pivot (rcm): right 0.001 mm, left 0.002 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 398.2 s, both arms moving 372.4 s; right of way held: knife (right) 0.0 s, nozzle (left) 25.6 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 15.0 mm apart; 2.5 mm cells; 2788593 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.

- plan t 60.4 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 60.5 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 64.7 s: nozzle (left) at its goal, roles released
- plan t 96.7 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 96.8 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 100.7 s: nozzle (left) at its goal, roles released
- plan t 188.1 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 188.2 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 192.5 s: nozzle (left) at its goal, roles released
- plan t 224.6 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 224.7 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 228.5 s: nozzle (left) at its goal, roles released
- plan t 316.2 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 316.3 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 320.8 s: nozzle (left) at its goal, roles released
- plan t 352.9 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 353.0 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 357.3 s: nozzle (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 18.4 | 15 |
| tip - tip (centres) | 27.3 | 23 |
| shaft - shaft (surface) | 18.4 | 7 |
| shaft - camera pole | 86.8 | 10 |
| shaft - camera | 38.6 | 10 |
| instrument housing, nearest (right housing-camera) | 27.2 | 10 |
| shaft - obstacle (pencil) | 43.7 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 134.6 | 165.9 |
| camera | 224.0 | 262.0 |
| plate | 47.7 | 50.0 |
| wax stand | 23.7 | 26.0 |
| depth limit | 37.7 | 40.0 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 39088; late control ticks: 172.
- Controller replies read: {'right': 19544, 'left': 19544}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
