# Simulation: task wax_layers (2026-12-26 14:59)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: online (joint SCOTS every 0.1 s).
- **Task time: 428.24 s** (both tips settled within 1.1 mm of the plan's end); plan 428.4 s, run x1.0 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.0 mm, left 0.5 mm (to the task goal: right 0.1 / left 0.5 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 0.4 mm, left 0.5 mm.

- Shaft offset sideways at the pivot (rcm): right 0.001 mm, left 0.002 mm at most (specification <= 5 mm).

## Collaboration (mode coop: SCOTS chooses both arms' moves together; right of way when stuck or a conflict is predicted)

- Plan 428.4 s, both arms moving 408.5 s; right of way held: knife (right) 0.0 s, nozzle (left) 31.3 s.
- Relative SCOTS controller (state: right tip - left tip; input: u_right - u_left; tools >= 20.0 mm apart; 2.5 mm cells; 2743470 of 3093048 cells certified; numpy, pFaces = numpy: None): 0 pairs certified, 0 refused.

- plan t 62.1 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 62.2 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 67.1 s: nozzle (left) at its goal, roles released
- plan t 101.9 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 102.0 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 107.3 s: nozzle (left) at its goal, roles released
- plan t 200.8 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 200.9 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 206.1 s: nozzle (left) at its goal, roles released
- plan t 240.4 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 240.5 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 245.3 s: nozzle (left) at its goal, roles released
- plan t 310.4 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 310.5 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 310.7 s: nozzle (left) at its goal, roles released
- plan t 341.4 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 341.5 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 346.6 s: nozzle (left) at its goal, roles released
- plan t 380.6 s: right of way to the **nozzle (left)** (stuck: closest to its goal)
- plan t 380.7 s: knife (right) makes way toward [300, 200, 140] (back where it waits)
- plan t 385.8 s: nozzle (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 22.6 | 20 |
| tip - tip (centres) | 32.1 | 28 |
| shaft - shaft (surface) | 22.9 | 7 |
| shaft - camera pole | 87.3 | 10 |
| shaft - camera | 39.1 | 10 |
| instrument housing, nearest (right housing-camera) | 27.3 | 10 |
| shaft - obstacle (pencil) | 42.7 | 10 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes; obstacles >= 10 mm, the depth limit > 0):

| keep-out | right (knife) tip | left (nozzle) tip |
|---|---|---|
| camera pole | 134.6 | 165.4 |
| camera | 224.0 | 261.3 |
| plate | 46.7 | 49.2 |
| wax stand | 22.7 | 25.2 |
| depth limit | 36.7 | 39.2 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 42116; late control ticks: 162.
- Controller replies read: {'right': 21058, 'left': 21058}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
