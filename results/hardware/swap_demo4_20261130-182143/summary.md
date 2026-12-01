# Simulation: task swap (2026-11-30 18:24)

- Robot: THE REAL NOVA 2 ARMS (real-time ServoJ stream).
- Controllers: right cache (pfaces); left cache (pfaces); demo 4 legs at 40 mm/s cap; plan: cache, demo 4 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 37.64 s** (both tips settled within 4.3 mm of the plan's end); plan 38.0 s, run x1.0 slower under the 40 mm/s hardware tip-speed cap.
- Final error to the plan end: right 2.0 mm, left 2.2 mm (to the task goal: right 91.0 / left 116.3 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 6.3 mm, left 5.6 mm.

## Reach margin of the plan

- Highest lift that still passes every check: **+0 mm** (searched to +80 mm in 10 mm steps); this is what --first-run can use.
- Planned tips to the reach keep-outs (no singularity-safe IK there): knife 74.0 mm, gripper 17.0 mm.
- right: min |J3| 73.0 deg (limit 15), J5 24.8 deg from singular (limit 10), max condition number 24.1 (limit 60).
- left: min |J3| 46.8 deg (limit 15), J5 39.2 deg from singular (limit 10), max condition number 25.4 (limit 60).

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 13.3 s, both arms moving 8.5 s; right of way held: knife (right) 3.3 s, gripper (left) 5.3 s.

- plan t 0.0 s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 s: gripper (left) makes way toward [443, 111, 140]
- plan t 3.0 s: gripper (left) makes way toward [443, 112, 100]
- plan t 3.3 s: knife (right) at its goal, roles released
- plan t 3.7 s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 147.8 mm)
- plan t 3.7 s: knife (right) makes way toward [360, 179, 143]
- plan t 5.3 s: knife (right) makes way toward [319, 179, 143]
- plan t 6.7 s: knife (right) makes way toward [279, 179, 143]
- plan t 9.0 s: gripper (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| instruments, nearest surfaces | 41.8 | 20 |
| tip - tip (centres) | 50.7 | 28 |
| shaft - shaft (surface) | 41.8 | 20 |
| shaft - camera pole | 165.5 | 20 |
| shaft - camera | 56.2 | 20 |
| shaft - obstacle (pencil) | 79.4 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 260.4 | 283.2 |
| camera | 321.5 | 337.5 |
| plate | 96.0 | 93.8 |
| plate sponge | 83.4 | 95.9 |
| depth limit | 128.9 | 119.2 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.1 % of the nominal commands.
- ServoJ commands streamed: 9701; late control ticks: 0.
- Controller replies read: {'right': 5525, 'left': 4176}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
