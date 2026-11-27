# Simulation: task swap (2026-11-27 15:37)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 1 legs at 36 mm/s cap; plan: planned, demo 1 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 18.92 s** (both tips settled within 4.3 mm of the plan's end); plan 19.3 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.0 mm, left 1.3 mm (to the task goal: right 1.0 / left 1.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 5.2 mm, left 4.6 mm.

## Reach margin of the plan

- Highest lift that still passes every check: **+0 mm** (searched to +80 mm in 10 mm steps); this is what --first-run can use.
- Planned tips to the reach keep-outs (no singularity-safe IK there): knife 74.0 mm, gripper 17.5 mm.
- right: min |J3| 73.1 deg (limit 15), J5 24.8 deg from singular (limit 10), max condition number 24.1 (limit 60).
- left: min |J3| 47.1 deg (limit 15), J5 39.3 deg from singular (limit 10), max condition number 25.2 (limit 60).

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 19.3 s, both arms moving 15.9 s; right of way held: knife (right) 8.4 s, gripper (left) 7.5 s.

- plan t 0.0 s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 s: gripper (left) makes way toward [436, 159, 83]
- plan t 2.9 s: gripper (left) makes way toward [436, 99, 83]
- plan t 4.6 s: knife (right) at its goal, roles released
- plan t 4.6 s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 163.2 mm)
- plan t 4.6 s: knife (right) makes way toward [361, 175, 158]
- plan t 6.2 s: knife (right) makes way toward [301, 175, 158]
- plan t 9.2 s: knife (right) makes way toward [302, 175, 118]
- plan t 11.2 s: knife (right) makes way toward [302, 175, 159]
- plan t 12.1 s: gripper (left) at its goal, roles released
- plan t 12.2 s: right of way to the **knife (right)** (closest to its target; to target: knife 82.1 mm, gripper 0.0 mm)
- plan t 12.2 s: gripper (left) makes way toward [289, 89, 100]
- plan t 14.2 s: gripper (left) makes way toward [274, 74, 67]
- plan t 16.0 s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 76.6 | 46 |
| shaft - shaft (surface) | 44.1 | 20 |
| shaft - camera pole | 166.6 | 20 |
| shaft - camera | 56.6 | 20 |
| shaft - obstacle (pencil) | 37.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 266.4 | 284.7 |
| camera | 312.0 | 337.8 |
| plate | 70.6 | 41.1 |
| slider | 59.7 | 69.1 |
| depth limit | 107.6 | 61.2 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 2234; late control ticks: 0.
- Controller replies read: {'right': 1117, 'left': 1117}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `tracking.png`, `ticks.npz` (every 20 ms tick), `summary.json`, `servoj_commands.txt`.
