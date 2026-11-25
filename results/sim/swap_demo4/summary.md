# Simulation: task swap (2026-11-25 13:35)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); demo 4 legs at 36 mm/s cap; plan: cache, demo 4 legs from the forward end, re-checked (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 66.6 s** (both tips settled within 4.3 mm of the plan's end); plan 67.0 s, run x1.0 slower under the 36 mm/s hardware tip-speed cap.
- Final error to the plan end: right 0.4 mm, left 0.9 mm (to the task goal: right 90.5 / left 114.1 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 4.8 mm, left 5.0 mm.

## Reach margin of the plan

- Highest lift that still passes every check: **+0 mm** (searched to +80 mm in 10 mm steps); this is what --first-run can use.
- Planned tips to the reach keep-outs (no singularity-safe IK there): knife 55.2 mm, gripper 21.5 mm.
- right: min |J3| 53.4 deg (limit 15), J5 32.0 deg from singular (limit 10), max condition number 22.7 (limit 60).
- left: min |J3| 46.4 deg (limit 15), J5 29.0 deg from singular (limit 10), max condition number 26.0 (limit 60).

## Collaboration (mode coop: joint action pairs, right of way elected; no fixed leader)

- Plan 21.3 s, both arms moving 16.1 s; right of way held: knife (right) 9.7 s, gripper (left) 6.5 s.

- plan t 0.0 s: right of way to the **knife (right)** (closest to its target; to target: knife 90.6 mm, gripper 114.0 mm)
- plan t 0.0 s: gripper (left) makes way toward [410, 355, 83]
- plan t 3.5 s: gripper (left) makes way toward [410, 355, 43]
- plan t 4.6 s: knife (right) at its goal, roles released
- plan t 5.6 s: right of way to the **gripper (left)** (closest to its target; to target: knife 0.0 mm, gripper 158.9 mm)
- plan t 5.6 s: knife (right) makes way toward [327, 353, 140]
- plan t 7.0 s: knife (right) makes way toward [248, 352, 140]
- plan t 11.0 s: knife (right) makes way toward [248, 352, 100]
- plan t 11.9 s: gripper (left) at its goal, roles released
- plan t 12.0 s: right of way to the **gripper (left)** (closest to its target; to target: knife 111.6 mm, gripper 1.0 mm)
- plan t 12.0 s: knife (right) makes way toward [248, 351, 162]
- plan t 12.2 s: gripper (left) at its goal, roles released
- plan t 12.5 s: right of way to the **knife (right)** (closest to its target; to target: knife 105.1 mm, gripper 0.0 mm)
- plan t 12.5 s: gripper (left) makes way toward [271, 231, 147]
- plan t 14.5 s: gripper (left) makes way toward [311, 231, 147]
- plan t 16.5 s: gripper (left) makes way toward [350, 231, 147]
- plan t 17.6 s: knife (right) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 69.0 | 46 |
| shaft - shaft (surface) | 42.6 | 20 |
| shaft - camera pole | 86.4 | 20 |
| shaft - camera | 107.7 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 88.5 | 92.3 |
| camera | 264.3 | 281.0 |
| depth limit | 110.8 | 49.9 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.1 % of the nominal commands.
- ServoJ commands streamed: 7002; late control ticks: 0.
- Controller replies read: {'right': 3501, 'left': 3501}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
