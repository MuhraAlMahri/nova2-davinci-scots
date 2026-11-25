# Simulation: task swap_coop (2026-11-25 12:08)

- Robot: fake Nova 2 controllers (dry run, real-time ServoJ stream); nothing was sent to a real arm.
- Controllers: right cache (pfaces); left cache (pfaces); plan: cache (coop (joint action pairs, elected right of way; certified by plan.check)).
- **Task time: 47.38 s** (both tips settled within 4.3 mm of the plan's end); plan 11.7 s, run x4.16 slower under the 10 mm/s hardware tip-speed cap.
- Final error to the plan end: right 1.4 mm, left 1.2 mm (to the task goal: right 1.4 / left 1.2 mm; the plan ends inside the 10 mm goal box).
- Max deviation from the schedule: right 2.0 mm, left 1.8 mm.

## Collaboration (mode coop: joint action pairs, right of way elected)

- Plan 11.7 s, both arms moving 9.6 s; right of way held: knife (right) 5.1 s, gripper (left) 5.1 s.

- plan t 0.3 s: right of way to the **knife (right)** (closest to its goal; to goal: knife 84.3 mm, gripper 105.6 mm)
- plan t 0.3 s: gripper (left) makes way toward [349, 334, 60]
- plan t 4.3 s: gripper (left) makes way toward [389, 334, 60]
- plan t 5.4 s: knife (right) at its goal, roles released
- plan t 5.6 s: right of way to the **gripper (left)** (closest to its goal; to goal: knife 0.0 mm, gripper 140.6 mm)
- plan t 5.6 s: knife (right) makes way toward [355, 365, 140]
- plan t 7.6 s: knife (right) makes way toward [315, 365, 140]
- plan t 10.7 s: gripper (left) at its goal, roles released

## Clearances (minimum over the run)

| between | min (mm) | threshold (mm) |
|---|---|---|
| tip - tip | 68.6 | 46 |
| shaft - shaft (surface) | 36.7 | 20 |
| shaft - camera pole | 73.7 | 20 |
| shaft - camera | 86.1 | 20 |

Tip to each keep-out (real geometry; SCOTS keeps the tip out of the INFLATED boxes):

| keep-out | right (knife) tip | left (gripper) tip |
|---|---|---|
| camera pole | 77.7 | 103.0 |
| camera | 281.3 | 281.8 |
| depth limit | 130.0 | 50.3 |

## Monitor and supervisor events

- Modes seen: NOMINAL.
- Supervisor transitions: 0
- Monitor failures: 0
- SCOTS filter changed 0.0 % of the nominal commands.
- ServoJ commands streamed: 5166; late control ticks: 0.
- Controller replies read: {'right': 2583, 'left': 2583}; rejected commands: {'right': 0, 'left': 0}.

Files: `video.mp4`, `clearances.png`, `summary.json`, `servoj_commands.txt`.
