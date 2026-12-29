# Task setup: tube_cut

A soft 8 mm tube lies front to back on the top of a clear silicone block (the rope_cut block, without its rope), half
of it sticking out; **its start hangs free off the block's front** (its first 27 mm). The gripper grips that free end,
lifts it 15 mm and **holds it there while the knife makes both cuts under it**, one along each side of the tube, both
front to back. The two tools never swap places (user 2026-12-29: they work together in the tight space). Then the knife
goes back to its start and the gripper pulls the freed tube up. Each shaft pivots about its port (the rcm setup's
specification, |l| <= 5 mm). Every size and both pivot points are PLACEHOLDERS.

## Target points (world mm)

| Arm | Point | Where | What |
|---|---|---|---|
| Gripper | target 1, start | (294, 50, 85) | the tube's free start: jaws close |
| Gripper | lifted hold | (294, 50, 100) | straight up 15 mm (`grasp.lift_hold`): it holds the tube there during both cuts |
| Knife | cut A | (286, 77, 76) -> (286, 152, 76) | along the tube's -x side, 2 mm under it, front to back |
| Knife | cut B | (302, 77, 76) -> (302, 152, 76) | along its +x side, front to back |
| Knife | its start | (250, 115, 115) | back there after the last cut |
| Gripper | target 2 | (294, 130, 155) | up and back: the freed tube pulled up, held there |

Between target points each tool goes SCOTS's way.

## Order

- The knife waits at its start until the gripper has gripped and lifted the tube's free end (standing at cut A's start
  it left the gripper's way down 2.9 mm).
- The knife moves along a cut only while the gripper holds the tube (coop.TargetPoint `stroke` / `hold`).
- The gripper lets go of its hold once the knife has finished the last cut, and pulls the tube up; the knife goes back
  to its start (at its last cut's end its shaft lay across the gripper's pull up).

## Why the tube's start hangs free

Held down at its start on the block, the gripper sits between the two cut lines: cut A passes it at 2.6 mm and cut B
runs through it (-3.6 mm; the gripper's shaft leans up toward +x over cut B's line, the knife's toward -x), whatever the
tools' limit. Lifted, its shaft is out of the knife's way, but a tube stuck to the silicone cannot be lifted before it
is cut, so its start sticks out past the block's front. (Until 2026-12-29 the gripper held the tube down at a backup
point near the back end while the knife cut near the start, then went around the knife to the start: the two swapped
places for every cut.)

## Why this layout

- **Front to back.** Both arm bases are behind the table, and the 571 mm instrument's housing must stay within the
  arm's reach, so both shafts lean back toward their own arms (the knife's to -x, the gripper's to +x). With the tube
  along x the shafts would cross.
- **At x 294, block front at y 75.** Both arms are certified over y ~44 - 155 here (the tips' workspace starts at
  y 41.6): the free end lies at y 48 - 75. Further to -x the knife's housing comes too close to the camera along cut A.
- Each point was moved off an edge of the certified cells where the planner stalled (see the comments in
  params_tube_cut.yaml).

## Run

```bash
python scripts/run_sim.py --setup scratch_rcm/joint/params_tube_cut_joint.yaml --task tube_cut --robot fake --online --no-viewer
python -m pytest tests/test_tube_cut.py
```

## Clearances the planner keeps by itself (2026-12-22)

SCOTS keeps every distance on its own; the runtime monitors are only the backup (user, 2026-12-22). The planner
(`coop.py`) does not call the monitors. On top of each limit (10 mm to the camera, pole, plate and obstacles, 7 to
the other tool's shaft or housing, 20 between the tools) it keeps, from the robot model:

- the command delay, 2 · w_max · tau = 3.2 mm, and the braking distance at the planned speed, v² / 2 b_decel (4.5 mm
  at 30 mm/s): `coop.stop_clear`;
- the arm's drift off its planned path, w_max / gain = 8 / 2 = 4 mm, from the camera, pole, plate and obstacles
  (`coop.drift_obstacles`, on; the shared geometry and physics are in `clearance.py`).

So the knife's housing passes the camera at ≥ 17.2 mm standing and ≥ 21.7 mm at 30 mm/s (the limit stays 10).
Twice the drift between the two tools (`coop.drift_tools`) is off: with 8 mm more between them the gripper finds
no way past the knife (stuck at plan t 27.9 s, nothing streamed).

## Results with the plan at 7.5 mm/s (2026-12-24, simulation)

The plan runs at 7.5 mm/s per axis, 8 in 3D (`coop_defaults.u_max`, `speed_3d_max`), under the 10 mm/s hardware cap, so
playback has room to catch up when an arm drifts behind. SCOTS inputs on a 2.5 mm/s grid (`grid.eta_u 2.5`: 729 per arm).
An arm uses up to the 10 mm/s cap only where SCOTS certifies nothing slower (escape moves next to the edge of the relative
controller's winning set). The planner's stopping room is kept for 10 mm/s, the fastest a tip can run.

- Plan 111.5 s, 0 of 2,230 sub-steps uncertified; tips ≥ 26.3 mm, shafts ≥ 14.0 mm, keep-outs ≥ 9.6 mm.
- Run 110.2 s. The gripper used the 10 mm/s cap for 1.2 s of 115 s (its escape past the knife); the knife stayed
  under 8 mm/s. One 0.24 s schedule lag (DEGRADED) at 31 s, right at that escape (was ~1 s at 10 mm/s).
- The straight ranking stalls next to the knife (as at 10 mm/s); the cost-to-go field ranking finishes.

## Results at 10 mm/s (2026-12-23, simulation)

All tip speeds at most 10 mm/s (was 30), SCOTS inputs on a 5 mm/s grid, `model.w_max` 4 mm/s, reach controllers off (see `task_setups/README.md`, "Speed: 10 mm/s max"). The planner's own room shrinks with the speed: delay spread 1.6 mm (was 3.2), braking 0.5 mm at 10 mm/s (was 4.5 at 30), drift room 2 mm (was 4).

- Plan 99.5 s (40.4 s at 30 mm/s), 0 of 1,990 sub-steps uncertified; tips ≥ 24.7 mm, shafts ≥ 16.2 mm.
- Run 98.4 s. Instruments ≥ 26.4 mm apart (limit 20), housing to camera ≥ 18.5 mm (limit 10). No safety stop; the
  gripper fell 12.4 mm behind its schedule for ~1 s (DEGRADED, slowed): the plan runs at the cap, no speed to catch up.
- The gripper leaves its backup point once SCOTS stops the knife (`CoopPlanner.knife_blocked`) or before it would lose
  its last escape move under the cap (`can_escape`); before, at 10 mm/s, it waited for a gap SCOTS never allowed.

## Results at 30 mm/s (2026-12-22, simulation, no corners, the planner's own clearances)

- Plan 40.4 s, 0 of 808 sub-steps uncertified; no right-of-way election (the straight ranking stalls at cut A, the
  field ranking finishes). Tips ≥ 28.1 mm.
- Run 39.1 s. **No monitor failures.** Instruments ≥ 28.1 mm apart (20), shafts ≥ 27.8 (7), the knife's housing ≥
  19.7 from the camera (10).
- The knife cuts along the tube only while the gripper holds it.
- The video draws the tube (nova2scots/tube_anim.py): flat on the block until both cuts have passed it, then lifted
  with the gripper. A scripted picture, not physics: the silicone, the tube and the cuts are not simulated.

Before the planner kept its own clearances (same points): plan 37.1 s, run 38.1 s, four one-tick holds (t 17.4–19.7
s, `shafts (right housing-camera)`). The knife's way to cut B swings out toward the camera; the plan kept only the
limit + a fixed 4.5 mm there, not the braking at 30 mm/s nor the sim's ~2 mm drift toward the camera.
Before that (with the corners at x 339, z 90): plan 43.7 s, run 42.0 s, no holds.

## Limits

- The tube is not a keep-out: the cuts are 8 mm from its axis (4 mm from its side), and nothing certifies that the
  blade stays off it (as with the rope in rope_cut).
- The knife is a point: its blade width and orientation are not modelled in this setup.
- The tight spots are 26-29 mm apart, tools.threshold 20: a different port or block position needs the clearances
  rechecked.
