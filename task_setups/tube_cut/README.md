# Task setup: tube_cut

A soft 8 mm tube lies front to back on the top of a clear silicone block (the rope_cut block, without its rope), half
of it sticking out. The knife dissects it free with two cuts, one along each side. **The gripper holds the tube down
whenever the knife cuts:** at its backup point near the far end while the knife cuts near the start, then at
the tube's start. Once both cuts are done, the gripper pulls the tube up. Each shaft pivots about its port (the rcm setup's
specification, |l| <= 5 mm). Every size and both pivot points are PLACEHOLDERS.

## Target points (world mm)

| Arm | Point | Where | What |
|---|---|---|---|
| Knife | cut A | (286, 46, 76) -> (286, 152, 76) | along the tube's -x side, 2 mm under it, front to back |
| Knife | cut B | (302, 46, 76) -> (302, 152, 76) | along its +x side, front to back |
| Gripper | backup | (294, 148, 85) | near the far end: jaws close while the knife cuts near the start, then open |
| Gripper | target 1, start | (294, 50, 85) | the tube's start: jaws close for the rest of the cut |
| Gripper | target 2 | (294, 130, 155) | up 70 mm and 80 mm back: the freed tube pulled up, held there |

Nothing else (2026-12-22: the two side corners of each gripper move are gone, `grasp.hop.corners: false`). Between
target points each tool goes SCOTS's way; between the cuts the knife's way is the planner's too. The gripper's way
past the knife standing in its cut is the planner's cost-to-go field around the knife (`coop.py`):

- the field keeps the clearance the pair check needs (the planner's own tool gap at full speed: 20 + 3.2 delay +
  4.5 braking ≈ 27.7 mm of tool surface, plus half a cell), not the 20 mm alone: with 20 mm its way ran 22.8 mm from the knife and every
  step was refused;
- pairs of moves are ranked by that field, not the straight distance (else standing still ranked first);
- while the field routes an arm its moves come from its safety controller (the reach controller's all head for the
  target, none around the other arm);
- a point is valued by the best of the cells around it (from rest, 1 mm steps inside a 5 mm cell looked worse than
  standing); the last millimetres to a target closer to the knife than the field's clearance go straight.

## Order

The planner's supported-stroke rules (coop.TargetPoint `stroke` / `hold` / `leave`, set by routes.tube_cut_routes):

- The knife moves along a cut only while the gripper holds the tube (jaws closed at the backup point or at the start).
  Otherwise it stands where it is. To a cut's start it may go any time.
- The gripper leaves the backup point as late as it can: once the knife's next step would bring it within the
  planner's tool gap at full speed of the gripper (20 + 3.2 + braking from 30 mm/s ≈ 27.7 mm), the start being
  that clear of the rest of the cut.
- The gripper leaves the start once the knife has finished the cut. The knife waits at the cut's end until the
  gripper has let go of the start, then goes to its next cut while the gripper goes to the backup point.

So, for each cut:
1. The gripper holds the backup point; the knife cuts from the front.
2. SCOTS stops the knife in the cut (y 101 in cut A, y 91 in cut B in the run below); the gripper moves to the start.
3. The gripper holds the start; the knife finishes the cut.

Then the gripper, holding the start, pulls the free tube up to target 2. SCOTS (the per-arm safety and reach
controllers and the relative controller of both arms, tools >= 20 mm apart) certifies and chooses each pair of moves.
Every move at 30 mm/s.

## Why this layout

- **Front to back.** Both arm bases are behind the table, and the 571 mm instrument's housing must stay within the
  arm's reach, so both shafts lean back toward their own arms (the knife's to -x, the gripper's to +x). With the tube
  along x the knife could not pass the gripper (the shafts cross). Along y it can be >= ~30 mm behind the gripper or
  ~45 mm in front of it: hence the backup point ~100 mm from the start.
- **At x 294.** Both arms are certified over y ~46 - 155 here (knife at the cut's height). Further to -x the knife's
  housing comes too close to the camera along cut A.
- Each point was moved off an edge of the certified cells where the planner stalled (see the comments in
  params_tube_cut.yaml).

## Run

```bash
python scripts/run_sim.py --setup task_setups/tube_cut/params_tube_cut.yaml --task tube_cut --robot sim --backend pfaces --no-viewer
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
