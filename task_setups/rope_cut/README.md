# Cut along the rope in silicone, with a remote centre of motion

The rope setup's box becomes a **solid clear silicone block** with the black rope embedded at mid-height. Both rope
ends point straight up out of the top. **Each arm has two target points, and nothing else** (2026-12-22): neither
waits for the other; how each gets to its targets and where it stands meanwhile is SCOTS's.

| | Target 1 | Target 2 |
|---|---|---|
| Gripper | The top of the rope's gripper-side end: it grasps it | Higher and toward the knife, above the rope's other end: it draws the rope up and back along the cut |
| Knife | Where the rope enters the silicone on the gripper's side, at the cut height | Along the rope to its other end |

Each shaft pivots about its port, as in the [rcm](../rcm/) setup (sideways offset at the pivot ≤ 5 mm).

The setup builds on the other two (`include: [../rcm/params_rcm.yaml, ../rope/params_rope.yaml]`) and changes only
what is listed below.

## Set-up

| Part | Model | Value |
|---|---|---|
| Silicone block | The rope box with `solid: true`: cut material like the sponge, **not** a keep-out | 49 × 35 mm, z 41 to 82 (the sponge's place and size) |
| Rope | Embedded at mid-height (z 61.5). Drawn only, not a keep-out | 3 mm thick; each end sticks out **50 mm** (top z 132; the rope setup has 30) |
| Depth limit | `task.sponge.d_max: 19`: z 63, the rope's top | SCOTS keeps every tip, with its error allowance, above the rope |
| Knife pivot | 100 mm back along its held shaft from its start | 227.5, 224.6, 243.8 |
| Gripper pivot | 100 mm back along its held shaft from the rope end at z 106 | 403.0, 134.3, 188.4 |

Every value is a **placeholder**: nothing was measured.

## Task `rope_cut`

| Arm | Start | Target 1 | Target 2 |
|---|---|---|---|
| Gripper | (348, 82, 140), jaws open | (348, 122, 130): the rope end's top, jaw tips 2 mm below it; jaws close (1 s) | (317, 122, 196): 66 mm up and 31 mm back along the cut, holds 1 s |
| Knife | (265, 176, 165) | (344, 122, 76): where the rope enters the silicone on the gripper's side | (321, 122, 76): straight along the rope to its other end |

Both set off at once: the knife for its target 1 while the gripper goes to grasp the rope. The knife goes on to its
target 2 as soon as it is at target 1. The gripper holds the rope at its target 1 and pulls (target 2) only once the
knife has reached its target 1, so the cut has started (2026-12-23, user; one order rule, no point added). 30 mm/s. (Before 2026-12-22 the knife
waited at its start until the gripper held the rope, and the two met at target 1.)

The targets are 4 mm in from each upright rope end (the rope's radius plus one 2.5 mm cell). Each arm's moves come
from its pFaces reach controller toward its target point, where one offers a move within the leg's speed, and
otherwise from its safety controller. The gripper's second leg is not a fixed line: SCOTS chooses the moves toward the
target.

## Why these values

- **Rope ends 50 mm out, gripper at z 130.** With the 30 mm ends of the rope setup the gripper would hold at z 110.
  Over target 1 the instruments are then 18.6 mm apart, below the 20 mm threshold. The
  gap grows about 0.7 mm for every mm higher the gripper holds. At z 130 it is 32.1 mm.
- **Cut height z 76.** The depth limit (z 63) plus the knife's depth inflation makes z 73.25 to 75.75 the lowest
  certified knife cell. In that cell every certified sideways move also goes 1 mm up or down: the disturbance bound
  in z. z 76 is the lowest height where a level cut along the whole rope is certified. That leaves **13 mm of
  silicone over the rope.**
- **Straight to target 1 at 10 mm/s (`cut.straight_in`, `cut.step: 1`).** With only the target, the reach controller
  came in diagonally past it, 1.9 mm from the upright end's axis. At the default 30 mm/s, the straight approach still
  came 2 mm past (the planner's acceleration limit), and the executed tip 3.6 mm past.

## Why the gripper's target 2 is where it is

- **Straight up by the rope's length (167 mm, z 297) does not fit.** It is above the SCOTS workspace (z ≤ 222) and
  above the gripper's pivot (z 188). The rope's far end leaves the silicone only with the gripper at z 247 or higher.
- z 196 above the rope's other end is the highest point toward the knife where the straight diagonal is certified and
  the instruments stay ≥ 31 mm apart over both legs.
- **The rope is not fully extracted:** the gripper draws about 73 mm of its 167 mm out.

## How both arms' moves are chosen

`coop: {pairs: scots, tip_buffer: 0.0}`. SCOTS chooses the two arms' moves together. A third SCOTS controller,
synthesized on pFaces, has as state the two tips' relative position d = knife tip − gripper tip, as input
v = u_knife − u_gripper, and as specification that the instruments stay at least 20 mm apart (the tool threshold). At
each step each arm offers up to 40 of its own certified moves (`coop.rel_candidates`). A pair is taken only if the
relative controller allows its v at the current d. Of those pairs, the one with the most progress toward both target
points is taken, if the shafts stay clear and the real tool gap holds. Right of way (the arm closest to its target
point goes first) is used only if nothing has moved for `coop.flip_after_s`; here it never was.

- **`tip_buffer: 0`** (default 24; it was 9 here). The relative controller adds the buffer to its 20 mm. At target 1
  the instruments are 30.9 mm apart. With a 9 or 5 mm buffer the knife could not get there (it stalled 49 and 27 mm
  short): every certified move toward it kept too little room for the next step.
- **`rcm.arms.<arm>.nominal`.** The relative controller models each tool as one fixed chain. For a pivoting tool the
  chain is the shaft line through its port with the tip at `nominal`: target 1 for the knife, the grasp point for the
  gripper (where the two come closest). There the model gives the real gap. Without it the chain was the tool's start
  orientation: it gave 27.2 mm at target 1 instead of 30.9, and the knife stalled 6 mm short.
- **`rel_candidates: 40`** (instead of the 8 best moves toward the target): the relative controller can refuse all of
  the best few while a slower or sideways move is certified.

The gripper's second leg is not a straight line (`grasp.lift_straight`, default false). The planner's moves are
certified inputs: multiples of 10 mm/s, under a 30 mm/s cap on the 3D tip speed. None of them keeps within 1 mm of a 66
up / 31 across line, so on a straight leg the gripper ran out of moves.

## Results with the plan at 7.5 mm/s (2026-12-24, simulation)

The plan runs at 7.5 mm/s per axis, 8 in 3D (`coop_defaults.u_max`, `speed_3d_max`), under the 10 mm/s hardware cap, so
playback has room to catch up when an arm drifts behind. SCOTS inputs on a 2.5 mm/s grid (`grid.eta_u 2.5`: 729 per arm).
An arm uses up to the 10 mm/s cap only where SCOTS certifies nothing slower (escape moves next to the edge of the relative
controller's winning set). The planner's stopping room is kept for 10 mm/s, the fastest a tip can run.

- Plan 28.5 s, 0 of 570 sub-steps uncertified; tips ≥ 30.8 mm, shafts ≥ 17.0 mm.
- Run 27.7 s. Only NOMINAL, 0 monitor failures. The gripper still pulls only after the knife reaches its first target.

## Results at 10 mm/s (2026-12-23, simulation)

All tip speeds at most 10 mm/s (was 30), SCOTS inputs on a 5 mm/s grid, `model.w_max` 4 mm/s, reach controllers off (see `task_setups/README.md`, "Speed: 10 mm/s max"). The planner's own room shrinks with the speed: delay spread 1.6 mm (was 3.2), braking 0.5 mm at 10 mm/s (was 4.5 at 30), drift room 2 mm (was 4).

- Plan 27.5 s (8.8 s at 30 mm/s), 0 of 550 sub-steps uncertified; tips ≥ 30.5 mm.
- Run 26.1 s, 0 monitor failures. Instruments ≥ 30.6 mm apart (limit 20).
- Order kept: the knife at its target 1 at t 16.6 s, the gripper starts pulling at 16.9 s.

## Results at 30 mm/s

To reproduce:

```
.venv/bin/python scripts/run_sim.py --setup task_setups/rope_cut/params_rope_cut.yaml --task rope_cut --robot sim --backend pfaces
```

- **Controllers:** knife 149,564 and gripper 112,536 certified cells. pFaces = numpy.
- **Plan check:** 6.6 s; 0 of 132 sub-steps uncertified; tips ≥ 34.4 mm apart, keep-outs ≥ 7 mm. Both arms moving
  4.4 s of it.
- **Relative controller** (2.5 mm cells; pair counts from the earlier run with the meetings): 2,880,419 of 3,093,048 cells certified; pFaces = numpy. 2,714 pairs
  certified and chosen from, 0 refused; no right of way elected.
- **Moves in the plan** (earlier run): 65 from the reach controllers, 113 from the safety controllers.
- **Run (2026-12-22):** 5.6 s, no monitor failures, NOMINAL only. Instruments ≥ 35.3 mm apart. With the planner's
  own clearances (stopping room + 4 mm drift room from the camera and obstacles): the same 6.6 s plan, run 6.3 s, no
  monitor failures. After the planner's 2026-12-23 changes (moves ranked by where the arm would stop): plan 7.1 s,
  run 5.5 s, no monitor failures. With the pull after the cut starts (2026-12-23): plan 8.8 s, run 7.2 s, no monitor
  failures; the knife at its target 1 at t 4.42 s, the gripper starts pulling at 4.54 s.
- **Pivot** (earlier run): largest sideways offset 1.79 mm (knife), 1.40 mm (gripper), against 5 mm.
- **Clearances** (earlier run): instruments ≥ 29.9 mm (threshold 20). Knife tip ≥ 13 mm above the depth limit.
- **Rope ends** (earlier run): the executed knife tip stayed ≥ 2.73 mm from either upright end's axis, so ≥ 1.2 mm from the rope.

## Limits

- **The rope is not a keep-out.** Nothing certifies that the knife stays off the upright rope ends: the 1.2 mm above
  is a simulation result, not a guarantee. A keep-out around each end, inflated by the tip-error allowance, would
  cover the whole cut.
- **The blade is a point.** Its width and the blade plane are not modelled; the cut is the tip's path.
- **13 mm of silicone stays over the rope.** Getting closer needs a smaller tip-error allowance at the depth limit
  (`errors.depth_touch`, after a touch check), not a lower `d_max`: the depth limit is what keeps the rope safe.
- **Nothing is simulated physically.** The silicone does not resist the cut, and the rope does not move when held or
  drawn out. With 13 mm of silicone left over it, a real rope could not be drawn out of the cut.
- **The gripper ends with its shaft almost level.** At target 2 its tip (z 196) is 8 mm above its pivot (z 188.4).
  The pivoting tool's reach only asks whether the arm can put the shaft through the pivot, so SCOTS certifies it; a
  real port in a body wall would not allow it. A higher placeholder pivot, or a lower target 2, avoids it.
