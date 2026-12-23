# wax_layers: knife and suction nozzle remove a wax cylinder layer by layer, working together

A wax cylinder (80 mm across, 20 mm tall) stands on a solid stand. Its top 3 layers of 2 mm are removed, top first.
Each layer is cut in four 20 mm strips along x (`task.wax.passes: 4`), the strip at −x first
(`task.wax.first_strip: "-x"`). The knife's 26.6 mm blade covers one strip per pass, with its heel (the base of the
blade, at its −x end) at the wax's rim on the first pass of a layer and further in on each pass after that.

- **The knife** draws its blade across the wax under one strip, toward +y (toward the robots), in one straight pass.
  The blade is held flat at one fixed orientation in the world (thin axis up, pointing +x, sharp edge facing +y).
  Past the far side the knife goes back to the next strip's front by the planner's way (`layers.knife_back:
  planner`, 2026-12-23: no way-back points): until the strip it cut is clean it waits where the planner puts it,
  clear of the nozzle's way back (see "The knife's way back" below).
- **The suction nozzle** (the left arm's gripper replaced by a straight nozzle) sweeps each strip right behind the
  blade (`layers.sweep: trail`), 2 mm over the loose layer's top, at the blade's speed (30 mm/s). Then it lifts out.

**No waiting points** (`layers.trail_rule`, user 2026-12-22: "leave it up to SCOTS to place the tools between target
points"). Each arm has only its target points (below), plus two rules from the task itself:
- **The nozzle cleans only what is cut:** it never gets ahead of the blade along the cut (`TargetPoint.trail`). Before
  the blade is in the wax, the nozzle is held back far enough for the knife to come in at full speed with the
  planner's own stopping room between them (20 + 3.2 delay + braking). While the knife slices, it follows the blade.
- **One piece at a time:** the knife goes on to its next strip once the nozzle has cleaned the one it just cut
  (`after clean_k`, at its own point off the far side). So a strip is cut only once the strip above it is clean.

Where each tool stands while the other works is the planner's (SCOTS): the relative controller keeps the tools at
least 20 mm apart, and the pairs it may choose also keep the planner's own stopping room (the command delay plus
the braking distance at the closing speed, from the robot model: `coop.stop_clear`; the planner does not call the
runtime monitors, which are only the backup). The drift room from the camera and obstacles (`coop.drift_obstacles`,
4 mm) is on; twice it between the tools (`coop.drift_tools`) is off: on, it ends the last tip-gap hold but the plan
takes 255.1 s (100 s more, 14 right-of-way flips), the nozzle trailing far behind. In the run below the nozzle stood ~40 mm in front of the
blade's start (y ~50) until the blade was in, then swept the strip 41–57 mm behind the blade's tip.

The bottom 14 mm of wax stays on the stand. The stand is a tip keep-out, and over it the knife has no certified step
below z 100 (see below).

The earlier 44 mm design (two strips along y, slices along x, the nozzle cleaning one strip while the knife cuts the
next: `sweep: across`, or `along` with barriers) is kept in `params_wax_layers_small.yaml` for comparison and its tests.
The hand-set waits of the 80 mm design before this one (`behind_mm`, `follow_mm`, `join_mm`) are still read by
`routes._wax_trail_routes` when `trail_rule` is off.

Files:
- `params_wax_layers.yaml`: the overlay (it includes `../rcm/params_rcm.yaml`)
- `params_wax_layers_small.yaml`: the earlier 44 mm design
- `tests/test_wax_layers.py`
- route: `routes.wax_layers_routes` (`_wax_trail_routes` for `sweep: trail`), `routes.wax_schedule` (the earlier design)
- geometry: `geometry.wax_layers`, `wax_strips`, `wax_strip_axis`, `wax_strip_outline`, `wax_base`, `wax_stand`
- the held blade: `rcm.Pivot` (`blade_R`, `straight_tip`, `wrist`) and `Arm.wrist`
- the video's wax animation: `nova2scots/wax_anim.py` (one piece per layer and strip, either strip axis)

## Run

```bash
python scripts/run_sim.py --setup task_setups/wax_layers/params_wax_layers.yaml --task wax_layers \
    --robot sim --backend pfaces --no-viewer
python -m pytest tests/test_wax_layers.py
```

## Held blade under the remote centre of motion

Both shafts pivot about their ports (sideways offset at the port |l| <= 5 mm, the rcm setup's specification). The
knife's flange turns with its shaft exactly as for a straight tool. Its instrument wrist (roll, pitch, yaw) then turns
the blade back to the held orientation `rcm.arms.right.blade` ({x4, z4}, world axes). So the shaft angle changes along
the cut and the blade's does not.

- The tip is off the shaft axis. `Pivot.ik` finds the wrist point w on the axis with tip = w + d z3 + e z4, by a
  fixed-point iteration (z4 is fixed, z3 comes from the wrist angles). It then solves the arm as for a straight tool.
- `Pivot.wrist(q)` gives the wrist angles for the joints q. `Arm.tip` / `Arm.shaft` use them, and so do the sim's
  wrist read-back and the wrist monitor.
- A tip whose wrist angles would leave `instrument.wrist_limits_deg` has no solution, so the reach sweep boxes it out
  and SCOTS never certifies it.
- The real tool-to-tool gap (`tools.gap_pairs`: the plan check, the pair choice, the runtime monitor) draws the knife
  as its blade (tip back along the held blade axis to the yaw joint) and then its shaft from there through the port.
- The relative SCOTS controller's fixed chain (`tools.bodies`) takes the knife at `blade.nominal` (the middle of a
  slice). The blade link is exact, since its orientation is held. The wrist link and the shaft turn a little with the
  shaft elsewhere.

## Who plans what

- **The route** (`routes._wax_trail_routes`, `trail_rule`): the target points below, their order, the order between
  the two arms (`clean_k`) and the trailing rule. No waiting point, no sync.
- **SCOTS (pFaces)** synthesizes three kinds of controller:
  - each arm's safety controller: the certified tip cells and the safe moves in each;
  - for each target point, a reach controller toward it;
  - the relative controller of both arms together: state d = knife tip − nozzle tip, input v = u_knife − u_nozzle,
    specification: the two instruments at least 20 mm apart (tool threshold 20, `tip_buffer` 0; robust to the 2.5 mm
    cells).
- **SCOTS chooses the two arms' moves together** (`coop.pairs: scots`). At each step each arm offers up to 40 of its
  own certified moves. A pair is taken only if the relative controller allows its v at the current d. Of those, the
  pair with the most progress of both arms toward their target points is taken, if the shafts stay clear, the real gap
  holds and the runtime's tip-gap monitor would stay quiet.
- **Right of way, only when stuck:** when neither arm has got closer to its target for `coop.flip_after_s` (3 s), the
  arm closest to its goal goes first and the other makes way. (Not needed in the run below.)
- `plan.check` certifies every sub-step.

## Target points (world mm; layer i with lower face z0 = 104, 102, 100)

Strip k (k = 0..3) spans x 290 + 20k to 310 + 20k. The knife's tip runs at x = 313 + 20k (the strip's middle plus half
the blade), so the blade covers x 286.4 + 20k to 313 + 20k.

- Knife, for each pass, only the slice's start and end (2026-12-22, `layers.wax_solid`; 2026-12-23 no way-back
  points): the start outside the wax's front (y 91, z0) and the end 6 mm past the far rim (y 183, `out`), straight
  along +y. It starts a slice once the piece before is clean (`after clean_j` on the slice's start). At the end,
  back to its start (300, 200, 140). The way down in front of the wax and up
  out past it is the planner's: the wax not yet cut is solid for it (`coop.Coop.wax_hit`: the whole blade keeps
  `solid_margin_knife` 2 mm from it, the nozzle's tip `solid_margin_nozzle` 1 mm; the knife's slice is the one way
  through; a piece counts as cut behind the blade's edge while it is sliced and wholly once the slice is done). Before
  (without `wax_solid`): two more points per piece, over the front (z 112) and up and on at 45° past the far rim.
- Nozzle, for each pass, only two target points (2026-12-22: no over and up points): the sweep's start (x = the
  strip's middle, 2.5 mm inside its front edge, z0 + 4, 2 mm over the loose layer) and its end, 2.5 mm inside the far
  edge (both ends 4.5 mm inside the rim, `edge_in`; mark `clean_k`). How it gets from one sweep's end to the next
  one's start is the planner's. At the end, back to its start (420, 100, 125).

## The knife's way back (2026-12-23, `knife_back: planner`)

Without the two way-back points per strip (up off the far side, back around the −x rim) the planner had deadlocked:
the knife went straight to its next slice's start and waited there for "clean", right where the nozzle has to come
back to the front of that strip, and the two met head-on. Now (`coop.py`):

- **No waiting spot: SCOTS and the right of way decide** (`coop.elect_on_conflict: true`, 2026-12-23). When the
  planner's certified moves cannot keep the limits (20 mm tool gap etc. + its stopping budget; no extra trigger
  distance, no straight-line look-ahead), not only once stuck, the arm closest to its goal goes first and the other
  makes way. (A first version also used the 15 mm trigger and the 1.5 s straight-line guess, whose fixed-direction
  shafts ignore the RCM pivot: false conflicts sent the nozzle 27 mm off its strip 2 and 3 sweeps, 116.5 s plan.) Before,
  the right of way came only after 3 s stuck: the knife and nozzle met head-on at strip 2 and jammed. (A first try,
  a waiting spot the planner computed, was taken out: the user's rule is SCOTS + the right of way.)
- **Each margin is judged on its own in the pair check:** a pair may not make one margin (shafts, tips, the tools'
  stopping budget) worse because another is already short. Before, the shafts closed from 14.7 to 4.9 mm that way.
- **Moves are ranked by where the arm would stop** (next position + its braking way at the acceleration limit), not
  by the next position: greedy on the next position the knife overshot its start and circled it ±2 mm.
- **The reach controller's moves give way to the safety controller's** when the filters leave none of them (all
  faster than the 30 mm/s 3D cap, or all into the uncut wax): the knife had no move at all 8 mm from its start.
- **The acceleration limit gives way** when every smooth move goes into the uncut wax.
- **Near a target the field sees as blocked** (within two cells), moves are ranked straight; the pair check decides.
- **No uncertified hold:** a ranking that would stand an arm where SCOTS does not certify standing (the knife in the
  far corner behind the wax) fails, so the next ranking (the cost-to-go fields, around the wax) is tried.

`knife_back: around` (the two points) is still available.

## Results with the plan at 7.5 mm/s (sim, 2026-12-24)

The plan runs at 7.5 mm/s per axis, 8 in 3D (`coop_defaults.u_max`, `speed_3d_max`), under the 10 mm/s hardware cap, so
playback has room to catch up when an arm drifts behind. SCOTS inputs on a 2.5 mm/s grid (`grid.eta_u 2.5`: 729 per arm).
An arm uses up to the 10 mm/s cap only where SCOTS certifies nothing slower (escape moves next to the edge of the relative
controller's winning set). The planner's stopping room is kept for 10 mm/s, the fastest a tip can run.

- Plan 479.9 s, 0 of 9,598 sub-steps uncertified, 0 steps in the uncut wax; tips ≥ 22.6 mm, shafts ≥ 22.7 mm.
- Run 481.7 s. Two short schedule lags (DEGRADED): knife 0.36 s at 15.6 s, nozzle 0.22 s at 144.8 s (was ~3.5 s).
- Every nozzle sweep stays within 1.3 mm of its strip line.

## Results at 10 mm/s (sim, 2026-12-23)

All tip speeds at most 10 mm/s (was 30), SCOTS inputs on a 5 mm/s grid, `model.w_max` 4 mm/s, reach controllers off (see `task_setups/README.md`, "Speed: 10 mm/s max"). The planner's own room shrinks with the speed: delay spread 1.6 mm (was 3.2), braking 0.5 mm at 10 mm/s (was 4.5 at 30), drift room 2 mm (was 4).

- Plan 401.7 s (135.5 s at 30 mm/s), 0 of 8,034 sub-steps uncertified, 0 steps of either tool in the uncut wax;
  tips ≥ 22.8 mm, shafts ≥ 22.8 mm. Every nozzle sweep straight (≤ 1.6 mm off its strip line).
- Run 403.0 s. Instruments ≥ 27.6 mm apart (limit 20), housing to camera ≥ 26.2 mm (limit 10); real tip to the wax
  stand ≥ 23.5 mm. No safety stop; the knife fell behind its schedule for ~3.5 s in all (DEGRADED, slowed).

## Results at 30 mm/s (sim, pFaces, 2026-12-23, `knife_back: planner`, `elect_on_conflict`)

- Plan 135.5 s (153.8 s with the way-back points), 0 of 2,710 sub-steps uncertified, 0 steps of either tool in the
  uncut wax; tips ≥ 26.8 mm, shafts ≥ 22.3 mm, keep-outs ≥ 10.0 mm. Right of way: knife 0.9 s, nozzle 2.4 s.
- Every nozzle sweep straight: ≤ 1.1 mm off its strip line (`scratch_rcm/self_sufficient/sweep_straight.py`).
- Run 135.5 s. Instruments ≥ 27.6 mm apart (limit 20). One tool-gap hold of one tick at t 25.6 s (both arms; the
  sim's drift between the tools, see `coop.drift_tools`).

### Before, with the planner's waiting spot (2026-12-23, replaced)

- Plan 129.1 s (153.8 s with the way-back points, same planner), 0 of 2,582 sub-steps uncertified, 0 steps of either
  tool in the uncut wax; tips ≥ 26.3 mm, shafts ≥ 22.3 mm, keep-outs ≥ 10.0 mm. Right of way held 0.3 s in all. Both
  arms moving 103.4 s.
- Run 129.6 s. Instruments ≥ 27.8 mm apart (limit 20), shafts ≥ 27.8, housing to camera ≥ 24.4 (limit 10).
  One tip-gap hold of one tick (t 70.0 s), then on: the planner keeps no drift room between the tools
  (`coop.drift_tools`). With 2 mm (`drift_tools: 2.0`) there is none, but the plan takes 162.9 s and the nozzle falls
  behind its plan twice (`schedule`, 22 and 67 ticks slowed): not used.

## Results before (sim, pFaces, 2026-12-22, `wax_solid`, `knife_back: around`)

- Plan 155.2 s, 0 of 3,104 sub-steps uncertified, 0 steps of either tool in the uncut wax; tips ≥ 25.8 mm, shafts
  ≥ 23.7 mm, keep-outs ≥ 11.4 mm. The relative controller certified 88,467 pairs, refused 4,544. Stuck twice in the
  last layer (plan t 111.9 s and 122.2 s; right of way to the nozzle, then the knife, two flips): right of way held
  13.8 s in all. Both arms moving 106.1 s.
- Run 156.1 s. Instruments ≥ 27.9 mm apart (limit 20), shafts ≥ 27.8, housing to camera ≥ 27.3 (limit 10).
  One tip-gap hold of one tick (t 8.3 s, closing at 49 mm/s), then on. (Re-run 2026-12-22 with the planner's own
  clearances: the same plan and run.)
- The knife's way in and out (scratch_rcm/wax_options/C_solid_wax_paths.png): down at y 91 in front of the wax,
  out of the slice steeply up just past y 183.

Earlier the same day, without `wax_solid` (the knife's over and up points): with the 2-point nozzle plan 150.1 s,
run 151.7 s, three short holds, stuck twice for 0.1 s.
Earlier the same day (nozzle with over and up points around each sweep): plan 146.2 s, run 147.2 s, two holds of
2 ticks, never stuck.

Before (2026-12-21: `behind_mm` 40, the nozzle waiting 40 mm behind the blade's start, the knife waiting over the
strip for it): 221 s, one tip-gap hold.

## Why the following is not complete

The nozzle can only sweep behind the blade where the wax is already cut, and right behind the blade SCOTS keeps the
tips ≥ ~35 mm apart (the tools 20 mm, plus both tips' position errors, the cells and the blade's and nozzle's widths). A strip's sweep runs along its chord inside the rim margin:
~68 mm on the two middle strips, ~38 mm on the outer ones. Behind a blade that is still in the wax that leaves ~25 mm
of following on a middle strip and almost none on an outer one: the 10–15 % of the slicing time the plan reaches. To
cover the whole cut, the wax would have to be several times wider than the tool gap, or the gap smaller.

Things tried that made it worse:
- **A faster nozzle at the 29 mm gap** (20–30 mm/s): it came up on the blade and could not stop in one step (inputs
  change by at most 10 mm/s per step), so no certified pair was left; both stopped. At 20 mm, 20 mm/s works.
- **The nozzle waiting in front of the strip** (to come in right behind the blade): it is still finishing the strip
  before at the far end when the knife starts the next one, and could only get to the front past the knife.
- **A side-to-side swing** (zigzag): with diagonal legs the reach controller's grid moves left the straight line and
  no candidate was left; with square-wave legs the nozzle fell behind the blade.
- **The nozzle in earlier** (`join_mm` 10 at 29 mm, 0 at 20 mm): stuck 11–24 times, never closer behind the blade.
- **The knife lifting straight up at the end of a slice**: the nozzle closed in under it and both froze; the 45° exit
  up and back fixed this.

## Choices made to get a certified plan

- **Draw cut toward +y, nozzle trailing at −y.** There the two shafts lean apart, to the knife's robot (base at
  x −160) and the nozzle's (base at x 818), so their bodies stay clear while the tips are close. A blade with its edge
  facing −x or −y needs wrist roll ~150°, the limit.
- **Knife port (240, 260, 240)** (`scratch_rcm/wide_port_scan.py`): of the 43 ports from which the draw cuts across all
  four strips and the way back over the wax pass the singularity, wrist and joint-continuity limits, one in the middle.
- **Nozzle port (480, 140, 280)**: one of the 90 that reach the whole wax, with a large gap to the knife while
  following (32.9 mm at 46 mm behind the blade). (480, 120, 280) had 34.6 mm, but its certified region ended at
  x ~360 over the wax's back right part.
- **Stand top z 86** (wax z 86–106). The stand grows upward by the knife's height error, 9.5 mm. With its top at 88
  the knife could not stand still at z 100, the lowest slice (4 and 31 uncertified sub-steps); at 86 it can.
- **Wax centre (330, 136.6)**, 80 mm across, on a 92 × 92 mm stand: 15 mm toward the robots from the sponge's
  centre (room in front of the wax for the nozzle to stand before each slice), inside both arms' certified regions.
- **(`knife_back: around`) The knife goes back around the −x rim at z 125, tip at x 295.** Over the wax it would cross the nozzle. Its
  certified region at z 112–125 starts at x 290, so it cannot go further out; at x 290 the executed tip left the
  region and the runtime retracted it. (`knife_back: over`, the earlier way, still parks it behind the wax until the
  nozzle is clear.)
- **`tip_buffer` 0** (the agreed 20 mm, as in rope_cut). It was 9 (29 mm), carried over from the rcm setup.
- **Slice and sweep at 30 mm/s** (`cut_step`, `sweep_step` 3.0; user 2026-12-20).

## Limits (all placeholders)

- Every size, the wax and stand position, both ports and both start poses are placeholders. The 92 × 92 mm stand is much
  wider than the 35 mm sponge.
- The stand stands on the sponge's top. It is a box keep-out; the wax is cut material (not a keep-out).
- Only the tip is kept out of the keep-outs (the shafts and housings are checked by the monitors).
- Sim only. The real arms' path does not command a changing wrist: the hardware wrist driver holds one pose per task.
- The video's wax is a scripted picture (`wax_anim.py`): no cutting or suction is simulated.
