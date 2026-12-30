# Task setup: tube_cut

An 18 mm tube lies front to back on the top of a clear silicone block (the rope_cut block, without its rope), **held
down** (no free end: the block is under its whole length). The knife cuts along both sides of it, 12 mm from the
tube's side; it cuts only while the gripper holds the tube, and **nothing is lifted before the cutting is done**. Each
shaft pivots about its port (the rcm setup's specification, |l| <= 5 mm). Every size and both pivot points are
PLACEHOLDERS.

## Target points (world mm)

| Arm | Point | Where | What |
|---|---|---|---|
| Gripper | start | (294, 50, 93.5) | the tube's start: jaws close, it holds the tube down |
| Knife | cut A | (273, 46, 73.5) -> (273, 152, 73.5) | along the tube's -x side, 3 mm under it, from the grip's end to the far end |
| Knife | cut B | (315, 152, 73.5) -> (315, 46, 73.5) | along its +x side, from the far (empty) end toward the grip |
| Gripper | backup point | (294, 148, 93.5) | near the far end (`grasp.regrasp`): it holds the tube there for the rest of cut B |
| Gripper | start again | (294, 50, 93.5) | after the cutting: jaws close on the tip |
| Gripper | target 2 | (294, 130, 155) | up and back: the tube pulled up, held there |
| Knife | its start | (250, 115, 115) | back there after the last cut |

Between target points each tool goes SCOTS's way. Between two holds the open jaws first go straight up 15 mm off the
tube (`grasp.regrasp_up`; else they slid along its top), and the gripper comes back down onto the tip from over it.

## Order (user 2026-12-30)

- The knife moves along a cut only while the gripper holds the tube (coop.TargetPoint `stroke` / `hold`).
- Cut A runs with the gripper at the start. Cut B starts from the far end with the gripper still at the start; once
  SCOTS certifies the backup hold with the knife standing where it is (leave `rest`, ~y 97), the gripper lets go and
  moves there while the knife stands still; then the knife finishes cut B ("you are allowed to change the gripper
  position to another backup point on the tube").
- After cut B the gripper lets go, goes back onto the start, grips it and pulls the tube up ("dont lift at all before
  the entire cut is done ... once the cut is done, place the gripper back at the tip and lift it"). The knife goes
  back to its start.

## Why this layout

- **Front to back.** Both arm bases are behind the table, so both shafts lean back toward their own arms (the knife's
  to -x, the gripper's to +x). With the tube along x the shafts would cross.
- **The regrasp.** With the gripper at the start for the whole of cut B, the knife comes in beside the grip under the
  gripper's shaft (it leans to +x, over cut B's line): no knife or gripper port gave the tools room there
  (scratch_rcm/joint/held_search.py). With the gripper at the far end for cut B's front half, the tools stay >= 20 mm
  apart in the geometry (scratch_rcm/joint/regrasp_search.py).
- **12 mm from the tube's side.** Closer, every knife port that keeps its shaft clear of the tube and the block
  (>= 2.5 mm) is out of the knife's reach (scratch_rcm/joint/close_search.py, 18 and 12 mm tubes). The knife's port
  is moved for that (the gripper's is rope_cut's).
- **The tube sunk 5.5 mm, cuts at z 73.5.** The knife is certified only down to z ~71 (10 mm over the setup's
  floor); half sunk, the cuts under an 18 mm tube were below that.

## Run

```bash
python scripts/run_sim.py --setup scratch_rcm/joint/params_tube_cut_joint.yaml --task tube_cut --robot fake --online --no-viewer
python -m pytest tests/test_tube_cut.py
```

(`--backend numpy` while the pFaces license is not active: the same synthesis, slower.)

## Results (2026-12-30, fake online, tools >= 4 mm apart)

See results/sim/tube_cut_online/summary.md: 107.9 s, instruments >= 6.3 mm apart (limit 4), no monitor failures, no
late control ticks.

## Limits

- The tube is not a keep-out: nothing certifies that the blade stays off it (as with the rope in rope_cut).
- The knife is a point: its blade width and orientation are not modelled in this setup.
- The knife's shaft passes 2.9 mm from the tube / block: a different port or tube needs the clearances rechecked.
