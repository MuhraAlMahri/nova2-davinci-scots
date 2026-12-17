# Remote centre of motion (RCM)

Each instrument has **one fixed pivot point in space**: its insertion point in the body (the port).
- The tool may slide in and out through the point and turn about it.
- It may **not** move sideways there, or it tears the skin.

The SCOTS specification keeps the shaft's sideways translation at the pivot at or below **5 mm**.

## Model

**Pivoting.** The wrist is held straight, so the tip lies on the shaft axis.
- For a tip position `p` and a pivot point `c`, the shaft direction is `d = (p - c) / |p - c|`.
- The flange takes the held orientation and turns it by the smallest rotation from the held shaft direction `d0` to `d`. There is no roll about the shaft.
- The arm commands the pivot at `c = port + l`. Here `l` is the shaft's sideways offset from the port, in the plane through the port normal to `d0`.
- `l` is also measured on the arm: it is where the shaft axis, computed from the joints, crosses that plane, minus the port.

**The specification.** The state is `l` in R², per arm:

`l+ = l + δ v + δ w`, where `|w_i| <= 8 mm/s`, with safe set `|l| <= 5 mm`.

- `v` is the commanded sideways velocity of the pivot (the arm's correction).
- `w` is the arm's tracking error at the pivot.
- A cell counts as safe only if its whole box lies inside the 5 mm disc.
- Both arms are in one specification, `x = [l1, l2, robot_id]`, like the common specification of the main tasks.
- The disc threshold sits midway between neighbouring cell values. This way pFaces (float32 on the GPU) and the numpy reference select the same cells.

**The tip.** The tip keeps the main tasks' specification unchanged: the same workspace, keep-outs, depth limit and speed zones. It is free to go in, out and around by pivoting.

Only its reach keep-outs are recomputed, because the arm's reach depends on the tool orientation:
- The workspace is sampled every 10 mm (`reach.step`, as for the main tasks).
- A sample is reachable when the arm can get there from the pivot axis through reachable neighbours, with:
  - an IK solution with the shaft through the pivot;
  - the joint-3, joint-5 and conditioning limits of `cfg.reach`;
  - at most 12° of joint change per quarter step from the neighbour (each 10 mm edge is walked in 4 sub-steps: one continuous motion, no jump to another arm configuration).
- Every other sample becomes a keep-out box, grown by one step.

**Why the two controllers are separate.** While the pivot holds, the tip moves the same way whatever `l` is, and `l` does not depend on the tip. The dynamics are therefore independent, and the tip controller and the lateral controller together are a safety controller of the joint state.

## The pipeline with the pivot

Everything runs as for the main tasks, with the pivot in each step:

| Step | With the pivot |
|---|---|
| Tip controllers | The main specification with the pivoting tool's reach keep-outs |
| Lateral controller | The 2-state specification above, synthesized at start-up of the runtime |
| Planner (`coop`) | Tool-to-tool clearance uses each shaft as it actually lies: the segment from the tip back along the line through the pivot |
| Plan check | The same clearance, and the shaft's offset at the pivot over every planned pose (`rcm_max_lateral_mm`, must be ≤ 5 mm) |
| Runtime | Each tick measures `l` from the joints. A new monitor (`rcm_lateral`) holds the arm if `l` leaves the certified cells. The lateral filter sends the certified correction nearest `v = -5 l` |
| Arms (sim, dry run, hardware) | The tip command is integrated into the reference as before. The pivot command is integrated into `l`, and the IK puts the shaft through `port + l` |
| Simulator | Draws each port and its 5 mm disc. Turns the shafts and housings with the tool. Reports the largest offset at the pivot |

**Filter hysteresis.** The setup turns the filter's anti-chatter hysteresis off (`filter.hysteresis: false`). The hysteresis is not part of the guarantee. With it on, an axis the filter blocked once stayed blocked until the tip moved 10 mm, and in the pivoting tool's narrow certified region that never happened. The knife held 18 mm behind its schedule and never reached the sponge.

## Files

| File | Contents |
|---|---|
| `params_rcm.yaml` | The setup, laid over `config/params.yaml`: the two pivot points, 5 mm, the lateral grid, and the demo task `rcm_probe` |
| `check_rcm.py` | Synthesizes and checks. `--pfaces` also runs pFaces |
| `../../nova2scots/rcm.py` | Pivot kinematics, the lateral specification, the reach of the pivoting tool |
| `../../tests/test_rcm.py` | Tests |

Each change to the existing code does nothing unless a config has `rcm.enabled`. On the main config the tool-to-tool clearance is the same function as before (`tools.gap_pairs` returns the old values).
- `arm.py`: the pivot IK, when the arm has a pivot.
- `geometry.build_arm_world`: the pivoting tool's reach keep-outs.
- `coop.py`, `plan.py`, `simrun.py`: the clearance through `tools.gap_pairs`, and the offset check in the plan.
- `housing.py`: the housing turns with the shaft.
- `runtime.py`, `monitors.py`, `robot_io.py`, `faults.py`: the lateral monitor, the lateral filter and the pivot command.
- `mjscene.py`: the port and its disc.
- `controller.config_hash`: includes `rcm`.
- `config.load_setup`, `scripts/run_sim.py --setup`: lay a setup over `params.yaml`.

One side effect: the planner's code hash changed, so the main tasks' cached plans are planned again on their next run. The clearance values they use are unchanged. But the committed plan for `swap` was made by an earlier planner: planned again, with or without these changes, it fails `test_swap_is_collaborative` and the `unsafe_command` fault tests.

## Results

To reproduce:

```
.venv/bin/python task_setups/rcm/check_rcm.py      # about 2 minutes; the first run also sweeps the reach
.venv/bin/python scripts/run_sim.py --setup task_setups/rcm/params_rcm.yaml --task rcm_probe --robot sim
```

The planner needs `scipy`.

**Sideways offset at the pivot (the specification)**
- Grid of 41 × 41 cells of 0.25 mm, 81 inputs (±10 mm/s), disturbance 8 mm/s per axis.
- 1,149 certified cells, with offsets up to 4.81 mm.
- Every corner of every certified cell is within 5 mm.
- Worst-case test: from every certified cell, with every certified input and every corner of the disturbance, the next cell is certified.
- Closed loop, 12,000 steps with the disturbance near its bound: at most 2.09 mm.

**On the arm model**

| | Knife (right) | Gripper (left) |
|---|---|---|
| Pivot (world, mm; placeholder) | 294.9, 151.0, 124.3 | 380.4, 129.2, 126.5 |
| Share of the workspace the arm reaches with the shaft through the pivot | 35 % | 27 % |
| Certified tip cells (2.5 mm) | 53,130 | 36,720 |
| Tip distance from the pivot over the certified cells | 46 to 189 mm | 49 to 174 mm |
| 400 certified cells sampled: reached with the shaft through the pivot | 400 | 400 |
| Shaft offset at the pivot in those poses (IK residual) | 0.019 mm | 0.009 mm |
| Together, 600 steps: random certified tip moves and lateral corrections, both disturbed; offset measured from the joints | ≤ 1.86 mm | ≤ 1.86 mm |
| Tip path and largest tool turn in that run | 1,236 mm, 85° | 1,088 mm, 60° |

**Demo task `rcm_probe`, full pipeline in the simulator**

The knife comes down to 2 mm above the sponge and goes back up while the gripper waits; then the gripper does the same.
- With these pivot points, the two tools' certified regions over the sponge overlap. So the tools probe one after the other, not at the same time.
- Plan check: tips ≥ 36.5 mm apart, shafts ≥ 24.9 mm, keep-outs ≥ 9 mm, 0 of 280 sub-steps uncertified.
- Run: 13.7 s, no monitor failures, no mode changes. Both tips end within 2.4 mm of the plan. The filter changed 7.3 % of the commands.
- Largest shaft offset at the pivot: 1.59 mm (knife) and 1.38 mm (gripper), against 5 mm.
- Clearances: instruments ≥ 36.0 mm (threshold 20), shaft to camera pole ≥ 20.5 mm (threshold 7).

## Limits and next steps

- **Pivot points.** They are placeholders: a point on each shaft, 60 mm above a tip position 5 mm into the sponge. Replace them with the real insertion points.
- **Allowance.** It is 0, meaning the model is taken as exact. On a real run:
  - the pivot point must be registered;
  - the tool must be verified;
  - the measurement error must be taken off the 5 mm (`rcm.allowance`).
- **Disturbance bound.** The 8 mm/s at the pivot is assumed to equal the tip's tracking bound `w_max`. It has not been measured at the pivot.
- **Straight wrist only.** With a bent wrist the tip leaves the shaft axis.
- **Knife near its pivot axis.** Joint 5 is close to singular about 15° off the knife's pivot axis, so the knife's certified region over the sponge is small. This depends on the placeholder pivot.
- **Reach between samples.** The reach is sampled every 10 mm and grown by one step, as in the main tasks. The 400-cell sample is a spot check, not a proof for every cell.
- **Hardware.** `HardwareRobot` streams the pivot IK, but it has not been run on the arms.
- **Shaft against the keep-outs.** The tip controller keeps the tip out of the keep-outs. The runtime's shaft monitor checks the turning shaft against the camera, the pole, the plate and the pencil. It is a monitor, not part of the SCOTS certificate, as in the main tasks.
- **pFaces.** Not run here, because it is not installed on this machine. Run `check_rcm.py --pfaces` on the Linux machine; it fails if pFaces and numpy disagree.
