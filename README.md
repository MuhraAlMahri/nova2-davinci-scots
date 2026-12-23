# nova2-davinci-scots

**MRAS: Certified Collaborative Motion for Multi-Robot-Assisted Surgery via Symbolic Control and Runtime Safety**

Two Dobot Nova 2 arms carry da Vinci instruments, a knife (right arm) and a gripper (left arm), and work on one
sponge. Every commanded tip velocity comes from a symbolic controller synthesized by SCOTS / pFaces from one common
specification of both arms. The arms are planned together without a fixed leader, and a runtime layer (safety
filter, backup filters, supervisor) sits between every command and the arms.

ROB8501 Motion Planning and Control, Group 1, final submission.

![The four tasks in the simulator](docs/final_report/latex/fig/tasks_sim.jpg)

The four tasks in the simulator on the current scene: the 49 × 35 mm sponge on the load-cell plate, under the
camera. Red: path of the knife tip. Blue: path of the gripper tip.

- Report: [`docs/final_report/final_report.pdf`](docs/final_report/final_report.pdf) (LaTeX source in `docs/final_report/latex/`)
- Safety design mapped to the lectures: [`docs/SAFETY_LECTURES.md`](docs/SAFETY_LECTURES.md)
- Running on the real arms: [`docs/LAB_RUNBOOK.md`](docs/LAB_RUNBOOK.md)
- Development notes, a historical log kept as written: [`docs/DEVELOPMENT_NOTES.md`](docs/DEVELOPMENT_NOTES.md)

## 1. The four tasks

| `--task` | task | what happens |
|---|---|---|
| `swap` | T1 swap | the two tips swap sides (`--demo 4`: four times) |
| `probe` | T2 probe | the knife probes four points on the sponge, 9 mm deep |
| `t5` | T3 dissect | the gripper presses, the knife slices beside it, the gripper lifts the cut strip |
| `t12` | T4 supported cut | the tips swap sides, the knife cuts with the tools crossed while the gripper presses the sponge down, the tips swap back |

T3 and T4 keep their internal names `t5` and `t12` in the code, the configuration and the run logs
(`results/hardware/t5_*`, `t12_*`).

## 2. Results

**Real arms.** The final run of each task at 30 mm/s (40 mm/s tip cap), sponge on the load cells.
`scripts/run_table.py` prints this table from the logs.

| task | time (s) | plan (s) | tool gap (mm) | shafts (mm) | camera (mm) | safety holds | worst error (mm) | mean error (mm) |
|---|---|---|---|---|---|---|---|---|
| T1 swap ×4 | 33.9 | 33.8 | 43.1 | 43.1 | 30.1 | 0 | 5.5 / 5.6 | 2.8 / 3.1 |
| T2 probe | 33.6 | 33.5 | 74.7 | 74.7 | 18.4 | 0 | 6.5 / 5.2 | 3.3 / 2.2 |
| T3 dissect | 29.5 | 29.6 | 34.0 | 34.0 | 36.6 | 0 | 7.6 / 5.2 | 2.6 / 2.9 |
| T4 supported cut | 53.0 | 52.8 | 27.5 | 18.5 | 17.1 | 1 | 8.0 / 5.3 | 1.9 / 2.6 |
| limit | | | 20 | 7 | 7 | | | |

Tool gap: nearest surfaces of the two tools. Shafts: nearest surfaces of the two shafts. Camera: a shaft to the
camera. The 7 mm limit also holds for the instrument housings, which stayed at least 28.6 mm from everything. Errors:
distance of a tip from its plan point over the whole run, knife / gripper. No run had a retract, a late control tick or a rejected command. The
hold in T4 lasts 0.5 s, when the shafts pass 17 mm under the camera, and the task goes on.

**Demo videos (real arms).** Side and top views of each task on the real set-up, in [`docs/videos/`](docs/videos/):

| task | side | top |
|---|---|---|
| T1 swap ×4 | [T1_swap_side.mp4](docs/videos/T1_swap_side.mp4) | [T1_swap_top.mp4](docs/videos/T1_swap_top.mp4) |
| T2 probe | [T2_probe_side.mp4](docs/videos/T2_probe_side.mp4) | [T2_probe_top.mp4](docs/videos/T2_probe_top.mp4) |
| T3 dissect | [T3_dissect_side.mp4](docs/videos/T3_dissect_side.mp4) | [T3_dissect_top.mp4](docs/videos/T3_dissect_top.mp4) |
| T4 supported cut | [T4_supported_cut_side.mp4](docs/videos/T4_supported_cut_side.mp4) | [T4_supported_cut_top.mp4](docs/videos/T4_supported_cut_top.mp4) |

**Baselines in simulation.** The same four tasks planned with SCOTS, PMAF and ScheduleStream in one benchmark, with
one scene, one audit and one runtime, at three levels with 10 seeds per level (report Table IV). In T1, T3 and T4 the
arms start 90 / 80 / 70 mm apart (T1 and T4 also shift the starts in y at L2); in T2 the knife probes 2 / 3 / 4 points.

- **Finished:** the normal run finished and all five fault runs passed the end check.
- **Time:** the seed-0 run at each level. "no plan": ScheduleStream found no plan.
- **Gaps:** smallest (and median) distance over the normal runs; limits 20 mm between the tool surfaces, 7 mm for
  shafts and housings.
- **Filter edits:** median share of commands the runtime filter changed.

| task | method | time L0 / L1 / L2 (s) | finished | tool gap min / median (mm) | shaft gap min (mm) | housing gap min (mm) | filter edits |
|---|---|---|---|---|---|---|---|
| T1 swap | **SCOTS** | 10.12 / 9.42 / 7.74 | **30/30** | 42.4 / 45.5 | 27.9 | 42.0 | 0.40 % |
| | PMAF | 4.76 / 4.70 / 5.40 | 28/30 | 32.8 / 36.7 | 13.6 | 42.5 | 0.90 % |
| | ScheduleStream | 5.24 / 4.94 / 4.86 | 24/30 | 32.0 / 35.6 | 27.6 | 43.1 | 0.00 % |
| T2 probe | **SCOTS** | 17.72 / 25.30 / 33.42 | **30/30** | 66.2 / 70.6 | 16.7 | 27.9 | 1.65 % |
| | PMAF | 13.82 / 18.62 / 22.18 | 30/30 | 67.5 / 74.5 | 16.8 | 27.8 | 3.10 % |
| | ScheduleStream | 12.50 / 16.38 / 19.94 | 29/30 | 67.0 / 72.6 | 17.3 | 27.4 | 3.00 % |
| T3 dissect | **SCOTS** | 31.32 / 30.06 / 30.08 | **30/30** | 32.0 / 34.3 | 18.7 | 45.8 | 0.55 % |
| | PMAF | 28.52 / 27.92 / 28.56 | 30/30 | 30.5 / 34.4 | 18.3 | 47.9 | 0.30 % |
| | ScheduleStream | 29.22 / 28.48 / 28.54 | 30/30 | 31.9 / 34.2 | 18.9 | 45.4 | 0.60 % |
| T4 supported cut | **SCOTS** | 53.18 / 52.76 / 55.36 | **30/30** | 24.4 / 25.4 | 14.1 | 48.2 | 0.15 % |
| | PMAF | 31.62 / 31.46 / 31.58 | 30/30 | 24.2 / 26.0 | 14.3 | 48.0 | 0.40 % |
| | ScheduleStream | 34.84 / 34.52 / no plan | 29/30 | 24.2 / 25.7 | 14.1 | 47.3 | 0.30 % |
| **all tasks** | **SCOTS** | | **120/120** | | | | |
| | PMAF | | 118/120 | | | | |
| | ScheduleStream | | 112/120 | | | | |

SCOTS is the only method that finished every run; at L2, where the arms start closest, ScheduleStream finished 4 of 10
T1 runs and 9 of 10 T4 runs. The margins differ most in T1, a free swap that each method plans from start to goal. In
T2 to T4 the work motions (probing, cutting, pressing, grasping) come from one shared SCOTS sequence and the baselines
plan only the free moves between them, so their smallest distances lie within 2.5 mm of each other. The baselines are
faster on every task. No method breached the geometry limits in any replay. The trial ledgers are in the benchmark
repository (`nova2_bench/results/paired_transfers_v2_dec14/` for SCOTS and ScheduleStream,
`nova2_bench/results/pmaf_paired_dec14/` for PMAF, branch `pmaf-paired-dec14` of
[Motion_Planning_4surgical](https://github.com/Lordcamlot/Motion_Planning_4surgical/tree/13765500d3ba3359696c54605bd41a6905f96fe8/nova2_bench/results)).

## 3. What is in the repository

| path | content |
|---|---|
| `config/params.yaml` | the one configuration file: scene, arms, grid, speeds, backup filters, tasks |
| `nova2scots/` | the system (see the table below) |
| `pfaces/gb_fp/` | the pFaces kernel used for synthesis (MIT, with our fix for several target sets) |
| `scripts/` | entry points: run a task, results table, tracking plots, calibration tools |
| `tests/` | `pytest` suite |
| `third_party/` | Nova 2 URDF and meshes, fake Nova 2 controllers (not ours, see `third_party/README.md`) |
| `results/hardware/` | **experiment logs of every real-arm run** (summary, 20 ms tick log, commands, plots, video) |
| `docs/videos/` | demo videos of the four tasks on the real arms, side and top views |
| `results/sim/` | simulation outputs, fault-injection results |
| `results/cache/` | cached plans and controllers; an entry that matches the current configuration is used instead of computing it again |
| `simulations/` | archives of an earlier benchmark comparison (SCOTS, ScheduleStream, PMAF); the comparison on the four tasks above is in the benchmark repository |
| `docs/final_report/` | the report (PDF, LaTeX source, Overleaf zip), the figure script and the ablation experiments |

![The pipeline](docs/final_report/latex/fig/pipeline.png)

| module | role |
|---|---|
| `synthesis.py`, `controller.py` | the common specification of both arms (robot-id state), pFaces and numpy synthesis, the controllers |
| `coop.py`, `routes.py`, `probe.py`, `lean.py` | collaborative planner, task routes, tool lean |
| `plan.py` | planning entry point, whole-plan check, plan follower |
| `simrun.py`, `runtime.py`, `safety_filter.py`, `monitors.py`, `supervisor.py` | execution loop, plan clock, safety filter, backup filters, supervisor |
| `robot_io.py`, `hardware.py`, `live.py`, `instrument_cmd.py` | Nova 2 command path, home moves, feedback readers, instrument wrists |
| `arm.py`, `instrument.py`, `tools.py`, `housing.py`, `geometry.py`, `clearance.py` | kinematics, tool shapes, instrument housings, keep-outs, clearances |
| `faults.py`, `fake.py`, `fake_wrist.py`, `sim.py` | fault injection, fake controllers and wrists, simulated arms |
| `mjscene.py`, `render.py`, `playback.py` | scene model, rendering, plots and videos |
| `belief.py`, `disturbance.py`, `demo.py`, `firstrun.py`, `reach.py`, `registration.py` | sponge-pose belief, a sponge moved by hand during a run, repeated legs, cautious first run, reach margin, base registration |

## 4. Install

Tested on Ubuntu 22.04 with Python 3.10.12.

```bash
git clone https://github.com/MuhraAlMahri/nova2-davinci-scots.git
cd nova2-davinci-scots
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

Dependencies (`requirements.txt`): numpy, pyyaml, mujoco, opencv-python-headless, imageio-ffmpeg, matplotlib, pytest.
The versions used for the reported results are in `requirements.lock.txt`.

**pFaces (optional).** Synthesis uses pFaces 1.4 when it is installed at `~/pFaces-1.4-Ubuntu22.04/bin/pfaces`
(or where the environment variable `PFACES` points). pFaces needs its own licence file from its authors
(<https://github.com/parallall/pFaces>). Without it the code falls back to the numpy implementation of the same
safety game, and the planner takes its moves from the safety controllers alone.

**What is cached.** `results/cache/plan/` holds the plans of T2 and T3 that ran on the arms and the forward leg of
T1's swap. They are used as they are, with or without pFaces; the return leg of the swap is planned when a run is put
together. The controllers of the current scene and the plan of T4 are not in the repository (`results/cache/` is
git-ignored and they were never added), so they are computed when a task is first run: one to two minutes per task
with numpy. A plan made without pFaces can differ from the one that ran on the arms (T4: 53.4 s against 52.8 s in
our check).

**Not needed for simulation:** ROS 2, the arms, the instruments. They are needed only for the real arms
(`docs/LAB_RUNBOOK.md`).

## 5. Run the system in simulation

```bash
# one task on simulated arms (fast, no real time), with plots, tick log and summary in results/sim/<task>/
.venv/bin/python scripts/run_sim.py --task t12 --robot sim --no-viewer

# the same through the real command path against the fake Nova 2 controllers, in real time
.venv/bin/python scripts/run_sim.py --task t12 --no-viewer

# a rehearsal of exactly what a real run does (move from home, task at 30 mm/s, back home)
.venv/bin/python scripts/run_sim.py --task t12 --demo 1 --rehearse --goto-start --home-after
```

Replace `t12` by `swap`, `probe` or `t5` for the other tasks (`swap --demo 4` for the four swaps of T1). Add
`--no-video` to skip the video. Without `--no-viewer` the MuJoCo viewer replays the run at the end.

## 6. Reproduce the reported results

| report item | how to reproduce | source data |
|---|---|---|
| Table III, real-arm runs | `.venv/bin/python scripts/run_table.py` | `results/hardware/<run>/ticks.npz`, `summary.json` |
| Fig. 1 and 4 to 7 (replay frame, T4 plan, T4 support, tracking, jitter) | `.venv/bin/python docs/final_report/make_figures.py` | the four runs listed in `scripts/run_table.py`; `results/plan_preview/t12_work.npz` |
| Fig. 6 or Fig. 7 alone, for any runs | `.venv/bin/python scripts/tracking_report.py swap probe t5 t12`, `.venv/bin/python scripts/plot_tracking_jitter.py <run folders>` | `results/hardware/<run>/ticks.npz` |
| Fig. 2, the tasks in the simulator | `.venv/bin/python scripts/run_sim.py --task <task> --demo <legs> --robot sim --no-viewer`, then one frame of each video | the command writes `results/sim/<task>_demo<legs>/video.mp4` |
| Table V, runtime layers under faults | `.venv/bin/python docs/final_report/experiments/abl_layers.py out.json` | `docs/final_report/experiments/abl_layers.json` |
| Table VI, planner with and without the reach controller (needs pFaces) | `.venv/bin/python docs/final_report/experiments/abl_reach.py out.json` | `docs/final_report/experiments/abl_reach.json` |
| Fault injection (five scenarios) | `.venv/bin/python scripts/run_sim.py --task swap --inject all --no-viewer` | `results/sim/faults/`, `results/sim/fault_table.md` |
| Table IV, baseline planners | run in the benchmark repository, see its `nova2_bench/docs/PAIRED_TRANSFERS.md` | `github.com/Lordcamlot/Motion_Planning_4surgical`, branch `pmaf-paired-dec14`: the two `cases.csv` ledgers named in Section 2 |
| the plans that ran on the arms (T2, T3, the forward leg of T1) | `.venv/bin/python scripts/run_sim.py --task <task> --robot sim --no-viewer` prints "cache" and the plan's checks | `results/cache/plan/` |
| the report PDF | upload `docs/final_report/final_report_overleaf.zip` to Overleaf, or compile `docs/final_report/latex/main.tex` | |

The stored outputs of the two ablation scripts come from an earlier arrangement of the setup (a larger sponge lying on
the table), as the report says where it uses them. The stored fault table and the folders already in `results/sim/`
are from earlier arrangements too. The scripts read the current configuration, so running them now gives the numbers
of the current scene. The injected faults (`faults:` in `config/params.yaml`) are still timed to the swap of the
earlier arrangement and have to be re-timed before the layer ablation or the fault table says anything about the
current scene.

Tests: `.venv/bin/python -m pytest -q` (see `tests/README.md` for what each file covers and how long it takes).

## 7. Run on the real arms

Follow `docs/LAB_RUNBOOK.md`. In short: both arms enabled and nova2 closed, both instrument nodes running in
`wrist_mode full`.

```bash
bash scripts/record_scene.sh                             # read only: re-measure the sponge and the plate by touch
bash scripts/run_all_real.sh                             # T1, T2, T3, T4; each task asks for the typed confirmation
.venv/bin/python scripts/tracking_report.py              # tracking plots of the latest run of each task
```

The code never moves a real arm without `--hardware` and the typed phrase, and refuses while another program is
connected to an arm's motion port.

## 8. Experiment logs

`results/hardware/<task>_demo<legs>_<time stamp>/` holds, for every real run: `summary.md` / `summary.json`
(metrics, supervisor transitions, backup-filter failures), `ticks.npz` (every 20 ms tick: positions, references, commands,
modes), `servoj_commands.txt` (every command sent), `clearances.png`, `tracking.png`, `video.mp4` (replay in the scene
model). The runs used in the report are listed in `scripts/run_table.py`.

## 9. Reproducibility checklist

| item | status |
|---|---|
| Dependencies | yes: `requirements.txt`, `requirements.lock.txt` |
| Configuration files | yes: `config/params.yaml` (single file; every parameter with its unit and origin) |
| Models and data | no learned model and no external dataset; scene and kinematic models are in `config/` and `nova2scots/`; the URDF and meshes are in `third_party/` |
| Third-party code identified | yes: `third_party/README.md`, `pfaces/`, and the credits below |
| Installation instructions | Section 4 |
| Commands to run the system | Sections 5 and 7 |
| Commands to reproduce each reported table and figure | Section 6 |
| Raw experiment logs | yes: `results/hardware/` (real arms), `results/sim/` (simulation) |
| Evaluation metrics defined | report Section VI; computed in `scripts/run_table.py`, `scripts/tracking_report.py`, `nova2scots/simrun.py` |
| Baselines | ScheduleStream and PMAF on the four tasks in simulation (Section 2, report Table IV); the benchmark code and ledgers are in a separate repository (Section 6) |
| Ablations | scripts and outputs in `docs/final_report/experiments/` (outputs from the earlier arrangement, see Section 6) |
| Randomness | the system is deterministic: no random seeds are used in planning or control |
| Runs without special hardware | yes: simulated arms and fake controllers; pFaces optional |
| Known limitations and failed runs reported | report Sections VII-H and VIII; the logs of those runs are in `results/hardware/` |
| What cannot be reproduced without the lab | the real-arm runs themselves (their logs are included) |

## 10. Credits and licences

| source | what is used |
|---|---|
| SCOTS; pFaces and the `gb_fp` kernel | symbolic synthesis (kernel MIT, in `pfaces/`; the pFaces binary is not included) |
| `nova2-dual-arm-teleop` | Nova 2 kinematics (`nova2scots/vendor/`), fake controllers (`third_party/`), instrument nodes (used on the arms, not included) |
| Dobot | Nova 2 URDF and meshes (`third_party/nova2_description/`) |

The third-party files carry no licence of their own; all rights stay with their authors.
