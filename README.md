# nova2-davinci-scots

Certified collaborative motion for two surgical instrument arms. Two Dobot Nova 2 arms carry da Vinci instruments, a
knife (right arm) and a gripper (left arm), and work on one sponge. Every commanded tip velocity comes from a symbolic
controller synthesized by SCOTS / pFaces; both arms are planned together without a fixed leader; a runtime safety
layer (filter, 13 monitors, supervisor with hold and retract backups) wraps every command.

ROB8501 Motion Planning and Control, Group 1, final submission. **Submitted code version: tag `v1.0-final`.**

- Report: [`docs/final_report/final_report.pdf`](docs/final_report/final_report.pdf) (LaTeX source in `docs/final_report/latex/`)
- Safety design mapped to the lectures: [`docs/SAFETY_LECTURES.md`](docs/SAFETY_LECTURES.md)
- Running on the real arms: [`docs/LAB_RUNBOOK.md`](docs/LAB_RUNBOOK.md)
- Development history and early results: [`docs/DEVELOPMENT_NOTES.md`](docs/DEVELOPMENT_NOTES.md)

## 1. What is in the repository

| path | content |
|---|---|
| `config/params.yaml` | the one configuration file: scene, arms, grid, speeds, monitors, tasks |
| `nova2scots/` | the system (see the table below) |
| `pfaces/gb_fp/` | the pFaces kernel used for synthesis (MIT, with our fix for several target sets) |
| `scripts/` | entry points: run a task, report tracking, calibration tools |
| `tests/` | `pytest` suite |
| `third_party/` | Nova 2 URDF and meshes, fake Nova 2 controllers (not ours, see `third_party/README.md`) |
| `results/hardware/` | **experiment logs of every real-arm run** (summary, 20 ms tick log, commands, plots, video) |
| `results/sim/` | simulation outputs, fault-injection results |
| `results/cache/` | the controllers and plans of the submitted version (so runs reproduce without re-planning) |
| `simulations/` | archives of the baseline comparison (SCOTS, ScheduleStream, PMAF) of 15 and 16 November |
| `docs/final_report/` | the report, its figures, the figure script and the ablation experiments |

| module | role |
|---|---|
| `synthesis.py`, `controller.py` | the common specification of both arms (robot-id state), pFaces and numpy synthesis, the controllers |
| `coop.py`, `routes.py`, `probe.py`, `lean.py` | collaborative planner, task routes, support and regrasp, route search |
| `plan.py` | planning entry point, whole-plan check, plan follower |
| `simrun.py`, `runtime.py`, `safety_filter.py`, `monitors.py`, `supervisor.py` | execution loop, plan clock, filter, monitors, supervisor |
| `robot_io.py`, `hardware.py`, `live.py`, `instrument_cmd.py` | Nova 2 command path, home moves, feedback readers, instrument wrists |
| `arm.py`, `instrument.py`, `tools.py`, `geometry.py`, `clearance.py` | kinematics, tool shapes, keep-outs, clearances |
| `faults.py`, `fake.py`, `fake_wrist.py`, `sim.py` | fault injection, fake controllers and wrists, simulated arms |
| `mjscene.py`, `render.py`, `playback.py` | scene model, rendering, plots and videos |
| `belief.py`, `disturbance.py`, `demo.py`, `firstrun.py`, `reach.py`, `registration.py` | sponge-pose belief, moved-sponge task, repeated legs, cautious first run, reach margin, base registration |

## 2. Install

Tested on Ubuntu 22.04 with Python 3.10.12.

```bash
git clone https://github.com/MuhraAlMahri/nova2-davinci-scots.git
cd nova2-davinci-scots
git checkout v1.0-final
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

Dependencies (`requirements.txt`): numpy, pyyaml, mujoco, opencv-python-headless, imageio-ffmpeg, matplotlib, pytest.
The versions used for the reported results are in `requirements.lock.txt`.

**pFaces (optional).** Synthesis uses pFaces 1.4 when it is installed at `~/pFaces-1.4-Ubuntu22.04/bin/pfaces`
(or where the environment variable `PFACES` points). pFaces needs its own licence file from its authors
(<https://github.com/parallall/pFaces>). Without it the code falls back to the numpy implementation of the same
safety game, and the planner takes its moves from the safety controllers alone. The controllers and plans of the
submitted version are in `results/cache/`, so **the reported runs reproduce without pFaces**.

**Not needed for simulation:** ROS 2, the arms, the instruments. They are needed only for the real arms
(`docs/LAB_RUNBOOK.md`).

## 3. Run the system in simulation

```bash
# one task on simulated arms (fast, no real time), with plots, tick log and summary in results/sim/<task>/
.venv/bin/python scripts/run_sim.py --task t11 --robot sim --no-viewer

# the same through the real command path against the fake Nova 2 controllers, in real time
.venv/bin/python scripts/run_sim.py --task t11 --no-viewer

# a rehearsal of exactly what a real run does (move from home, task at 30 mm/s, back home)
.venv/bin/python scripts/run_sim.py --task t11 --demo 1 --rehearse --goto-start --home-after
```

Add `--no-video` to skip the video. Without `--no-viewer` the MuJoCo viewer replays the run at the end.

Tasks (`--task`):

| name | task |
|---|---|
| `swap` | T1: the two tips swap sides (`--demo 4`: four times) |
| `t1_2` | T1.2: swap at one height, around each other |
| `probe` | T2: the knife probes four points on the sponge |
| `cut` | T3: side cut, then the gripper peels the cut layer |
| `t4` | T4: swap while the sponge is moved by hand (hold, new controllers, resume) |
| `t5`, `t6`, `t8` | press beside the cut and slice; press and saw; grip and slice |
| `t9` | swap and side cut around a pencil obstacle |
| `t10` | swap, side cut with an unscripted regrasp, swap back |
| `t11` | T10 with the rule that the knife never moves in the sponge unless the gripper presses |

T1, T2, T5, T10 and T11 are the tasks evaluated in the report. The others plan and pass the plan check with the
submitted code; they were last run on the arms with earlier versions.

## 4. Reproduce the reported results

Every number in the report comes from a log in this repository or from a command below.

| report item | how to reproduce | source data |
|---|---|---|
| Table 3, real-arm runs | `.venv/bin/python scripts/run_table.py` | `results/hardware/<run>/ticks.npz`, `summary.json` |
| Fig. 4, tracking and jitter | `.venv/bin/python scripts/tracking_report.py swap probe t5 t11` | the four runs of 1 Dec 14:27 to 14:33 |
| Fig. 1, 3, 5 | `.venv/bin/python docs/final_report/make_figures.py` | `results/hardware/t11_demo1_20261201-*` |
| Table 5, runtime layers under faults | `.venv/bin/python docs/final_report/experiments/abl_layers.py out.json` | `docs/final_report/experiments/abl_layers.json` |
| Table 6, planner with and without the reach controller (needs pFaces) | `.venv/bin/python docs/final_report/experiments/abl_reach.py out.json` | `docs/final_report/experiments/abl_reach.json` |
| Fault injection (five scenarios) | `.venv/bin/python scripts/run_sim.py --task swap --inject all --no-viewer` | `results/sim/faults/`, `results/sim/fault_table.md` |
| Table 4, baseline planners | archives in `simulations/`; the benchmark itself is a separate repository | `github.com/Lordcamlot/Motion_Planning_4surgical` |
| the plans that ran on the arms | `.venv/bin/python scripts/run_sim.py --task <task> --robot sim --no-viewer` prints "cache" and the plan's checks | `results/cache/plan/` |
| the report PDF | `docs/final_report/report.html` printed to PDF, or `docs/final_report/latex/` on Overleaf | |

Tests: `.venv/bin/python -m pytest -q` (see `tests/README.md` for what each file covers and how long it takes).

## 5. Run on the real arms

Follow `docs/LAB_RUNBOOK.md`. In short: both arms enabled and nova2 closed, both instrument nodes running in
`wrist_mode full`, two people, one at the e-stop.

```bash
bash scripts/run_all_real.sh swap probe t5 t10 t11      # each task asks for the typed confirmation
.venv/bin/python scripts/tracking_report.py swap probe t5 t10 t11
bash scripts/record_scene.sh                             # read only: re-measure the sponge and the plate by touch
```

The code never moves a real arm without `--hardware` and the typed phrase, and refuses while another program is
connected to an arm's motion port.

## 6. Experiment logs

`results/hardware/<task>_demo<legs>_<date>-<time>/` holds, for every real run: `summary.md` / `summary.json`
(metrics, supervisor transitions, monitor failures), `ticks.npz` (every 20 ms tick: positions, references, commands,
modes), `servoj_commands.txt` (every command sent), `clearances.png`, `tracking.png`, `video.mp4` (replay in the scene
model). The runs used in the report are listed in `scripts/run_table.py`.

## 7. Reproducibility checklist

| item | status |
|---|---|
| Code of the complete system, at a tagged version | yes: tag `v1.0-final` |
| Dependencies listed with versions | yes: `requirements.txt`, `requirements.lock.txt` |
| Configuration files | yes: `config/params.yaml` (single file; every parameter with its unit and origin) |
| Models and data | no learned model and no external dataset; scene and kinematic models are in `config/` and `nova2scots/`; the URDF and meshes are in `third_party/` |
| Third-party code identified | yes: `third_party/README.md`, `pfaces/`, and the credits below |
| Installation instructions | Section 2 |
| Commands to run the system | Sections 3 and 5 |
| Commands to reproduce each reported table and figure | Section 4 |
| Raw experiment logs | yes: `results/hardware/` (real arms), `results/sim/` (simulation) |
| Evaluation metrics defined | report Section 6; computed in `scripts/run_table.py`, `scripts/tracking_report.py`, `nova2scots/simrun.py` |
| Baselines | results and archives included; the benchmark code is in a separate repository (Section 4) |
| Ablations | scripts and outputs in `docs/final_report/experiments/` |
| Randomness | the system is deterministic: no random seeds are used in planning or control |
| Runs without special hardware | yes: simulated arms and fake controllers; pFaces optional |
| Known limitations and failed runs reported | report Sections 7.5 and 8; the failed runs' logs are in `results/hardware/` |
| What cannot be reproduced without the lab | the real-arm runs themselves (their logs are included) |

## 8. Credits and licences

| source | author | what is used |
|---|---|---|
| SCOTS; pFaces and the `gb_fp` kernel | M. Rungger, M. Zamani; M. Khaled, M. Zamani | symbolic synthesis (kernel MIT, in `pfaces/`; the pFaces binary is not included) |
| `dual_franka_bridge_latest` | Malak Mansour | the common specification with a robot-id state and the cooperative pair choice (idea; re-implemented here) |
| `nova2-dual-arm-teleop` and its fork | Omar Abdelshafi Mohamed; Gia Khuyen | Nova 2 kinematics (`nova2scots/vendor/`), fake controllers (`third_party/`), instrument nodes (used on the arms, not included) |
| Forward kinematics of the instruments (PDF) | Omar Abdelshafi Mohamed | `docs/instrument_kinematics.pdf`, implemented in `nova2scots/instrument.py` |
| Nova 2 URDF and meshes | Dobot | `third_party/nova2_description/` |
| `rob8501_safe_teleop` | this group | first version of the filter, monitors and supervisor |
| `nova2_bench` | this group | the baseline comparison |

The third-party files carry no licence of their own; all rights stay with their authors. This repository is private
and is shared for the course submission only.
