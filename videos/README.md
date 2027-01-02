# Simulation videos

The latest online run of each task (2027-01-02): two simulated Nova 2 arms, SCOTS plans both arms' moves every 0.1 s
(joint speed, singularity and self-collision limits in the SCOTS specification; the brake check against acceleration
spikes). Knife tasks: the instrument rolls its blade about the shaft so the sharp edge faces each cut.

| video | task | task time |
|---|---|---|
| [tube_cut.mp4](tube_cut.mp4) | dissect a tube off the top of a silicone block | 113.5 s |
| [rope_cut.mp4](rope_cut.mp4) | cut the silicone along the embedded rope | 28.1 s |
| [margin_excision.mp4](margin_excision.mp4) | cut the square margin around a 56 mm plug in the block's top | 225.3 s |
| [scoring.mp4](scoring.mp4) | the gripper holds a flap up; the knife scores the pad under it | 94.2 s |
| [wax_layers.mp4](wax_layers.mp4) | slice wax layer by layer, the suction nozzle sweeps each away | 365.5 s |

Each run's numbers (clearances, joint accelerations, blade edge per cut) are in `results/sim/<task>_online/summary.md`;
the setups are `scratch_rcm/joint/params_<task>_joint_ramp.yaml`.
