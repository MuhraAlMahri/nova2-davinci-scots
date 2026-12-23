# Tests

```bash
.venv/bin/python -m pytest -q                 # everything except the tests marked slow
.venv/bin/python -m pytest -q -m slow         # the slow ones (about 15 minutes)
.venv/bin/python -m pytest -q tests/test_faults.py
```

Nothing here can reach a real arm: the tests use the simulated arms and the fake Nova 2 controllers on localhost.
Tests that need pFaces are skipped when it is not installed.

| file | covers |
|---|---|
| `test_instrument.py` | the instrument's flange-to-tip kinematics against the equations of `docs/instrument_kinematics.pdf` |
| `test_scene.py` | the scene model places the arms, tips and setup as the planning kinematics do |
| `test_sim.py` | the common specification of both arms: each arm's slice equals the numpy synthesis of that arm; the reach slices; the plan check; execution on simulated arms; the fake controllers |
| `test_coop.py` | the collaborative planner: every task is planned jointly, right of way goes to the arm nearer its target, task order by rendezvous only |
| `test_faults.py` | the five injected faults end safe and trip the right backup filter; the progress (stuck) backup filter; the two-arm coordination helpers |
| `test_hardware.py` | base registration, the gates of a real run, the checked move to the start, speed caps, the rehearsal of the real code path, the tasks' plans |
| `test_live.py` | reading the arms and the wrists (read only), on the fake controllers |
| `test_belief.py` | the sponge-pose belief and the touch-scan decision |

The plans of the tasks are taken from `results/cache/plan/` when the configuration and the planner code are unchanged;
after a change they are planned again, which takes from seconds (the swap) to a few minutes (a cutting task).
