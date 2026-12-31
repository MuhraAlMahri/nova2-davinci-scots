import sys, numpy as np
from nova2scots import config, turn, rcm, housing, monitors as mon
from nova2scots.arm import Arm
from nova2scots.clearance import clearances
from nova2scots.geometry import arm_offset, base_pose
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_free_end_joint.yaml"), "tube_cut_free_end")
arm, c1, c2 = turn.phase_configs(cfg, "tube_cut_free_end")
ats = [eval(a) for a in sys.argv[1:]] or [list(cfg.tasks.tube_cut_free_end.turn.at)]
S = np.asarray(cfg.tasks.tube_cut_free_end.grasp.point, float)
for at in ats:
    c1.tasks.tube_cut_free_end.turn.at = at
    T = turn.Turn(c1, c2, "tube_cut_free_end", arm, log=lambda *a: None)
    A = {a: Arm(c1, a) for a in ("right", "left")}; off = {a: arm_offset(c1, a) for a in A}; base = {a: base_pose(c1, a)[:3, 3] for a in A}
    ql = A["left"].ik(S + off["left"], A["left"].pivot.seed_near(S + off["left"]))
    q = None; worst = (1e9, None); mworst = (1e9, "", 0)
    for s in np.linspace(0, 1, 41):
        rcm.set_blade("right", T.R(s))
        seed = q if q is not None else A["right"].pivot.seed_near(np.asarray(at) + off["right"])
        if seed is None:
            rcm.clear_blade(); seed = A["right"].pivot.seed_near(np.asarray(at) + off["right"]); rcm.set_blade("right", T.R(s))
        q = A["right"].ik(np.asarray(at, float) + off["right"], seed)
        th = A["right"].wrist(q)
        sh = {"right": tuple(x + base["right"] for x in A["right"].shaft(q, th)), "left": tuple(x + base["left"] for x in A["left"].shaft(ql))}
        c = clearances(c1, {"right": np.asarray(at, float), "left": S}, sh, {"right": housing.frame_R(A["right"], q), "left": housing.frame_R(A["left"], ql)})
        h = min(c["housing"].values()); hk = min(c["housing"], key=c["housing"].get)
        sr = [x - off["right"] for x in A["right"].shaft(q, th)]; sl = [x - off["left"] for x in A["left"].shaft(ql)]
        m = mon.shafts(sr, sl, c1)
        mworst = min(mworst, (round(m.value - m.threshold, 1), m.note, round(s, 2))) if 'mworst' in dir() else (round(m.value - m.threshold, 1), m.note, round(s, 2))
        if h < worst[0]: worst = (h, hk, round(s, 2), np.degrees(th).round(0).tolist(), round(min(c["shaft_camera"].values()), 1), round(c["shaft_shaft"], 1))
    rcm.clear_blade()
    print(at, "worst housing", round(worst[0], 1), worst[1:], "monitor margin", mworst)
