"""
Synthesize and check the RCM task setup (task_setups/rcm/params_rcm.yaml): each tool pivots about one fixed point (its
insertion point) and its sideways translation there stays within rcm.lateral_max (5 mm).

    .venv/bin/python task_setups/rcm/check_rcm.py              # numpy synthesis + checks
    .venv/bin/python task_setups/rcm/check_rcm.py --pfaces     # the common specifications through pFaces as well

Checks:
  lateral        the specification: the controller of the shaft's sideways offset l at the pivot. Every corner of
                 every certified cell within 5 mm; closed loop with the disturbance near its bound stays within 5 mm
  tip (per arm)  the main tasks' tip controller with the reach keep-outs of the pivoting tool: a sample of certified
                 cells is reached with the shaft through the pivot (IK, singularity limits), offset at the pivot ~ 0
  together (per arm)  random certified tip moves AND lateral corrections with disturbance on both; at every step the
                 joints are solved with the shaft through port + l, and the offset measured from the joints (forward
                 kinematics) must be <= 5 mm
Writes results/task_setups/rcm/check.json. Exits 1 if a check fails.
"""

import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from nova2scots import config, rcm, synthesis                  # noqa: E402
from nova2scots.controller import SafetyController             # noqa: E402
from nova2scots.geometry import arm_offset                     # noqa: E402

HERE = Path(__file__).resolve().parent
OUT = config.ROOT / "results" / "task_setups" / "rcm"
CORNERS = np.array([[a, b, c] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)], float)


def nearest(inputs, allowed_row, u):
    """The certified input nearest u (the safety filter)."""
    cand = inputs[allowed_row]
    return cand[np.argmin(np.linalg.norm(cand - u, axis=1))]


def lateral_cell(L, l):
    k = np.floor(np.asarray(l) / L.eta + 0.5).astype(int) + L.k
    if np.any(k < 0) or np.any(k >= L.n):
        return None
    return int(k[0] + L.n * k[1])


def check_lateral(cfg, L, allowed, domain, steps, runs, seed=1):
    rng = np.random.default_rng(seed)
    corners = np.array([[a, b] for a in (-1, 1) for b in (-1, 1)], float) * L.eta / 2.0
    corners_ok = all(bool((np.linalg.norm(L.centers[domain] + c, axis=1) <= L.radius + 1e-9).all()) for c in corners)
    worst = 0.0
    for _ in range(runs):
        l = np.zeros(2)
        for _ in range(steps):
            c = lateral_cell(L, l)
            if c is None or not domain[c]:
                return corners_ok, None
            v = nearest(L.inputs, allowed[c], -5.0 * l)            # nominal: back to the port at 5 /s
            w = rng.choice([-1.0, 1.0], 2) * L.w_max * rng.uniform(0.5, 1.0, 2)   # mostly near the bound
            for _ in range(10):
                l = l + (v + w) * L.delta / 10.0
                worst = max(worst, float(np.linalg.norm(l)))
    return corners_ok, worst


def check_tip(cfg, pr, ctrl, sample=400, seed=3):
    """A sample of certified cells: reached with the shaft through the pivot, and the shaft then at the pivot."""
    pv, A = pr.rcm, pr.rcm.arm_model
    rng = np.random.default_rng(seed)
    cells = rng.choice(np.flatnonzero(ctrl.domain), min(sample, int(ctrl.domain.sum())), replace=False)
    bad, worst = 0, 0.0
    for c in cells:
        p = ctrl.center(c)
        q = pv.ik(p, pv.seed_near(p))                            # from the nearest reachable sample of the reach sweep
        if q is None or not A.singularity_ok(q):
            bad += 1
            continue
        worst = max(worst, float(np.linalg.norm(pv.lateral(q))))
    t = np.linalg.norm(pr.centers().astype(float)[ctrl.domain] - pv.port, axis=1)
    return {"domain_cells": int(ctrl.domain.sum()), "sampled": len(cells), "ik_failed": bad,
            "shaft_offset_at_pivot_when_pivoting_mm": round(worst, 6),
            "tip_to_pivot_mm": [round(float(t.min()), 1), round(float(t.max()), 1)],
            "reach_boxes": pr.world.info.get("reach_boxes"), "reachable_fraction": round(pr.world.info.get("reach_safe_fraction"), 3)}


def together(cfg, pr, ctrl, L, lat_allowed, lat_domain, steps, seed=2):
    """Tip and pivot together on the arm model: certified moves with disturbance; offset measured from the joints."""
    rng = np.random.default_rng(seed)
    pv, A = pr.rcm, pr.rcm.arm_model
    dom = np.flatnonzero(ctrl.domain)
    centers = pr.centers().astype(float)
    home = pv.port + 60.0 * pv.d0
    p = centers[dom[np.argmin(np.linalg.norm(centers[dom] - home, axis=1))]].copy()
    l = np.zeros(2)
    q = pv.ik(p, pv.seed_near(p))
    w_tip, dt = float(cfg.model.w_max), float(cfg.timing.delta)
    worst, ik_fail, path, turn = 0.0, 0, 0.0, 0.0
    target = p
    for k in range(steps):
        if k % 50 == 0:                                          # a new tip goal in the domain every 5 s
            target = centers[rng.choice(dom)]
        u = ctrl.safe_inputs(p)
        c = lateral_cell(L, l)
        if not len(u) or c is None or not lat_domain[c]:
            return None
        u = u[np.argmin(np.linalg.norm(u - np.clip(2.0 * (target - p), -30, 30), axis=1))]
        v = nearest(L.inputs, lat_allowed[c], -5.0 * l)
        step = dt * (u + rng.uniform(-w_tip, w_tip, 3))
        p, path = p + step, path + float(np.linalg.norm(step))
        l = l + dt * (v + rng.choice([-1.0, 1.0], 2) * L.w_max * rng.uniform(0.5, 1.0, 2))
        q_new = pv.ik(p, q, lateral=l)
        if q_new is None:
            ik_fail += 1
            continue
        q = q_new
        worst = max(worst, float(np.linalg.norm(pv.lateral(q))))  # measured on the arm: shaft crossing minus port
        d = pv.shaft_line(q)[1]
        turn = max(turn, float(np.degrees(np.arccos(np.clip(d @ pv.d0, -1, 1)))))
    return {"steps": steps, "worst_offset_at_pivot_mm": round(worst, 3), "ik_failed": ik_fail,
            "tip_path_mm": round(path, 0), "largest_tool_turn_deg": round(turn, 1)}


def run_pfaces(L, out):
    out.mkdir(parents=True, exist_ok=True)
    (out / "lateral.h").write_text(L.header())
    (out / "lateral.cfg").write_text(L.common_spec("lateral", out / "lateral.h"))
    raw = out / "lateral.raw"
    raw.unlink(missing_ok=True)
    r = subprocess.run([str(synthesis.PFACES), "-G", "-d", "1", "-k", f"{synthesis.VARIANT}@{synthesis.KERNEL}",
                        "-cfg", "lateral.cfg", "-p"], cwd=out, capture_output=True, text=True, timeout=600)
    if r.returncode != 0 or not raw.exists():
        raise RuntimeError("pFaces failed on the lateral specification:\n" + (r.stdout + r.stderr)[-2000:])
    _, flags = synthesis.read_raw(raw)
    n = L.n * L.n
    return [synthesis.controller_from_flags(flags[i * n:(i + 1) * n])[0] for i in range(2)]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--setup", default=str(HERE / "params_rcm.yaml"))
    ap.add_argument("--pfaces", action="store_true")
    ap.add_argument("--steps", type=int, default=600)
    ap.add_argument("--runs", type=int, default=20)
    args = ap.parse_args()
    cfg = config.load_setup(args.setup)
    out = {"setup": str(Path(args.setup).relative_to(config.ROOT)), "lateral_max": cfg.rcm.lateral_max,
           "allowance": cfg.rcm.get("allowance", 0.0), "arms": {}}
    ok = True

    # ---- the specification: sideways offset at the pivot <= 5 mm
    L = rcm.Lateral(cfg)
    lat_allowed, lat_domain, it = L.synthesize()
    corners_ok, worst = check_lateral(cfg, L, lat_allowed, lat_domain, args.steps, args.runs)
    out["lateral"] = {"cells": L.n * L.n, "cells_inside_disc": int(L.inside.sum()), "domain_cells": int(lat_domain.sum()),
                      "iterations": it, "largest_certified_offset_mm": round(float(np.linalg.norm(L.centers[lat_domain], axis=1).max()), 3),
                      "corners_ok": corners_ok, "closed_loop_worst_mm": None if worst is None else round(worst, 3),
                      "disturbance_mm_s": L.w_max}
    print(f"lateral: grid {L.n} x {L.n} cells of {L.eta} mm, {len(L.inputs)} inputs; disturbance {L.w_max} mm/s per axis")
    print(f"  {int(lat_domain.sum())} certified cells, offsets up to {out['lateral']['largest_certified_offset_mm']} mm; "
          f"every corner within {L.radius:g} mm: {corners_ok}")
    print(f"  closed loop ({args.runs} x {args.steps} steps, disturbance near its bound): offset at most "
          f"{'LEFT THE DOMAIN' if worst is None else f'{worst:.2f} mm'}")
    ok &= corners_ok and worst is not None and worst <= L.radius
    if args.pfaces and synthesis.pfaces_available():
        sl = run_pfaces(L, OUT / "pfaces")
        out["lateral"]["pfaces_equals_numpy"] = all(np.array_equal(s, lat_allowed) for s in sl)
        ok &= out["lateral"]["pfaces_equals_numpy"]

    # ---- the tip controllers (main tasks' specification, reach of the pivoting tool), per arm
    problems = {a: synthesis.Problem(cfg, a) for a in synthesis.REACH_ARMS}
    slices = {}
    if args.pfaces and synthesis.pfaces_available():
        slices, _ = synthesis.run_pfaces_common(problems, OUT / "pfaces")
    elif args.pfaces:
        print("pFaces is not installed here: --pfaces skipped")
    for arm, pr in problems.items():
        pv = pr.rcm
        t0 = time.monotonic()
        allowed, domain, iterations, _ = synthesis.reference_synthesis(pr)
        ctrl = SafetyController.from_problem(pr, allowed)
        del allowed
        rec = check_tip(cfg, pr, ctrl)
        rec["port_world"] = np.round(pv.port - arm_offset(cfg, arm), 1).tolist()
        if arm in slices:
            rec["pfaces_equals_numpy"] = bool(np.array_equal(slices[arm], ctrl.allowed))
            ok &= rec["pfaces_equals_numpy"]
        print(f"\n{arm}: pivot (world) {rec['port_world']}")
        print(f"  tip grid {pr.steps.tolist()} of {float(pr.eta[0])} mm: {rec['domain_cells']} certified cells "
              f"({iterations} iterations, {time.monotonic() - t0:.0f} s), tip {rec['tip_to_pivot_mm'][0]} to "
              f"{rec['tip_to_pivot_mm'][1]} mm from the pivot; arm reaches {100 * rec['reachable_fraction']:.0f} % of the "
              f"workspace with the shaft through the pivot")
        print(f"  {rec['sampled']} certified cells sampled: {rec['sampled'] - rec['ik_failed']} reached with the shaft through "
              f"the pivot, shaft offset there {rec['shaft_offset_at_pivot_when_pivoting_mm']:.4f} mm")
        tog = together(cfg, pr, ctrl, L, lat_allowed, lat_domain, args.steps)
        rec["together"] = tog
        if tog is None:
            print("  together: LEFT A DOMAIN")
            ok = False
        else:
            print(f"  together ({tog['steps']} steps, tip and pivot both disturbed, offset measured from the joints): at most "
                  f"{tog['worst_offset_at_pivot_mm']:.2f} mm sideways at the pivot, while the tip travelled {tog['tip_path_mm']:.0f} mm "
                  f"and the tool turned up to {tog['largest_tool_turn_deg']} deg; {tog['ik_failed']} steps without IK")
            ok &= tog["worst_offset_at_pivot_mm"] <= L.radius and tog["ik_failed"] == 0
        ok &= rec["ik_failed"] == 0 and rec["domain_cells"] > 0
        out["arms"][arm] = rec
        del ctrl
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "check.json").write_text(json.dumps(out, indent=2, default=lambda o: o.item() if hasattr(o, "item") else str(o)))
    print(f"\n{'PASS' if ok else 'FAIL'}  (results/task_setups/rcm/check.json)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
