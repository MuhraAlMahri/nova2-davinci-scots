#!/usr/bin/env python3
"""
Block 2: the simulation scene. Renders both Nova 2 + da Vinci arms, the sponge setup and the overlays, and
prints the clearances of the chosen pose.

    python scripts/show_scene.py                 # swap start pose -> results/sim/scene_*.png (+ contact sheet)
    python scripts/show_scene.py --pose teleop   # the teleop start joints instead
    python scripts/show_scene.py --interactive   # MuJoCo viewer window (mouse: rotate / zoom; keys 0-5: geom groups)
"""

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import nova2scots  # noqa: E402,F401  (sets the OpenGL backend before MuJoCo loads)
from nova2scots import config, geometry  # noqa: E402
from nova2scots.arm import Arm  # noqa: E402
from nova2scots.clearance import clearances  # noqa: E402
from nova2scots.mjscene import ARMS, Scene  # noqa: E402


def place(cfg, scene, pose):
    """Put both arms in the pose; returns the joints."""
    q = {}
    for a in ARMS:
        arm = Arm(cfg, a)
        if pose == "teleop":
            q[a] = arm.q_start
        else:
            target = np.array(cfg.tasks.swap[f"start_{a}"], float) - geometry.base_pose(cfg, a)[:3, 3]
            q[a] = arm.ik(target, arm.q_start)
            if q[a] is None:
                raise SystemExit(f"{a}: no IK for the swap start {cfg.tasks.swap[f'start_{a}']}")
        scene.set_arm(a, q[a])
    scene.forward()
    return q


def sanity(cfg):
    """The hand measurements of config sanity_checks vs the model in the teleop start pose."""
    sc = cfg.get("sanity_checks")
    if not sc:
        return
    s = Scene(cfg)                                           # teleop start joints (Scene default)
    tips = {a: s.tip(a) for a in ARMS}
    box = {a: s.data.xpos[s.inst_body[a]] / 1e-3 + s.data.xmat[s.inst_body[a]].reshape(3, 3)[:, 2]
           * np.mean(cfg.instrument.housing.z) for a in ARMS}
    rows = [("knife tip -> O", np.linalg.norm(tips["right"]), sc.knife_tip_to_O),
            ("gripper tip -> O", np.linalg.norm(tips["left"]), sc.gripper_tip_to_O),
            ("instrument boxes apart", np.linalg.norm(box["right"] - box["left"]), sc.housings_apart),
            ("exposed shaft, knife", np.linalg.norm(np.subtract(*s.shaft("right"))), sc.exposed_shaft),
            ("exposed shaft, gripper", np.linalg.norm(np.subtract(*s.shaft("left"))), sc.exposed_shaft)]
    print(f"sanity checks (teleop start pose; tolerance {sc.tolerance:.0f} mm):")
    for name, model, measured in rows:
        flag = "ok" if abs(model - measured) <= sc.tolerance else "MISMATCH"
        print(f"  {name:24s} model {model:6.1f} mm   measured {measured:6.1f} mm   {flag}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--pose", choices=("swap", "teleop"), default="swap")
    ap.add_argument("--interactive", action="store_true")
    ap.add_argument("--out", default=str(config.ROOT / "results" / "sim"))
    args = ap.parse_args()
    cfg = config.load()
    scene = Scene(cfg)
    q = place(cfg, scene, args.pose)
    print(f"arms: {'Dobot URDF meshes' if scene.has_meshes else 'simple links (run scripts/setup_assets.sh for the meshes)'}")
    for a in ARMS:
        print(f"  {a:5s} ({cfg.arms[a].instrument}): joints {np.round(q[a], 1).tolist()} deg, "
              f"tip {np.round(scene.tip(a), 1).tolist()} mm (world)")
    c = clearances(cfg, {a: scene.tip(a) for a in ARMS}, {a: scene.shaft(a) for a in ARMS})
    print(f"clearances: tip-tip {c['tip_tip']:.1f} mm, shaft-shaft {c['shaft_shaft']:.1f} mm, "
          f"shaft-pole right {c['shaft_pole']['right']:.1f} / left {c['shaft_pole']['left']:.1f} mm, "
          f"shaft-camera right {c['shaft_camera']['right']:.1f} / left {c['shaft_camera']['left']:.1f} mm")
    for a in ARMS:
        name, d = min(c["keepout"][a].items(), key=lambda kv: kv[1])
        print(f"  {a} tip: nearest keep-out '{name}' {d:.1f} mm (raw geometry; inflated by "
              f"{geometry.build_world(cfg, a).info['inflation']:.0f} mm for SCOTS)")
    sanity(cfg)
    tbd = config.tbd_entries()
    print(f"{len(tbd)} config values are placeholders (# TBD): python scripts/show_tbd.py")

    if args.interactive:
        import mujoco.viewer
        with mujoco.viewer.launch_passive(scene.model, scene.data) as v:
            for g in (3, 4, 5):
                v.opt.geomgroup[g] = 1
            while v.is_running():
                v.sync()
                import time
                time.sleep(0.05)
        return

    import cv2
    from nova2scots.render import Renderer
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    W, H = cfg.viewer.width, cfg.viewer.height
    r = Renderer(scene, W, H)
    shots = [("front", set(), "front: from the front edge (operator side), looking toward the camera pole"),
             ("top", set(), "top: x to the right (knife arm left, gripper arm right), back of the table up"),
             ("overview", set(), "overview"),
             ("overview_overlays", {"keepout", "zones", "workspace"},
              "overlays: inflated keep-outs (red), slow / sponge zone (green / blue), workspace (purple)"),
             ("setup", set(), "setup: sponge (orange 10 / yellow 20 mm) on 8 load cells, frame plate with open window"),
             ("setup_top", set(), "setup from above"),
             ("setup_overlays", {"keepout", "zones"}, "setup with inflated keep-outs and zones"),
             ("depth_camera", set(), "depth camera view")]
    images = []
    for name, overlays, title in shots:
        img = r.render(name.replace("_overlays", ""), overlays=overlays,
                       labels=[title, "right = knife (red tip), left = gripper (blue tip)"])
        cv2.imwrite(str(out / f"scene_{name}.png"), img[:, :, ::-1])
        images.append(cv2.resize(img, (W // 2, H // 2), interpolation=cv2.INTER_AREA))
    sheet = np.vstack([np.hstack(images[i:i + 2]) for i in range(0, len(images), 2)])
    cv2.imwrite(str(out / "scene_sheet.png"), sheet[:, :, ::-1])
    r.close()
    print(f"images: {out}/scene_*.png, contact sheet {out / 'scene_sheet.png'}")


if __name__ == "__main__":
    main()
