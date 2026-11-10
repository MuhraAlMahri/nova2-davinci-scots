#!/usr/bin/env python3
"""
Put the rendered scene next to photos of the real setup, to check the geometry by eye.

    python scripts/compare_photos.py --front ~/Downloads/front.jpg --top ~/Downloads/top.jpg
    -> results/sim/compare_front.png, compare_top.png (render | photo, same height)

Run scripts/show_scene.py --pose teleop first if the photos show the arms in the teleop start pose (the
default renders here use that pose too). Without a photo the render is shown next to an empty panel.
"""

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import nova2scots  # noqa: E402,F401
import cv2  # noqa: E402
from nova2scots import config  # noqa: E402
from nova2scots.mjscene import Scene  # noqa: E402
from nova2scots.render import Renderer, draw_labels  # noqa: E402


def panel(img, height):
    h, w = img.shape[:2]
    return cv2.resize(img, (int(round(w * height / h)), height), interpolation=cv2.INTER_AREA)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--front", help="photo taken from the front edge (operator side)")
    ap.add_argument("--top", help="photo taken from above")
    ap.add_argument("--out", default=str(config.ROOT / "results" / "sim"))
    args = ap.parse_args()
    cfg = config.load()
    scene = Scene(cfg)                                   # teleop start joints
    r = Renderer(scene, cfg.viewer.width, cfg.viewer.height)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    H = 720
    for view, photo in (("front", args.front), ("top", args.top)):
        render = r.render(view, labels=[f"model: {view}, teleop start pose"])[:, :, ::-1]
        if photo:
            img = cv2.imread(str(Path(photo).expanduser()))
            if img is None:
                raise SystemExit(f"cannot read {photo}")
            img = np.ascontiguousarray(panel(img, H)[:, :, ::-1])            # BGR -> RGB, contiguous for putText
            img = np.ascontiguousarray(draw_labels(img, [f"photo: {Path(photo).name}"])[:, :, ::-1])
        else:
            img = np.full((H, 540, 3), 235, np.uint8)
            cv2.putText(img, f"no --{view} photo given", (40, H // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (90, 90, 90), 2)
        both = np.hstack([panel(render, H), np.full((H, 8, 3), 255, np.uint8), panel(img, H)])
        cv2.imwrite(str(out / f"compare_{view}.png"), both)
        print(out / f"compare_{view}.png")
    r.close()


if __name__ == "__main__":
    main()
