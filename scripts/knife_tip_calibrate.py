#!/usr/bin/env python3
"""One-time knife tip calibration: the wrist turns through a list of poses, you click the blade point in both images.

The arm itself does not move. The wrist is moved by the running wrist holder (it follows wrist_target.json).
Usage:  python3 scripts/knife_tip_calibrate.py POSES.json WRIST_TARGET.json [OUT_DIR]
Run it again with the same OUT_DIR to continue after an interruption.
"""
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sponge_dot_cut as s  # noqa: E402

sys.path.insert(0, str(Path(sys.argv[2]).resolve().parent))
import wrist_read  # noqa: E402  passive CAN read of the wrist angles

MAX_REPROJECTION_PX = 3.0


def wait_wrist(target, timeout=60.0):
    end, last = time.monotonic() + timeout, None
    while time.monotonic() < end:
        now = np.array(wrist_read.read()[0])
        if last is not None and np.abs(now - target).max() < 4.0 and np.abs(now - last).max() < 0.2:
            return now
        last = now
        time.sleep(0.5)
    raise RuntimeError(f"the wrist did not reach {target}: it reads {last}")


def main():
    poses = json.load(open(sys.argv[1]))
    target_file = Path(sys.argv[2])
    cfg = s.load_config()
    out = Path(sys.argv[3]) if len(sys.argv) > 3 else s.run_dir("tipcal")
    out.mkdir(parents=True, exist_ok=True)
    record = out / "samples.json"
    samples = json.loads(record.read_text()) if record.exists() else []
    stereo = s.Stereo(cfg["stereo_calibration"])
    registration = s.Registration(s.project_path(cfg["camera_to_robot"]))
    ros = s.Ros(cfg)
    try:
        for index, pose in enumerate(poses):
            if any(sample["index"] == index for sample in samples):
                continue
            print(f"\npose {index + 1}/{len(poses)}: turning the wrist to {pose} ...", flush=True)
            target_file.write_text(json.dumps(pose))
            wrist = wait_wrist(np.array(pose))
            time.sleep(1.0)
            dash = s.Dashboard(cfg["robot"]["ip"], cfg["robot"]["dashboard_port"], persistent=False)
            try:
                flange = dash.pose()
            finally:
                dash.close()
            while True:
                ros.spin(0.5)
                images = ros.stereo_pair()
                clicks = [s.click_points(images[side], [f"pose {index + 1}/{len(poses)}, {name} image: click the knife tip"])[0]
                          for side, name in enumerate(("left", "right"))]
                point, error = stereo.triangulate(*clicks)
                if error <= MAX_REPROJECTION_PX:
                    break
                print(f"  the two clicks disagree by {error:.1f} px: click this pose again")
            shift = flange[:3] - registration.flange(point)
            cv2.imwrite(str(out / f"pose{index:02d}_left.png"), images[0])
            cv2.imwrite(str(out / f"pose{index:02d}_right.png"), images[1])
            samples.append({"index": index, "wrist_target_deg": pose, "wrist_deg": wrist.tolist(), "flange_pose": flange.tolist(),
                            "left_px": clicks[0].tolist(), "right_px": clicks[1].tolist(), "reprojection_px": float(error),
                            "tip_camera_mm": point.tolist(), "flange_shift_mm": shift.tolist()})
            record.write_text(json.dumps(samples, indent=1))
            print(f"  saved: wrist {wrist.round(1).tolist()}, shift {shift.round(2).tolist()} mm, reprojection {error:.2f} px")
    finally:
        ros.close()
    print(f"\nall {len(samples)} poses clicked: {record}")


if __name__ == "__main__":
    main()
