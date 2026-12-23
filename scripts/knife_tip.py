#!/usr/bin/env python3
"""Knife tip without clicking: wrist angles for a cut direction, and the flange shift that puts the tip on the dot.

The shift is the instrument model (nova2scots/instrument.py) plus a small correction fitted to the one-time
calibration (scripts/knife_tip_calibrate.py): a constant and two harmonics of the blade azimuth for x and y, a
constant for z. Valid only for the blade-down poses the calibration covered (blade turned about the vertical).

  python3 scripts/knife_tip.py fit results/dot_cut/tipcal/samples.json     -> config/knife_tip.yaml
  python3 scripts/knife_tip.py show 30                                     -> wrist and shift for a cut toward 30 deg
"""
import math
import sys
from pathlib import Path

import numpy as np
import yaml
from scipy.optimize import least_squares

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from nova2scots import instrument as ins  # noqa: E402

CALIBRATION = ROOT / "config" / "knife_tip.yaml"
LIMITS = np.array([290.0, 62.0, 84.0])           # inside the instrument node's 300 / 65 / 87.5
REFERENCE_WRIST = [-39.5, -34.6, -33.9]          # blade down; the calibration poses are this one turned about z
REGISTRATION_WRIST = [-70.5, -16.6, -46.7]      # the wrist pose of the camera registration and of the force touch test
SHARP_EDGE = -1.0                                # the sharp edge is the -y4 side of the blade (cut of 2026-12-10 22:43)


def rpy_matrix(rpy_deg):
    rx, ry, rz = np.radians(rpy_deg)
    cx, sx, cy, sy, cz, sz = math.cos(rx), math.sin(rx), math.cos(ry), math.sin(ry), math.cos(rz), math.sin(rz)
    return (np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]) @ np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
            @ np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]]))


def rot_z(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])


class KnifeTip:
    def __init__(self, orientation_rpy_deg, calibration=CALIBRATION):
        params = yaml.safe_load(open(ROOT / "config" / "params.yaml"))
        self.geometry = ins.Geometry.from_config(params, "right")
        self.R0 = rpy_matrix(orientation_rpy_deg)
        self.coefficients = None
        if calibration and Path(calibration).exists():
            data = yaml.safe_load(open(calibration))
            if not np.allclose(data["orientation_rpy_deg"], orientation_rpy_deg, atol=0.5):
                raise RuntimeError("the knife tip calibration was made for another tool orientation")
            self.coefficients = np.array(data["coefficients"])
            self.info = data

    def fk(self, wrist_deg):
        r = np.radians(wrist_deg)
        g = self.geometry
        return self.R0 @ (ins.T01("right", g) @ ins.T12(r[0], g) @ ins.T23(r[1], g) @ ins.T34(r[2], g))[:3, :]

    def edge_azimuth(self, wrist_deg):
        """Horizontal direction (deg, robot base) the sharp edge faces."""
        edge = SHARP_EDGE * self.fk(wrist_deg)[:, 1]
        return math.degrees(math.atan2(edge[1], edge[0]))

    def blade_elevation(self, wrist_deg):
        return math.degrees(math.asin(float(np.clip(self.fk(wrist_deg)[2, 2], -1, 1))))

    def _design(self, wrist_deg):
        a = math.radians(self.edge_azimuth(wrist_deg))
        return np.array([1.0, math.cos(a), math.sin(a), math.cos(2 * a), math.sin(2 * a)])

    def shift(self, wrist_deg):
        """Flange target = registration target + shift, for this measured wrist pose."""
        if self.coefficients is None:
            raise RuntimeError(f"no knife tip calibration: {CALIBRATION}")
        return -self.fk(wrist_deg)[:, 3] + self._design(wrist_deg) @ self.coefficients

    def wrist_for(self, cut_azimuth_deg, near=None):
        """Wrist (roll, pitch, yaw) deg that turns the sharp edge to the cut direction, blade down as calibrated."""
        target = rot_z(cut_azimuth_deg - self.edge_azimuth(REFERENCE_WRIST)) @ self.fk(REFERENCE_WRIST)[:, :3]
        best = None
        seeds = [np.array(near if near is not None else REFERENCE_WRIST)] + [np.array([roll, pitch, yaw])
                 for roll in range(-180, 181, 60) for pitch in (-30, 30) for yaw in (-30, 30)]
        for seed in seeds:
            fit = least_squares(lambda w: (self.fk(w)[:, :3] - target).ravel(), seed, bounds=(-LIMITS, LIMITS))
            if fit.cost < 1e-8:
                wrist = fit.x.copy()
                wrist[0] = (wrist[0] + 180.0) % 360.0 - 180.0          # same pose, shortest roll
                if best is None or abs(wrist[0]) < abs(best[0]):
                    best = wrist
        if best is None:
            raise RuntimeError(f"no wrist pose turns the blade to {cut_azimuth_deg:.1f} deg")
        return best


def fit(samples_path):
    import json
    cfg = yaml.safe_load(open(ROOT / "config" / "dot_cut.yaml"))
    tip = KnifeTip(cfg["orientation_rpy_deg"], calibration=None)
    samples = json.load(open(samples_path))
    wrist = np.array([s["wrist_deg"] for s in samples])
    residual = np.array([s["flange_shift_mm"] for s in samples]) + np.array([tip.fk(w)[:, 3] for w in wrist])
    design = np.array([tip._design(w) for w in wrist])

    def solve(keep):
        c = np.linalg.lstsq(design[keep], residual[keep], rcond=None)[0]
        c[1:, 2] = 0.0                                   # z: the clicks are too noisy in depth (2-3 mm) to use:
        c[0, 2] = tip.fk(REGISTRATION_WRIST)[2, 3]       # model only, zero at the pose the sponge height was measured in
        return c

    everything = np.ones(len(samples), bool)
    errors = []
    for i in range(len(samples)):
        keep = everything.copy()
        keep[i] = False
        errors.append(design[i] @ solve(keep) - residual[i])
    errors = np.array(errors)
    xy = np.linalg.norm(errors[:, :2], axis=1)
    data = {"orientation_rpy_deg": cfg["orientation_rpy_deg"], "samples": str(samples_path), "poses": len(samples),
            "leave_one_out_xy_rms_mm": float(np.sqrt((xy ** 2).mean())), "leave_one_out_xy_max_mm": float(xy.max()),
            "click_z_scatter_rms_mm": float(residual[:, 2].std()),
            "coefficients": solve(everything).tolist()}
    CALIBRATION.write_text(yaml.safe_dump(data, sort_keys=False))
    print(f"{len(samples)} poses; left-out pose predicted to xy rms {data['leave_one_out_xy_rms_mm']:.2f} mm, "
          f"max {data['leave_one_out_xy_max_mm']:.2f} mm; z from the model (click z scatter {data['click_z_scatter_rms_mm']:.2f} mm)\nwritten: {CALIBRATION}")


if __name__ == "__main__":
    if sys.argv[1] == "fit":
        fit(sys.argv[2])
    else:
        cfg = yaml.safe_load(open(ROOT / "config" / "dot_cut.yaml"))
        tip = KnifeTip(cfg["orientation_rpy_deg"])
        wrist = tip.wrist_for(float(sys.argv[2]))
        print(f"cut toward {float(sys.argv[2]):.1f} deg: wrist {wrist.round(1).tolist()}, sharp edge faces "
              f"{tip.edge_azimuth(wrist):.1f} deg, blade elevation {tip.blade_elevation(wrist):.0f} deg, "
              f"flange shift {tip.shift(wrist).round(2).tolist()} mm")
