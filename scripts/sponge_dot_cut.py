#!/usr/bin/env python3
"""
Cut the sponge along the line between its two red dots (RIGHT arm, knife), as recorded on 2026-12-07.

The stereo camera finds the two dots, the camera -> robot registration turns them into flange targets, and
the arm repeats the recorded cut there: above the first dot, down to z 553, plunge to z 542 (10 mm below
the sponge top = ~5 mm cut), straight to the second dot, up to z 560. The tool orientation never changes.
Every move runs at SpeedFactor 1 % (config/dot_cut.yaml).

    python3 scripts/sponge_dot_cut.py detect              # find the dots; nothing moves, the robot is not needed
    python3 scripts/sponge_dot_cut.py refine              # check stereo 2.yaml against the cameras as they are now
    python3 scripts/sponge_dot_cut.py register            # once: camera -> robot, by clicking the knife tip (reads the pose only)
    python3 scripts/sponge_dot_cut.py cut                 # plan and print the cut; nothing moves
    python3 scripts/sponge_dot_cut.py cut --execute       # THE REAL ARM (typed confirmation)

Run with the system python after sourcing ROS 2 (rclpy, cv2), not the .venv. `cut --execute` needs the right
arm enabled and its command server (or rt driver) running, i.e. /nova2_right/move_pose_rpy served.
Offline: --images LEFT RIGHT reads two image files instead of the camera topics.
"""

import argparse
import json
import math
import os
import socket
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
CONFIG = ROOT / "config" / "dot_cut.yaml"
CONFIRM = "cut the sponge"


# ----------------------------------------------------------------------------------------- config

def load_config(path=CONFIG):
    with open(path, encoding="utf-8") as stream:
        cfg = yaml.safe_load(stream)
    cfg["stereo_calibration"] = str(project_path(cfg["stereo_calibration"]))
    robots = os.environ.get("NOVA2_ROBOTS")
    if robots:
        with open(robots, encoding="utf-8") as stream:
            cfg["robot"]["ip"] = yaml.safe_load(stream)["arms"]["right"]["ip"]
    return cfg


def project_path(text):
    path = Path(text)
    return path if path.is_absolute() else ROOT / path


# ----------------------------------------------------------------------------------------- stereo

class Stereo:
    """The calibrated pair. Points are in the LEFT camera frame, mm (x right, y down, z forward)."""

    def __init__(self, path):
        with open(path, encoding="utf-8") as stream:
            data = yaml.safe_load(stream)
        self.size = tuple(data["image_size"])
        self.K = [np.array(data[s]["K"], float) for s in ("left", "right")]
        self.D = [np.array(data[s]["D"], float) for s in ("left", "right")]
        self.R = np.array(data["R"], float)                      # x_right = R x_left + T
        self.T = np.array(data["T"], float) * 1000.0             # the file is in metres
        baseline = float(data.get("baseline_mm", np.linalg.norm(self.T)))
        if abs(np.linalg.norm(self.T) - baseline) > 0.5:
            raise ValueError(f"{path}: |T| = {np.linalg.norm(self.T):.2f} mm does not match baseline_mm {baseline:.2f}")
        self.P = [np.hstack([np.eye(3), np.zeros((3, 1))]), np.hstack([self.R, self.T.reshape(3, 1)])]

    def normalized(self, side, pixel):
        point = np.array(pixel, float).reshape(1, 1, 2)
        return cv2.undistortPoints(point, self.K[side], self.D[side]).reshape(2)

    def project(self, side, point):
        rvec = cv2.Rodrigues(np.eye(3) if side == 0 else self.R)[0]
        tvec = np.zeros(3) if side == 0 else self.T
        return cv2.projectPoints(np.array(point, float).reshape(1, 3), rvec, tvec, self.K[side], self.D[side])[0].reshape(2)

    def triangulate(self, left_px, right_px):
        """-> (point in the left camera frame [mm], worst reprojection error [px])."""
        a, b = self.normalized(0, left_px), self.normalized(1, right_px)
        h = cv2.triangulatePoints(self.P[0], self.P[1], a.reshape(2, 1), b.reshape(2, 1)).reshape(4)
        point = h[:3] / h[3]
        error = max(np.linalg.norm(self.project(0, point) - left_px), np.linalg.norm(self.project(1, point) - right_px))
        return point, float(error)


# ----------------------------------------------------------------------------------------- red dots

def red_mask(image, d):
    hsv = cv2.cvtColor(cv2.GaussianBlur(image, (5, 5), 0), cv2.COLOR_BGR2HSV)
    low = cv2.inRange(hsv, (0, d["sat_min"], d["val_min"]), (d["hue_low_max"], 255, 255))
    high = cv2.inRange(hsv, (d["hue_high_min"], d["sat_min"], d["val_min"]), (179, 255, 255))
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    return cv2.morphologyEx(cv2.morphologyEx(low | high, cv2.MORPH_OPEN, kernel), cv2.MORPH_CLOSE, kernel)


def red_blobs(image, d, roi=None):
    """Round red blobs, best first: [{'center': (x, y), 'area', 'circularity'}]."""
    mask = red_mask(image, d)
    if roi is not None:
        x, y, w, h = roi
        keep = np.zeros_like(mask)
        keep[y:y + h, x:x + w] = 255
        mask &= keep
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    blobs = []
    for contour in contours:
        area = cv2.contourArea(contour)
        perimeter = cv2.arcLength(contour, True)
        if not d["area_px"][0] <= area <= d["area_px"][1] or perimeter == 0:
            continue
        circularity = 4 * math.pi * area / perimeter ** 2
        if circularity < d["min_circularity"]:
            continue
        m = cv2.moments(contour)
        blobs.append({"center": np.array([m["m10"] / m["m00"], m["m01"] / m["m00"]]),
                      "area": float(area), "circularity": float(circularity)})
    return sorted(blobs, key=lambda b: -b["area"] * b["circularity"])


def nearest_blob(blobs, pixel, radius=60.0):
    best = min(blobs, key=lambda b: np.linalg.norm(b["center"] - pixel), default=None)
    if best is None or np.linalg.norm(best["center"] - pixel) > radius:
        return None
    return best


def dark_dot_near(image, pixel, d, half=45):
    """Centre of the dark mark (black marker dot) around a clicked pixel, or None: Otsu threshold of a small window."""
    x0, y0 = int(max(pixel[0] - half, 0)), int(max(pixel[1] - half, 0))
    window = cv2.GaussianBlur(cv2.cvtColor(image[y0:y0 + 2 * half, x0:x0 + 2 * half], cv2.COLOR_BGR2GRAY), (5, 5), 0)
    level, mask = cv2.threshold(window, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    if float(window[mask == 0].mean()) - float(window[mask > 0].mean()) < 35:      # no clear dark mark here
        return None
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
    count, _, stats, centers = cv2.connectedComponentsWithStats(mask)
    best = None
    for i in range(1, count):
        x, y, w, h, area = stats[i]
        touches = x == 0 or y == 0 or x + w == mask.shape[1] or y + h == mask.shape[0]
        distance = np.linalg.norm(centers[i] + (x0, y0) - pixel)
        if d["area_px"][0] <= area <= d["area_px"][1] and not touches and distance < 25 and (best is None or distance < best[0]):
            best = (distance, centers[i] + (x0, y0))
    return None if best is None else np.array(best[1], float)


def match_dots(stereo, left, right, d):
    """Two dots per image -> the pairing that triangulates best: [(left_px, right_px, point_mm, error_px)] x 2."""
    options = []
    for order in ((0, 1), (1, 0)):
        pairs = [(left[i], right[j]) + stereo.triangulate(left[i], right[j]) for i, j in zip((0, 1), order)]
        ok = all(d["depth_mm"][0] <= p[2][2] <= d["depth_mm"][1] and p[3] <= d["max_reprojection_px"] for p in pairs)
        same_order = (left[0][0] - left[1][0]) * (right[order[0]][0] - right[order[1]][0]) >= 0
        options.append((ok, pairs, max(p[3] for p in pairs), same_order))
    valid = [o for o in options if o[0]]
    if not valid:
        worst = min(o[2] for o in options)
        raise RuntimeError("the dots found in the left and right image do not triangulate to one pair of points "
                           f"(best reprojection error {worst:.1f} px, limit {d['max_reprojection_px']}): "
                           "different blobs were picked in the two images. Use --click or --roi-left/--roi-right.")
    if len(valid) == 2:      # dots along the baseline: both pairings fit the epipolar lines; keep the image order
        valid.sort(key=lambda o: (not o[3], o[2]))
    return valid[0][1]


def find_dots(stereo, images, d, rois=(None, None), click=False):
    """-> the two matched dots and the candidate blobs of each image."""
    blobs = [red_blobs(image, d, roi) for image, roi in zip(images, rois)]
    picked = []
    for side, name in enumerate(("left", "right")):
        if click:
            clicks = click_points(images[side], [f"{name} image: click red dot {i + 1}" for i in range(2)], blobs[side])
            chosen = []
            for pixel in clicks:
                blob = nearest_blob(blobs[side], pixel, 25.0)
                dark = None if blob is not None else dark_dot_near(images[side], pixel, d)
                chosen.append(blob["center"] if blob is not None else dark if dark is not None else np.array(pixel, float))
            picked.append(chosen)
        else:
            if len(blobs[side]) < 2:
                raise RuntimeError(f"{name} image: {len(blobs[side])} red dot(s) found, 2 needed. Check the lighting and "
                                   "the detect: thresholds in config/dot_cut.yaml, or use --click.")
            picked.append([b["center"] for b in blobs[side][:2]])
    return match_dots(stereo, picked[0], picked[1], d), blobs


def annotate(images, dots, blobs, labels=("A", "B")):
    views = []
    for side, image in enumerate(images):
        view = image.copy()
        for blob in blobs[side]:
            cv2.circle(view, tuple(int(round(v)) for v in blob["center"]), 14, (0, 255, 255), 1)
        for dot, label in zip(dots, labels):
            center = tuple(int(round(v)) for v in dot[side])
            cv2.drawMarker(view, center, (0, 255, 0), cv2.MARKER_CROSS, 40, 2)
            cv2.putText(view, label, (center[0] + 18, center[1] - 18), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0), 3)
        if len(dots) == 2:
            cv2.line(view, tuple(int(round(v)) for v in dots[0][side]), tuple(int(round(v)) for v in dots[1][side]),
                     (0, 255, 0), 1)
        cv2.putText(view, ("left", "right")[side], (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.5, (255, 255, 255), 3)
        views.append(view)
    return np.hstack(views)


# ----------------------------------------------------------------------------------------- clicking

def click_points(image, prompts, blobs=()):
    """One click per prompt on a fitted view, refined on a 4x zoom of the clicked area. -> [(x, y)] full-res."""
    points = []
    for prompt in prompts:
        coarse = _one_click(image, prompt + "  (overview)", 1280.0 / image.shape[1], (0, 0), blobs, points)
        half = 80
        x0 = int(min(max(coarse[0] - half, 0), image.shape[1] - 2 * half))
        y0 = int(min(max(coarse[1] - half, 0), image.shape[0] - 2 * half))
        fine = _one_click(image[y0:y0 + 2 * half, x0:x0 + 2 * half], prompt + "  (zoom: click exactly)", 5.0, (x0, y0), (), ())
        points.append(fine)
    cv2.destroyAllWindows()
    cv2.waitKey(1)
    return points


def _one_click(image, title, scale, origin, blobs, done):
    view = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC if scale > 1 else cv2.INTER_AREA)
    for blob in blobs:
        cv2.circle(view, tuple(int(round(v * scale)) for v in blob["center"]), 12, (0, 255, 255), 1)
    for point in done:
        cv2.drawMarker(view, tuple(int(round(v * scale)) for v in point), (0, 255, 0), cv2.MARKER_CROSS, 20, 2)
    clicked = []
    window = "sponge_dot_cut"
    cv2.namedWindow(window)
    cv2.setWindowTitle(window, title + "   [Esc = abort]")
    cv2.setMouseCallback(window, lambda event, x, y, *_: clicked.append((x, y)) if event == cv2.EVENT_LBUTTONDOWN else None)
    cv2.imshow(window, view)
    while not clicked:
        if cv2.waitKey(20) == 27:
            cv2.destroyAllWindows()
            raise SystemExit("aborted")
    return np.array([clicked[0][0] / scale + origin[0], clicked[0][1] / scale + origin[1]])


# ----------------------------------------------------------------------------------------- registration

def kabsch(A, B):
    """R, t minimizing |R a + t - b| over the rows of A, B."""
    ca, cb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return R, cb - R @ ca


class Registration:
    """flange target [mm, right base] = R @ point [mm, left camera] + t, valid for ONE held tool orientation and
    instrument wrist pose: t contains the flange -> knife tip offset."""

    def __init__(self, path):
        if not Path(path).exists():
            raise SystemExit(f"{path} is missing: the camera is not registered to the robot yet. "
                             "Run  python3 scripts/sponge_dot_cut.py register  first.")
        with open(path, encoding="utf-8") as stream:
            data = yaml.safe_load(stream)
        self.R, self.t = np.array(data["R"], float), np.array(data["t"], float)
        self.rpy = np.array(data["orientation_rpy_deg"], float)
        self.rms, self.coplanar = float(data["rms_mm"]), bool(data.get("coplanar", False))
        self.stereo_created = data.get("stereo_created")

    def flange(self, point):
        return self.R @ np.asarray(point, float) + self.t


def fit_registration(cam, flange):
    cam, flange = np.asarray(cam, float), np.asarray(flange, float)
    spread = np.linalg.svd(cam - cam.mean(0), compute_uv=False)
    if len(cam) < 3 or spread[1] < 8.0:
        raise RuntimeError("the samples are (almost) on one line: move the tip sideways as well, at least 3 samples "
                           "that form a triangle with sides of 2 cm or more")
    if len(cam) >= 6 and spread[2] >= 4.0:
        # Affine map (12 numbers): it also absorbs the depth scale error of a stereo calibration that is slightly off.
        # The residual reported is the leave-one-out error: each sample predicted from the others.
        solve = lambda c, f: np.linalg.lstsq(np.hstack([c, np.ones((len(c), 1))]), f, rcond=None)[0]
        M = solve(cam, flange)
        keep = lambda i: np.arange(len(cam)) != i
        residual = np.array([np.linalg.norm(np.append(cam[i], 1.0) @ solve(cam[keep(i)], flange[keep(i)]) - flange[i])
                             for i in range(len(cam))])
        return M[:3].T, M[3], residual, False, "affine"
    R, t = kabsch(cam, flange)
    residual = np.linalg.norm(cam @ R.T + t - flange, axis=1)
    return R, t, residual, bool(len(cam) < 4 or spread[2] < 4.0), "rigid"


def refine_stereo(stereo, images):
    """Small rotation of the right camera that puts matched image features back on their epipolar lines.
    -> (corrected R, error before [px], error after [px], number of matches). The baseline T is kept."""
    from scipy.optimize import least_squares
    grey = [cv2.cvtColor(i, cv2.COLOR_BGR2GRAY) for i in images]
    sift = cv2.SIFT_create(6000)
    (k1, d1), (k2, d2) = (sift.detectAndCompute(g, None) for g in grey)
    good = [a for a, b in cv2.BFMatcher().knnMatch(d1, d2, k=2) if a.distance < 0.6 * b.distance]
    p1, p2 = np.array([k1[m.queryIdx].pt for m in good]), np.array([k2[m.trainIdx].pt for m in good])
    if len(p1) < 60:
        raise RuntimeError(f"only {len(p1)} matched features between the two images: not enough to check the calibration")
    inlier = cv2.findFundamentalMat(p1, p2, cv2.FM_RANSAC, 1.5)[1].ravel() == 1
    n1 = np.hstack([cv2.undistortPoints(p1[inlier].reshape(-1, 1, 2), stereo.K[0], stereo.D[0]).reshape(-1, 2), np.ones((inlier.sum(), 1))])
    n2 = np.hstack([cv2.undistortPoints(p2[inlier].reshape(-1, 1, 2), stereo.K[1], stereo.D[1]).reshape(-1, 2), np.ones((inlier.sum(), 1))])
    t = stereo.T
    cross = np.array([[0, -t[2], t[1]], [t[2], 0, -t[0]], [-t[1], t[0], 0]])

    def error(w):                         # signed distance to the epipolar line in the right image, px
        lines = n1 @ (cross @ cv2.Rodrigues(np.asarray(w, float))[0] @ stereo.R).T
        return np.sum(lines * n2, axis=1) / np.linalg.norm(lines[:, :2], axis=1) * stereo.K[1][1, 1]

    # The convergence angle is not visible in a flat scene: a weak pull toward "no change" keeps the file's value.
    fit = least_squares(lambda w: np.append(error(w), np.degrees(w) * 2.0), np.zeros(3), loss="soft_l1", f_scale=2.0)
    rms = lambda e: float(np.sqrt(np.mean(e ** 2)))
    return cv2.Rodrigues(fit.x)[0] @ stereo.R, rms(error(np.zeros(3))), rms(error(fit.x)), int(inlier.sum()), np.degrees(fit.x)


# ----------------------------------------------------------------------------------------- plan

def rpy_matrix(rpy_deg):
    rx, ry, rz = np.radians(rpy_deg)
    cx, sx, cy, sy, cz, sz = math.cos(rx), math.sin(rx), math.cos(ry), math.sin(ry), math.cos(rz), math.sin(rz)
    return (np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]) @ np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
            @ np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]]))


def rotation_angle_deg(rpy_a, rpy_b):
    R = rpy_matrix(rpy_a).T @ rpy_matrix(rpy_b)
    return math.degrees(math.acos(min(1.0, max(-1.0, (np.trace(R) - 1) / 2))))


def plan_cut(cfg, targets, start_pose=None):
    """targets: the two dots as flange positions (camera -> robot). -> plan dict; raises on any broken limit."""
    z, cut, guard = cfg["z"], cfg["cut"], cfg["guard"]
    a, b = (np.array(t, float) for t in targets)
    azimuth = math.radians(cut["sharp_edge_azimuth_deg"])
    edge = np.array([math.cos(azimuth), math.sin(azimuth)])       # the way the sharp edge faces, base frame xy
    if np.dot(b[:2] - a[:2], edge) < 0:
        a, b = b, a                              # the dot order that makes the sharp edge lead
    camera_surface = float((a[2] + b[2]) / 2)
    if z["source"] == "camera":
        surface = camera_surface
    elif z["source"] == "recorded":
        surface = float(z["surface"])
        if abs(camera_surface - surface) > z["camera_surface_tolerance"]:
            raise RuntimeError(f"the camera puts the dots at flange z {camera_surface:.1f}, the recorded sponge top is "
                               f"{surface:.1f} (tolerance {z['camera_surface_tolerance']} mm): the sponge height changed, "
                               "a detection is wrong or the registration is off. Nothing was commanded.")
    else:
        raise ValueError("z.source must be recorded or camera")
    z_approach, z_cut, z_retract = surface + z["approach_clearance"], surface - z["plunge_mm"], float(z["retract"])
    if z_cut < z["floor"]:
        raise RuntimeError(f"cut height {z_cut:.1f} is below the floor {z['floor']}")
    if z_retract < z_approach + 2.0:
        raise RuntimeError(f"retract height {z_retract} is not above the approach height {z_approach:.1f}")
    for name, p in (("first", a), ("second", b)):
        if not (guard["x"][0] <= p[0] <= guard["x"][1] and guard["y"][0] <= p[1] <= guard["y"][1]):
            raise RuntimeError(f"{name} dot at flange x {p[0]:.1f}, y {p[1]:.1f} is outside the guard box "
                               f"x {guard['x']}, y {guard['y']} (config/dot_cut.yaml)")
    line = b[:2] - a[:2]
    length = float(np.linalg.norm(line))
    if not cut["min_length_mm"] <= length <= cut["max_length_mm"]:
        raise RuntimeError(f"the dots are {length:.1f} mm apart, allowed {cut['min_length_mm']}..{cut['max_length_mm']}")
    angle = math.degrees(math.acos(min(1.0, float(np.dot(line, edge)) / length)))
    if angle > cut["max_angle_from_edge_deg"]:
        raise RuntimeError(f"the line between the dots is turned {angle:.1f} deg from the way the sharp edge faces "
                           f"(azimuth {cut['sharp_edge_azimuth_deg']} deg in the base frame; limit "
                           f"{cut['max_angle_from_edge_deg']}): the blade would be dragged sideways. Turn the sponge so the "
                           "dots line up with the blade, or raise cut.max_angle_from_edge_deg if that is intended.")
    rpy = list(cfg["orientation_rpy_deg"])
    pose = lambda x, y, zz: [float(x), float(y), float(zz)] + rpy
    steps = []
    if start_pose is not None:
        start = np.array(start_pose[:3], float)
        travel = float(np.linalg.norm(a[:2] - start[:2]))
        if travel > guard["max_travel_mm"]:
            raise RuntimeError(f"the arm is {travel:.0f} mm (xy) from the first dot, limit {guard['max_travel_mm']}: "
                               "bring it closer first")
        z_travel = max(start[2], z_retract)
        if start[2] < z_retract - 0.2:
            steps.append(("lift", pose(start[0], start[1], z_travel), 0.0))
        steps.append(("above first dot", pose(a[0], a[1], z_travel), 0.0))
    else:
        steps.append(("above first dot", pose(a[0], a[1], z_retract), 0.0))
    steps += [("approach", pose(a[0], a[1], z_approach), 0.0),
              ("plunge", pose(a[0], a[1], z_cut), float(cut["dwell_s"])),
              ("cut", pose(b[0], b[1], z_cut), float(cut["dwell_s"])),
              ("retract", pose(b[0], b[1], z_retract), 0.0)]
    return {"first": a.tolist(), "second": b.tolist(), "length_mm": length, "angle_from_edge_deg": angle,
            "surface_z": surface, "camera_surface_z": camera_surface, "z_approach": z_approach, "z_cut": z_cut,
            "z_retract": z_retract, "steps": [{"name": n, "pose": p, "dwell_s": d} for n, p, d in steps]}


def print_plan(cfg, plan, start_pose=None):
    rate = cfg["motion"]["mm_s_per_percent"] * cfg["speed_factor"]
    print(f"\ncut: {plan['length_mm']:.1f} mm, {plan['angle_from_edge_deg']:.1f} deg from the sharp edge's direction; sponge top at "
          f"flange z {plan['surface_z']:.1f} ({cfg['z']['source']}; camera: {plan['camera_surface_z']:.1f}), "
          f"cut at z {plan['z_cut']:.1f} = {plan['surface_z'] - plan['z_cut']:.1f} mm down")
    previous, total = (np.array(start_pose[:3]) if start_pose is not None else None), 0.0
    for step in plan["steps"]:
        p = np.array(step["pose"][:3])
        distance = float(np.linalg.norm(p - previous)) if previous is not None else float("nan")
        total += 0.0 if math.isnan(distance) else distance / rate + step["dwell_s"]
        print(f"  {step['name']:<16} x {p[0]:8.2f}  y {p[1]:8.2f}  z {p[2]:7.2f}   "
              + ("(from wherever the arm is)" if math.isnan(distance) else f"{distance:6.1f} mm"))
        previous = p
    print(f"  orientation held at {cfg['orientation_rpy_deg']}; SpeedFactor {cfg['speed_factor']} % "
          f"(~{rate:.2f} mm/s as measured 2026-12-10: about {total / 60:.1f} min in all)")


# ----------------------------------------------------------------------------------------- robot

class Dashboard:
    """Dobot dashboard port (29999): read the flange pose and the mode, set SpeedFactor. No motion commands."""

    def __init__(self, ip, port, persistent=True):
        # The controller serves ONE dashboard client at a time: a connection kept open blocks every other program.
        # persistent=False connects for each command (register: another program moves the arm between samples).
        self.address, self.sock, self.persistent = (ip, port), None, persistent

    def send(self, command, timeout=3.0):
        for attempt in (0, 1):
            try:
                if self.sock is None:
                    self.sock = socket.create_connection(self.address, timeout=timeout)
                self.sock.settimeout(timeout)
                self.sock.sendall(command.encode("ascii"))
                data = b""
                while b";" not in data:
                    chunk = self.sock.recv(4096)
                    if not chunk:
                        raise ConnectionError("dashboard connection closed")
                    data += chunk
                reply = data.split(b";", 1)[0].decode("ascii").strip()
                code, _, rest = reply.partition(",")
                if int(code) != 0:
                    raise RuntimeError(f"{command} failed: {reply}")
                if not self.persistent:
                    self.close()
                return rest[rest.index("{") + 1:rest.rindex("}")].strip()
            except (OSError, ConnectionError):
                self.close()
                if attempt:
                    raise
        return None

    def pose(self):
        values = [float(v) for v in self.send("GetPose()").split(",")]
        if len(values) != 6:
            raise ValueError(f"unexpected GetPose reply: {values}")
        return np.array(values)

    def mode(self):
        return int(float(self.send("RobotMode()")))

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock = None


class Ros:
    """Camera frames in, pose targets out (rclpy is imported here so the offline paths do not need it)."""

    def __init__(self, cfg):
        import rclpy
        import rclpy.qos
        from sensor_msgs.msg import CompressedImage, Image
        from std_msgs.msg import Float64MultiArray, Int32MultiArray
        self.rclpy, self.cfg, self.Float64MultiArray = rclpy, cfg, Float64MultiArray
        rclpy.init()
        self.node = rclpy.create_node("sponge_dot_cut")
        self.frames, self.force = {}, None
        for side in ("left", "right"):
            topic = cfg["camera"][f"{side}_topic"]
            kind = CompressedImage if topic.endswith("/compressed") else Image
            self.node.create_subscription(kind, topic, lambda m, s=side: self.frames.__setitem__(s, (time.monotonic(), m)),
                                          rclpy.qos.qos_profile_sensor_data)   # best effort: the stereo node publishes that way
        self.node.create_subscription(Int32MultiArray, cfg["robot"]["force_topic"],
                                      lambda m: setattr(self, "force", list(m.data)), 10)
        self.pose_pub = self.node.create_publisher(Float64MultiArray, cfg["robot"]["pose_topic"], 10)

    def spin(self, seconds=0.0):
        end = time.monotonic() + seconds
        self.rclpy.spin_once(self.node, timeout_sec=0.0)
        while time.monotonic() < end:
            self.rclpy.spin_once(self.node, timeout_sec=min(0.02, max(0.0, end - time.monotonic())))

    def stereo_pair(self):
        """A fresh left/right pair (frames that arrive after this call)."""
        camera = self.cfg["camera"]
        asked, end = time.monotonic(), time.monotonic() + camera["frame_timeout_s"]
        while time.monotonic() < end:
            self.spin(0.05)
            got = [self.frames.get(s) for s in ("left", "right")]
            if all(g is not None and g[0] > asked for g in got) and abs(got[0][0] - got[1][0]) <= camera["max_pair_skew_s"]:
                return [self._decode(g[1]) for g in got]
        raise SystemExit(f"no fresh stereo pair on {camera['left_topic']} and {camera['right_topic']} within "
                         f"{camera['frame_timeout_s']} s: is the stereo camera node running? (`ros2 topic hz <topic>`; "
                         "the topics are set in config/dot_cut.yaml)")

    @staticmethod
    def _decode(message):
        if hasattr(message, "format"):
            image = cv2.imdecode(np.frombuffer(bytes(message.data), np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise RuntimeError("could not decode the compressed camera frame")
            return image
        data = np.frombuffer(bytes(message.data), np.uint8)
        if message.encoding in ("bgr8", "rgb8"):
            image = data.reshape(message.height, message.step)[:, :message.width * 3].reshape(message.height, message.width, 3)
            return image.copy() if message.encoding == "bgr8" else cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        raise RuntimeError(f"camera encoding {message.encoding} is not supported (bgr8 / rgb8 / compressed)")

    def servers(self):
        return self.node.count_subscribers(self.cfg["robot"]["pose_topic"])

    def publish(self, pose):
        self.pose_pub.publish(self.Float64MultiArray(data=[float(v) for v in pose]))

    def close(self):
        self.node.destroy_node()
        if self.rclpy.ok():
            self.rclpy.shutdown()


class Stalled(RuntimeError):
    pass


def move_line(cfg, ros, dash, goal, name, log):
    """Straight line from the measured pose to goal: the streamed target runs at most lookahead_mm ahead of the arm."""
    motion = cfg["motion"]
    goal = np.array(goal, float)
    start = dash.pose()
    path = goal[:3] - start[:3]
    length = float(np.linalg.norm(path))
    direction = path / length if length > 1e-6 else np.zeros(3)
    best, best_time, period, shown = float("inf"), time.monotonic(), 1.0 / motion["rate_hz"], 0.0
    while True:
        pose = dash.pose()
        mode = dash.mode()
        if mode not in (5, 7):
            raise RuntimeError(f"robot mode {mode} during '{name}' (5 enabled, 7 running; 9 = error: "
                               f"{dash.send('GetErrorID()') if mode == 9 else ''})")
        remaining = float(np.linalg.norm(goal[:3] - pose[:3]))
        off_line = float(np.linalg.norm((pose[:3] - start[:3]) - direction * np.dot(pose[:3] - start[:3], direction)))
        log.write(f"{time.time():.3f},{name},{','.join(f'{v:.4f}' for v in pose)},{remaining:.3f},"
                  f"{'' if ros.force is None else ' '.join(map(str, ros.force))}\n")
        if remaining <= motion["arrive_mm"]:
            ros.publish(goal)
            print(f"\r  {name:<16} done ({remaining:.2f} mm from the target)            ")
            return
        if off_line > 3.0:
            raise RuntimeError(f"'{name}': the arm is {off_line:.1f} mm off the straight line")
        if remaining < best - 0.05:
            best, best_time = remaining, time.monotonic()
        elif time.monotonic() - best_time > motion["stall_s"]:
            raise Stalled(f"'{name}': no progress for {motion['stall_s']} s, {remaining:.1f} mm from the target")
        along = min(length, float(np.dot(pose[:3] - start[:3], direction)) + motion["lookahead_mm"])
        target = goal.copy()
        target[:3] = start[:3] + direction * max(along, 0.0)
        ros.publish(target)
        if time.monotonic() - shown > 1.0:
            shown = time.monotonic()
            print(f"\r  {name:<16} {remaining:6.1f} mm to go   z {pose[2]:7.2f}", end="", flush=True)
        ros.spin(period)


def hold(ros, dash):
    """Stop where the arm is: the measured pose becomes the target."""
    try:
        pose = dash.pose()
        for _ in range(5):
            ros.publish(pose)
            ros.spin(0.05)
        print(f"\nholding at x {pose[0]:.2f}, y {pose[1]:.2f}, z {pose[2]:.2f}")
    except Exception as error:      # noqa: BLE001
        print(f"\ncould not send a hold target ({error}): use the e-stop if the arm still moves")


# ----------------------------------------------------------------------------------------- commands

def read_images(args, ros):
    if args.images:
        images = [cv2.imread(p, cv2.IMREAD_COLOR) for p in args.images]
        if any(i is None for i in images):
            raise SystemExit(f"could not read {args.images}")
        return images
    return ros.stereo_pair()


def check_size(stereo, images):
    for name, image in zip(("left", "right"), images):
        if (image.shape[1], image.shape[0]) != stereo.size:
            raise SystemExit(f"{name} image is {image.shape[1]}x{image.shape[0]}, the calibration is for "
                             f"{stereo.size[0]}x{stereo.size[1]}")


def run_dir(kind):
    path = ROOT / "results" / "dot_cut" / f"{kind}_{time.strftime('%Y%m%d-%H%M%S')}"
    path.mkdir(parents=True, exist_ok=True)
    return path


def parse_roi(text):
    if text is None:
        return None
    values = [int(v) for v in text.split(",")]
    if len(values) != 4:
        raise SystemExit("a roi is x,y,width,height in pixels")
    return values


def detect_dots(args, cfg, stereo, ros, out):
    images = read_images(args, ros)
    check_size(stereo, images)
    cv2.imwrite(str(out / "left.png"), images[0])
    cv2.imwrite(str(out / "right.png"), images[1])
    try:
        if getattr(args, "dots", None):          # dots chosen earlier (dots.json of a detect / cut run): no detection
            saved = json.loads(Path(args.dots).read_text(encoding="utf-8"))
            picked = [[np.array(d[side], float) for d in saved["dots"]] for side in ("left_px", "right_px")]
            dots, blobs = match_dots(stereo, picked[0], picked[1], cfg["detect"]), [[], []]
        else:
            dots, blobs = find_dots(stereo, images, cfg["detect"], (parse_roi(args.roi_left), parse_roi(args.roi_right)), args.click)
    except RuntimeError as error:
        blobs = [red_blobs(image, cfg["detect"]) for image in images]
        cv2.imwrite(str(out / "dots.jpg"), annotate(images, [], blobs))
        raise SystemExit(f"{error}\ncandidates (yellow circles) saved to {out / 'dots.jpg'}")
    cv2.imwrite(str(out / "dots.jpg"), annotate(images, dots, blobs))
    (out / "dots.json").write_text(json.dumps({"dots": [{"left_px": d[0].tolist(), "right_px": d[1].tolist(),
                                                         "camera_mm": d[2].tolist()} for d in dots]}, indent=1), encoding="utf-8")
    print(f"dots (left camera frame, mm); picture: {out / 'dots.jpg'}; saved for --dots: {out / 'dots.json'}")
    for label, (left, right, point, error) in zip("AB", dots):
        print(f"  {label}: left px ({left[0]:7.1f}, {left[1]:7.1f})  right px ({right[0]:7.1f}, {right[1]:7.1f})  ->  "
              f"[{point[0]:7.1f}, {point[1]:7.1f}, {point[2]:7.1f}]   reprojection {error:.2f} px")
    print(f"  distance between the dots: {np.linalg.norm(dots[0][2] - dots[1][2]):.1f} mm")
    return images, dots


def command_detect(args, cfg):
    stereo = Stereo(cfg["stereo_calibration"])
    ros = None if args.images else Ros(cfg)
    try:
        _, dots = detect_dots(args, cfg, stereo, ros, run_dir("detect"))
        path = project_path(cfg["camera_to_robot"])
        if path.exists():
            registration = Registration(path)
            targets = [registration.flange(d[2]) for d in dots]
            for label, target in zip("AB", targets):
                print(f"  {label} as a flange target: x {target[0]:.2f}, y {target[1]:.2f}, z {target[2]:.2f}")
        else:
            print(f"  (no {cfg['camera_to_robot']} yet: run `register` to get robot coordinates)")
    finally:
        if ros is not None:
            ros.close()


def command_refine(args, cfg):
    stereo = Stereo(cfg["stereo_calibration"])
    ros = None if args.images else Ros(cfg)
    try:
        images = read_images(args, ros)
    finally:
        if ros is not None:
            ros.close()
    check_size(stereo, images)
    try:
        R, before, after, count, turn = refine_stereo(stereo, images)
    except RuntimeError as error:
        raise SystemExit(str(error))
    print(f"{count} matched features: epipolar error {before:.2f} px with {cfg['stereo_calibration']}, "
          f"{after:.2f} px after turning the right camera by {turn.round(2).tolist()} deg (x, y, z)")
    if before <= 1.5:
        print("the calibration fits the cameras as they are: nothing written")
        return
    if after > 1.5 or np.linalg.norm(turn) > 3.0:
        raise SystemExit("no small rotation explains the mismatch: recalibrate the stereo pair. Nothing written.")
    with open(cfg["stereo_calibration"], encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    data.update(R=R.tolist(), created=time.time(), refined_from=cfg["stereo_calibration"],
                refined_epipolar_px={"before": before, "after": after, "matches": count})
    path = project_path(args.output)
    path.write_text("# Stereo calibration with the camera-to-camera rotation corrected from a live image pair\n"
                    "# (scripts/sponge_dot_cut.py refine). Depth from it is NOT trusted: the convergence angle is the old one.\n"
                    + yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    print(f"written: {path}\nset  stereo_calibration: {args.output}  in config/dot_cut.yaml to use it (register again after that)")


def command_tip(args, cfg):
    """Where is the knife tip now? Click it in both images: prints the flange shift between this wrist pose and the
    registered one (flange target for this wrist = registration target + shift). Nothing moves."""
    stereo = Stereo(cfg["stereo_calibration"])
    registration = Registration(project_path(cfg["camera_to_robot"]))
    ros, dash = Ros(cfg), Dashboard(cfg["robot"]["ip"], cfg["robot"]["dashboard_port"], persistent=False)
    out = run_dir("tip")
    try:
        pose = dash.pose()
        images = ros.stereo_pair()
    finally:
        dash.close()
        ros.close()
    clicks = [click_points(images[s], [f"{n} image: click the knife tip"])[0] for s, n in enumerate(("left", "right"))]
    point, error = stereo.triangulate(*clicks)
    cv2.imwrite(str(out / "tip.jpg"), annotate(images, [(clicks[0], clicks[1], point, error)], [[], []], ("tip",)))
    expected = registration.flange(point)
    shift = pose[:3] - expected
    (out / "tip.json").write_text(json.dumps({"flange_pose": pose.tolist(), "tip_camera_mm": point.tolist(),
                                              "left_px": clicks[0].tolist(), "right_px": clicks[1].tolist(),
                                              "reprojection_px": error, "flange_shift_mm": shift.tolist()}, indent=1), encoding="utf-8")
    print(f"flange {pose[:3].round(2).tolist()}; tip in the camera {point.round(1).tolist()} (reprojection {error:.2f} px)")
    print(f"flange shift for this wrist pose: {shift.round(2).tolist()} mm (0, 0, 0 = the wrist pose of the registration)")
    print(f"saved: {out / 'tip.json'}")


def command_register(args, cfg):
    stereo = Stereo(cfg["stereo_calibration"])
    ros, dash = Ros(cfg), Dashboard(cfg["robot"]["ip"], cfg["robot"]["dashboard_port"], persistent=False)
    out = run_dir("register")
    cam, flange, rpys = [], [], []
    print(__doc__.split("\n")[1])
    print(f"\nCamera -> robot registration. Nothing is commanded: move the arm yourself (the two `ros2 topic pub` "
          f"commands, the nova2 UI ...).\nKeep the tool orientation {cfg['orientation_rpy_deg']} and the instrument "
          f"wrist exactly as for the cut.\nFor each sample: put the knife tip somewhere the camera sees it, stop, "
          f"press Enter, then click the very tip of the blade in the left and in the right image.\n"
          f"Take {args.samples} samples spread over the sponge area (3-4 cm apart), at two heights or more "
          f"(e.g. z 560 and 575).\n")
    try:
        while len(cam) < args.samples:
            answer = input(f"sample {len(cam) + 1}/{args.samples}: Enter when the arm stands still "
                           f"(f = finish with {len(cam)}, q = quit) > ").strip().lower()
            if answer == "q":
                raise SystemExit("nothing written")
            if answer == "f":
                break
            pose = dash.pose()
            time.sleep(0.5)
            if np.linalg.norm(dash.pose()[:3] - pose[:3]) > 0.1:
                print("  the arm is still moving: sample skipped")
                continue
            turned = rotation_angle_deg(cfg["orientation_rpy_deg"], pose[3:])
            if turned > cfg["orientation_tolerance_deg"]:
                print(f"  orientation {pose[3:].round(2).tolist()} is {turned:.1f} deg from the cut orientation: sample skipped")
                continue
            images = ros.stereo_pair()
            check_size(stereo, images)
            clicks = [click_points(images[s], [f"{n} image: click the knife tip"])[0] for s, n in enumerate(("left", "right"))]
            point, error = stereo.triangulate(*clicks)
            if error > cfg["detect"]["max_reprojection_px"] or not cfg["detect"]["depth_mm"][0] <= point[2] <= cfg["detect"]["depth_mm"][1]:
                print(f"  the two clicks do not meet (reprojection {error:.1f} px, depth {point[2]:.0f} mm): sample skipped")
                continue
            index = len(cam) + 1
            cv2.imwrite(str(out / f"sample{index}.jpg"), annotate(images, [(clicks[0], clicks[1], point, error)], [[], []], (str(index),)))
            cam.append(point), flange.append(pose[:3]), rpys.append(pose[3:])
            print(f"  flange {pose[:3].round(2).tolist()}  <->  camera {point.round(1).tolist()}  (reprojection {error:.2f} px)")
        R, t, residual, coplanar, model = fit_registration(cam, flange)
    except RuntimeError as error:
        raise SystemExit(f"{error}\nnothing written")
    finally:
        dash.close()
        ros.close()
    rms = float(np.sqrt(np.mean(residual ** 2)))
    print(f"\n{model} fit over {len(cam)} samples" + (" (leave-one-out errors)" if model == "affine" else "") + f": rms {rms:.2f} mm, worst {residual.max():.2f} mm "
          f"(per sample: {residual.round(2).tolist()})")
    if coplanar:
        print("NOTE: the samples lie in one plane (or there are only 3): heights from the camera are less reliable; "
              "keep z.source: recorded.")
    if rms > args.max_rms:
        raise SystemExit(f"rms above {args.max_rms} mm: a click or a pose is off. Nothing written; samples in {out}.")
    path = project_path(cfg["camera_to_robot"])
    data = {"R": R.tolist(), "t": t.tolist(), "orientation_rpy_deg": np.mean(rpys, axis=0).tolist(),
            "model": model, "rms_mm": rms, "max_mm": float(residual.max()), "coplanar": coplanar, "n_samples": len(cam),
            "samples": [{"camera_mm": c.tolist(), "flange_mm": f.tolist()} for c, f in zip(cam, flange)],
            "stereo_calibration": cfg["stereo_calibration"], "stereo_created": yaml.safe_load(open(cfg["stereo_calibration"]))["created"],
            "date": time.strftime("%Y-%m-%d %H:%M:%S")}
    header = ("# camera -> robot: flange target [mm, right base] = R @ point [mm, left stereo camera] + t.\n"
              "# Valid only for the held tool orientation below and the instrument wrist pose it was taken with (t holds\n"
              "# the flange -> knife tip offset), and until the camera or the robot base is moved. scripts/sponge_dot_cut.py register\n")
    path.write_text(header + yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    (out / "camera_to_robot.yaml").write_text(header + yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    print(f"written: {path}")


def command_cut(args, cfg):
    if args.speed_factor is not None:
        cfg["speed_factor"] = args.speed_factor
    if not 1 <= int(cfg["speed_factor"]) <= 30:
        raise SystemExit("speed factor must be 1..30 %")
    stereo = Stereo(cfg["stereo_calibration"])
    registration = Registration(project_path(cfg["camera_to_robot"]))
    if rotation_angle_deg(registration.rpy, cfg["orientation_rpy_deg"]) > cfg["orientation_tolerance_deg"]:
        raise SystemExit(f"the registration was taken at orientation {registration.rpy.round(2).tolist()}, the cut uses "
                         f"{cfg['orientation_rpy_deg']}: register again in the cut orientation")
    created = yaml.safe_load(open(cfg["stereo_calibration"]))["created"]
    if registration.stereo_created != created:
        raise SystemExit("the stereo calibration file changed since the registration: register again")
    offline = bool(args.images) and not args.execute
    ros = None if offline else Ros(cfg)
    dash = None if offline else Dashboard(cfg["robot"]["ip"], cfg["robot"]["dashboard_port"])
    out = run_dir("cut")
    try:
        _, dots = detect_dots(args, cfg, stereo, ros, out)
        targets = [registration.flange(d[2]) for d in dots]
        start = None
        if dash is not None:
            try:
                start = dash.pose()
            except OSError as error:
                if args.execute:
                    raise SystemExit(f"cannot read the right arm at {cfg['robot']['ip']}: {error}")
                print(f"(right arm not reachable at {cfg['robot']['ip']}: plan shown without the arm's pose)")
        try:
            plan = plan_cut(cfg, targets, start)
        except RuntimeError as error:
            raise SystemExit(f"REFUSED: {error}")
        print_plan(cfg, plan, start)
        (out / "plan.json").write_text(json.dumps({"plan": plan, "registration_rms_mm": registration.rms,
                                                   "dots_camera_mm": [d[2].tolist() for d in dots],
                                                   "start_pose": None if start is None else start.tolist(),
                                                   "speed_factor": cfg["speed_factor"]}, indent=1), encoding="utf-8")
        print(f"  registration rms {registration.rms:.2f} mm; files in {out}")
        if not args.execute:
            print("\nnothing moved (add --execute to cut).")
            return
        execute(args, cfg, ros, dash, plan, start, out)
    finally:
        if dash is not None:
            dash.close()
        if ros is not None:
            ros.close()


def execute(args, cfg, ros, dash, plan, start, out):
    turned = rotation_angle_deg(cfg["orientation_rpy_deg"], start[3:])
    if turned > cfg["orientation_tolerance_deg"]:
        raise SystemExit(f"REFUSED: the arm's orientation {start[3:].round(2).tolist()} is {turned:.1f} deg from the cut "
                         f"orientation {cfg['orientation_rpy_deg']}. Bring it there first (e.g. the first recorded command).")
    mode = dash.mode()
    if mode != 5:
        raise SystemExit(f"REFUSED: the right arm must be enabled and idle (mode 5), it is in mode {mode}")
    ros.spin(1.0)
    if ros.servers() < 1:
        raise SystemExit(f"REFUSED: nothing listens on {cfg['robot']['pose_topic']}: start the right arm command server")
    if ros.servers() > 1:
        raise SystemExit(f"REFUSED: {ros.servers()} nodes listen on {cfg['robot']['pose_topic']}; one expected")
    if not sys.stdin.isatty() and not args.yes:
        raise SystemExit("REFUSED: not a terminal; the confirmation cannot be typed")
    if not args.yes:
        print(f"\nTHE REAL RIGHT ARM WILL MOVE and the knife will cut. Check the picture {out / 'dots.jpg'}: the two "
              "crosses must sit on the two red dots.\nHand on the e-stop; Ctrl+C holds the arm where it is.")
        if input(f"type '{CONFIRM}' to start > ").strip().lower() != CONFIRM:
            raise SystemExit("not confirmed: nothing moved")
    print(f"SpeedFactor({cfg['speed_factor']}) -> {dash.send('SpeedFactor(%d)' % int(cfg['speed_factor']))!r}")
    moved = np.linalg.norm(dash.pose()[:3] - start[:3])
    if moved > 0.5:
        raise SystemExit(f"REFUSED: the arm moved {moved:.1f} mm since the plan was made")
    with open(out / "motion.csv", "w", encoding="utf-8") as log:
        log.write("time,step,x,y,z,rx,ry,rz,remaining_mm,force_raw\n")
        try:
            for step in plan["steps"]:
                move_line(cfg, ros, dash, step["pose"], step["name"], log)
                if step["dwell_s"]:
                    ros.spin(step["dwell_s"])
        except KeyboardInterrupt:
            hold(ros, dash)
            raise SystemExit("stopped by Ctrl+C. The knife may still be in the sponge: lift it straight up before "
                             "moving sideways.")
        except (RuntimeError, OSError) as error:
            hold(ros, dash)
            raise SystemExit(f"STOPPED: {error}\nThe knife may still be in the sponge: lift it straight up before "
                             "moving sideways.")
    end = dash.pose()
    print(f"\ncut done; the arm is at x {end[0]:.2f}, y {end[1]:.2f}, z {end[2]:.2f}. Log: {out / 'motion.csv'}")
    if args.restore_speed is not None:
        print(f"SpeedFactor({args.restore_speed}) -> {dash.send('SpeedFactor(%d)' % args.restore_speed)!r}")
    else:
        print(f"The controller stays at SpeedFactor {cfg['speed_factor']} % (the command server starts at 30; "
              "--restore-speed 30 puts it back).")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", default=str(CONFIG))
    sub = parser.add_subparsers(dest="command", required=True)

    def vision(p):
        p.add_argument("--images", nargs=2, metavar=("LEFT", "RIGHT"), help="image files instead of the camera topics")
        p.add_argument("--click", action="store_true", help="click the two dots in each image instead of the automatic choice")
        p.add_argument("--dots", help="dots.json of an earlier detect / cut run: use those dots, no detection or clicking")
        p.add_argument("--roi-left", help="x,y,width,height: only look for dots here in the left image")
        p.add_argument("--roi-right", help="the same for the right image")

    vision(sub.add_parser("detect", help="find the two red dots; nothing moves"))
    register = sub.add_parser("register", help="camera -> robot registration by clicking the knife tip; nothing moves")
    register.add_argument("--samples", type=int, default=8)
    sub.add_parser("tip", help="click the knife tip: flange shift of the present wrist pose against the registration")
    refine = sub.add_parser("refine", help="check the stereo calibration against a live pair; write a corrected copy")
    refine.add_argument("--images", nargs=2, metavar=("LEFT", "RIGHT"))
    refine.add_argument("--output", default="config/stereo_refined.yaml")
    register.add_argument("--max-rms", type=float, default=2.5, help="mm; a worse fit is not written")
    cut = sub.add_parser("cut", help="plan the cut between the dots; with --execute the right arm does it")
    vision(cut)
    cut.add_argument("--execute", action="store_true", help="move the real right arm (typed confirmation)")
    cut.add_argument("--yes", action="store_true", help="skip the typed confirmation (simulator runs)")
    cut.add_argument("--speed-factor", type=int, help="override speed_factor (%%)")
    cut.add_argument("--restore-speed", type=int, help="SpeedFactor to set after the cut (default: leave it)")
    args = parser.parse_args()
    cfg = load_config(args.config)
    {"detect": command_detect, "register": command_register, "cut": command_cut, "refine": command_refine, "tip": command_tip}[args.command](args, cfg)


if __name__ == "__main__":
    main()
