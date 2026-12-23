"""
Offscreen rendering of the Scene: named views, overlay switches, tip paths and labels.

    r = Renderer(scene, 1280, 720)
    img = r.render("overview", overlays={"keepout", "zones"}, paths=[(points_mm, rgba)], labels=["text"])

Overlays: "keepout" (inflated keep-outs, filled + wire edges), "workspace", "zones" (slow / sponge zone).
Paths and segments are drawn as lines in the world (mm). Labels are drawn on the image (OpenCV).
"""

import cv2
import mujoco
import numpy as np

from . import geometry
from .mjscene import ARMS, GROUP, MM

TIP_RGBA = {"right": (0.85, 0.1, 0.1, 1.0), "left": (0.1, 0.35, 0.9, 1.0)}

# free cameras: (lookat world mm, distance m, azimuth deg, elevation deg)
VIEWS = {
    "overview": ((260.0, 380.0, 60.0), 2.4, 62.0, -24.0),
    "front": ((260.0, 380.0, 120.0), 2.1, 90.0, -8.0),        # from the front edge (operator side), looking +y
    "top": ((260.0, 330.0, 0.0), 1.9, 90.0, -89.9),           # x right, y up (back at the top of the image)
    "setup": ((260.0, 270.0, 70.0), 0.6, 62.0, -38.0),
    "task": ((262.0, 290.0, 125.0), 0.62, 58.0, -30.0),        # the swap above the sponge
    "setup_top": ((260.0, 300.0, 60.0), 0.75, 90.0, -89.9),
}
VIEW_SPONGE = (356.3, 80.0)   # sponge centre the views above were made for
# plus the model camera "depth_camera" (the camera on the pole, looking down at the sponge)
EDGES = [(0, 1), (1, 3), (3, 2), (2, 0), (4, 5), (5, 7), (7, 6), (6, 4), (0, 4), (1, 5), (2, 6), (3, 7)]


def box_corners(b):
    return np.array([[b.lo[0] if i & 1 == 0 else b.hi[0], b.lo[1] if i & 2 == 0 else b.hi[1],
                      b.lo[2] if i & 4 == 0 else b.hi[2]] for i in range(8)])


class Renderer:
    def __init__(self, scene, width=1280, height=720):
        self.scene, self.width, self.height = scene, width, height
        self.r = mujoco.Renderer(scene.model, height, width, max_geom=20000)
        self.cam = mujoco.MjvCamera()
        self.opt = mujoco.MjvOption()
        self.wire = geometry.build_world(scene.cfg, scene.overlay_arm).avoid

    def _camera(self, view):
        if isinstance(view, tuple):                     # (lookat world mm, distance m, azimuth deg, elevation deg)
            lookat, dist, az, el = view
            self.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            self.cam.lookat[:] = np.asarray(lookat, float) * MM
            self.cam.distance, self.cam.azimuth, self.cam.elevation = dist, az, el
            return self.cam
        if isinstance(view, str) and view in VIEWS:
            lookat, dist, az, el = VIEWS[view]
            # 2026-12-11: the views follow the sponge (they were set up for its 2026-11-25 place, centre VIEW_SPONGE)
            c = self.scene.cfg.task.sponge.center_xy
            lookat = np.asarray(lookat, float) + [c[0] - VIEW_SPONGE[0], c[1] - VIEW_SPONGE[1], 0.0]
            self.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            self.cam.lookat[:] = np.asarray(lookat) * MM
            self.cam.distance, self.cam.azimuth, self.cam.elevation = dist, az, el
            return self.cam
        return view                                     # a model camera name, e.g. "depth_camera"

    def _line(self, a, b, rgba, width):
        add_line(self.r.scene, a, b, rgba, width)

    def _sphere(self, p, radius_mm, rgba):
        add_sphere(self.r.scene, p, radius_mm, rgba)

    def polyline(self, points, rgba, width=3.0):
        add_polyline(self.r.scene, points, rgba, width)

    def render(self, view="overview", overlays=(), paths=(), segments=(), spheres=(), labels=(), tips=True, boxes=(),
               tubes=()):
        """tubes: [(points mm, radius mm, rgba)], drawn as solid capsules along each polyline (task_setups/rope_cut:
        the moving rope)."""
        overlays = set(overlays)
        for name, group in GROUP.items():
            if name in ("robot", "setup"):
                continue
            self.opt.geomgroup[group] = int(name in overlays)
        self.r.update_scene(self.scene.data, self._camera(view), self.opt)
        if "keepout" in overlays or "keepout_wire" in overlays:
            alpha = 0.9 if "keepout" in overlays else 0.35
            for b in self.wire:
                c = box_corners(b)
                for i, j in EDGES:
                    self._line(c[i], c[j], (0.85, 0.1, 0.05, alpha), 1.5 if alpha > 0.5 else 1.0)
        if tips:                                                    # tip markers: right red, left blue
            for arm in ARMS:
                self._sphere(self.scene.tip(arm), 3.0, TIP_RGBA[arm])
        for points, rgba in paths:
            self.polyline(points, rgba)
        for a, b, rgba in segments:
            self._line(a, b, rgba, 2.0)
        for p, radius, rgba in spheres:
            self._sphere(p, radius, rgba)
        for lo, hi, rgba in boxes:
            add_box(self.r.scene, lo, hi, rgba)
        for points, radius, rgba in tubes:
            add_tube(self.r.scene, points, radius, rgba)
        img = self.r.render().copy()
        draw_labels(img, labels)
        return img

    def close(self):
        self.r.close()


def draw_labels(img, labels, origin=(12, 12), scale=0.6, line=24):
    """Text lines on a translucent dark box (top-left corner by default)."""
    if not labels:
        return img
    font = cv2.FONT_HERSHEY_SIMPLEX
    w = max(cv2.getTextSize(t, font, scale, 1)[0][0] for t in labels) + 16
    x0, y0 = origin
    h = line * len(labels) + 10
    roi = img[y0:y0 + h, x0:x0 + w]
    roi[:] = (roi * 0.35 + np.array([25, 25, 30]) * 0.65).astype(img.dtype)
    for k, text in enumerate(labels):
        cv2.putText(img, text, (x0 + 8, y0 + 22 + k * line), font, scale, (245, 245, 245), 1, cv2.LINE_AA)
    return img


# ---------------------------------------------------------------- scene geoms (offscreen renderer or interactive viewer)
def _new_geom(scn):
    if scn.ngeom >= scn.maxgeom:
        return None
    g = scn.geoms[scn.ngeom]
    scn.ngeom += 1
    return g


def add_line(scn, a, b, rgba, width=2.0):
    g = _new_geom(scn)
    if g is None:
        return
    mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_LINE, np.zeros(3), np.zeros(3), np.zeros(9), np.asarray(rgba, np.float32))
    mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_LINE, width, np.asarray(a, float) * MM, np.asarray(b, float) * MM)


def add_polyline(scn, points, rgba, width=3.0, max_segments=600):
    pts = np.asarray(points, float)
    if len(pts) > max_segments:                                     # keep the scene small
        pts = pts[np.linspace(0, len(pts) - 1, max_segments).astype(int)]
    for a, b in zip(pts[:-1], pts[1:]):
        add_line(scn, a, b, rgba, width)


def add_tube(scn, points, radius_mm, rgba):
    """Solid capsules along a polyline (world mm)."""
    pts = np.asarray(points, float)
    for a, b in zip(pts[:-1], pts[1:]):
        if np.linalg.norm(b - a) < 1e-6:
            continue
        g = _new_geom(scn)
        if g is None:
            return
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.zeros(9),
                            np.asarray(rgba, np.float32))
        mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_CAPSULE, radius_mm * MM, a * MM, b * MM)


def add_sphere(scn, p, radius_mm, rgba):
    g = _new_geom(scn)
    if g is not None:
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.full(3, radius_mm * MM), np.asarray(p, float) * MM,
                            np.eye(3).ravel(), np.asarray(rgba, np.float32))


def add_box(scn, lo, hi, rgba):
    g = _new_geom(scn)
    if g is not None:
        lo, hi = np.asarray(lo, float), np.asarray(hi, float)
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_BOX, (hi - lo) / 2 * MM, (hi + lo) / 2 * MM, np.eye(3).ravel(),
                            np.asarray(rgba, np.float32))


def certified_slice(ctrl, offset, z_world, thickness=1.0):
    """The safety controller's certified cells (domain) at the height z_world, as merged flat boxes (world, mm):
    where that arm's tip may be with at least one certified input."""
    k = int(round((z_world + offset[2] - ctrl.lb[2]) / ctrl.eta[2]))
    if not 0 <= k < ctrl.steps[2]:
        return []
    dom = ctrl.domain.reshape(ctrl.steps, order="F")[:, :, k]          # [ix, iy]
    half = ctrl.eta[:2] / 2
    out = []
    for iy in range(dom.shape[1]):
        ix = 0
        while ix < dom.shape[0]:
            if dom[ix, iy]:
                start = ix
                while ix < dom.shape[0] and dom[ix, iy]:
                    ix += 1
                lo = ctrl.lb[:2] + np.array([start, iy]) * ctrl.eta[:2] - half - offset[:2]
                hi = ctrl.lb[:2] + np.array([ix - 1, iy]) * ctrl.eta[:2] + half - offset[:2]
                out.append((np.r_[lo, z_world - thickness / 2], np.r_[hi, z_world + thickness / 2]))
            else:
                ix += 1
    return out
