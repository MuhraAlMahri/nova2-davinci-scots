"""Independent check in MuJoCo (scene model, not the planner's kinematics): the knife's tip frame over the whole run vs
the held blade (rcm.arms.right.blade), the tip height at the slices, and the shaft through the port. Either strip
axis (task.wax.first_strip). Usage: python check_blade.py [setup.yaml]"""
import sys
import numpy as np, mujoco
from nova2scots import config, geometry
from nova2scots.mjscene import Scene
cfg = config.for_task(config.load_setup(sys.argv[1] if len(sys.argv) > 1 else "task_setups/wax_layers/params_wax_layers.yaml"), "wax_layers")
d = np.load("scratch_rcm/traj_dump.npz")
sc = Scene(cfg)
m, D = sc.model, sc.data
yaw = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "right_yaw")
tip = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "right_tip")
roll = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "right_roll")
port = np.asarray(cfg.rcm.arms.right.port, float)
bl = cfg.rcm.arms.right.blade
X4, Z4 = np.asarray(bl.x4, float), np.asarray(bl.z4, float)
from nova2scots.instrument import Geometry
E = float(Geometry.from_config(cfg, "right").e)
ax = geometry.wax_strip_axis(cfg); ac = 1 - ax
ang, wr, pts, lat = [], [], [], []
for k in range(len(d["t"])):
    sc.set_arm("right", d["q_right"][k], d["theta_right"][k]); sc.set_arm("left", d["q_left"][k], d["theta_left"][k])
    sc.forward()
    R = D.xmat[yaw].reshape(3, 3)
    a1 = np.degrees(np.arccos(np.clip(R[:, 2] @ Z4, -1, 1)))
    a2 = np.degrees(np.arccos(np.clip(R[:, 0] @ X4, -1, 1)))
    ang.append(max(a1, a2)); wr.append(np.degrees(d["theta_right"][k]))
    p = D.site_xpos[tip] * 1000.0; pts.append(p)
    o, z = D.xpos[roll] * 1000.0, D.xmat[roll].reshape(3, 3)[:, 2]
    v = port - o; lat.append(np.linalg.norm(v - (v @ z) * z))
ang, wr, pts, lat = map(np.array, (ang, wr, pts, lat))
print(f"frames {len(ang)}; blade orientation error vs held: max {ang.max():.4f} deg")
print("wrist range deg (roll, pitch, yaw): min", wr.min(0).round(1), "max", wr.max(0).round(1))
print(f"shaft distance from the port (scene): max {lat.max():.3f} mm")
w = cfg.task.wax; (cx, cy), R = w.center_xy, w.radius
strips = geometry.wax_strips(cfg)
c = (cx, cy); nm = "xy"
for z0, z1 in geometry.wax_layers(cfg):
    for (ya, yb) in strips:
        ty = 0.5 * (ya + yb) + np.sign(Z4[ax]) * E / 2
        sel = (np.abs(pts[:, 2] - z0) < 0.8) & (np.abs(pts[:, ac] - c[ac]) < R + 8) & (np.abs(pts[:, ax] - ty) < 4)
        if sel.any():
            s = pts[sel]
            print(f"layer {z0:g}-{z1:g} strip {nm[ax]} {ya:.1f}-{yb:.1f}: knife tip z {s[:,2].min():.2f}-{s[:,2].max():.2f}, "
                  f"{nm[ac]} {s[:,ac].min():.1f}-{s[:,ac].max():.1f}; blade covers {nm[ax]} "
                  f"{s[:,ax].min()-E*(Z4[ax]>0):.1f}-{s[:,ax].max()+E*(Z4[ax]<0):.1f} (wax {nm[ac]} {c[ac]-R:.1f}-{c[ac]+R:.1f})")
