"""
Playback of an executed run: mp4 video (3D view + clearance plots with a time cursor), clearance figure, and the
interactive MuJoCo viewer replay.

    write_video(cfg, scene, traj, series, summary, controllers, path)
    plot_clearances(cfg, series, summary, path)
    play_interactive(cfg, scene, traj, controllers)
"""

import shutil
import subprocess
import time

import numpy as np

from .geometry import arm_offset
from .mjscene import ARMS
from .render import TIP_RGBA, Renderer, add_box, add_polyline, add_sphere, certified_slice

PLAN_RGBA = {"right": (1.0, 0.55, 0.55, 0.9), "left": (0.55, 0.7, 1.0, 0.9)}
CERT_RGBA = {"right": (0.9, 0.2, 0.2, 0.10), "left": (0.2, 0.4, 0.95, 0.10)}
PANEL_W = 520


def ffmpeg_exe():
    try:
        import imageio_ffmpeg
        return imageio_ffmpeg.get_ffmpeg_exe()
    except Exception:
        return shutil.which("ffmpeg")


def overlay_geoms(cfg, controllers, traj, k, plan_height, task_name="swap"):
    """Planned paths (light), executed paths up to sample k (solid), goals, certified slices at the plan height."""
    paths = [(traj["ref"][a], PLAN_RGBA[a]) for a in ARMS]
    paths += [(traj["tips"][a][: k + 1], TIP_RGBA[a]) for a in ARMS if k > 0]
    task = cfg.tasks[task_name] if task_name in cfg.tasks else cfg.tasks.swap
    goals = [(np.asarray(task[f"goal_{a}"], float), 2.5, PLAN_RGBA[a]) for a in ARMS]
    boxes = []
    for a in ARMS:
        boxes += [(lo, hi, CERT_RGBA[a]) for lo, hi in certified_slice(controllers[a], arm_offset(cfg, a), plan_height)]
    return paths, goals, boxes


MODE_LEVEL = {"NOMINAL": 0, "DEGRADED": 1, "RECOVERY": 2, "BACKUP_HOLD": 3, "BACKUP_RETRACT": 4}


def plot_panel(cfg, series, summary, width=PANEL_W, height=720, faults=(), modes=None):
    """Clearance plots (+ supervisor modes) as an image + a function mapping time -> cursor x and the axes'
    pixel spans. faults: shaded windows; modes: {arm: [mode per sample]}."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t = series["t"]
    fig, axes = plt.subplots(4 if modes else 3, 1, figsize=(width / 100, height / 100), dpi=100, sharex=True,
                             gridspec_kw={"height_ratios": [3, 3, 3, 1.6] if modes else [1, 1, 1]})
    ax = axes[0]
    ax.plot(t, series["tip_tip"], color="#7b2d8b", lw=1.6, label="tip - tip")
    ax.axhline(summary["tip_tip_threshold_mm"], color="#7b2d8b", ls="--", lw=0.9, label="tip threshold")
    ax.plot(t, series["shaft_shaft"], color="#2e7d32", lw=1.6, label="shaft - shaft")
    ax.axhline(summary["shaft_threshold_mm"], color="#2e7d32", ls="--", lw=0.9, label="shaft threshold")
    ax.set_title("between the arms (mm)", fontsize=9)
    ax.legend(fontsize=6.5, loc="upper right", ncol=2)
    ax = axes[1]
    for a, color in (("right", "#c62828"), ("left", "#1565c0")):
        m = np.min(np.vstack(list(series["keepout"][a].values())), axis=0)
        ax.plot(t, m, color=color, lw=1.6, label=f"{a} tip - nearest keep-out")
    ax.plot(t, series["shaft_camera"], color="#555", lw=1.2, label="shaft - camera")
    ax.plot(t, series["shaft_pole"], color="#999", lw=1.2, label="shaft - pole")
    ax.axhline(0.0, color="k", lw=0.8)
    ax.set_title("to the setup (mm, real geometry)", fontsize=9)
    ax.legend(fontsize=6.5, loc="upper right")
    ax = axes[2]
    for a, color in (("right", "#c62828"), ("left", "#1565c0")):
        p, w = series["tips"][a], 10                                   # 0.2 s window (feedback is not tick-aligned)
        v = np.r_[np.zeros(w), np.linalg.norm(p[w:] - p[:-w], axis=1) / (t[w:] - t[:-w])]
        ax.plot(t, v, color=color, lw=1.2, label=f"{a} tip speed")
    cap = cfg.safety.hardware_speed_cap
    ax.axhline(cap, color="k", ls=":", lw=0.9, label=f"fake / real controllers: cap {cap:g} per axis")
    ax.axhline(cap * np.sqrt(2), color="k", ls=":", lw=0.6, alpha=0.5)
    ax.set_title("tip speed (mm/s)", fontsize=9)
    ax.legend(fontsize=6.5, loc="upper right")
    if modes:
        ax = axes[3]
        for a, color, off in (("right", "#c62828", 0.08), ("left", "#1565c0", -0.08)):
            ax.step(t, [MODE_LEVEL[m] + off for m in modes[a]], where="post", color=color, lw=1.4, label=a)
        ax.set_yticks(list(MODE_LEVEL.values()), ["NOM", "DEGR", "RECOV", "HOLD", "RETR"])
        ax.set_ylim(-0.5, 4.5)
        ax.set_title("supervisor mode", fontsize=9)
        ax.legend(fontsize=6.5, loc="upper right", ncol=2)
    axes[-1].set_xlabel("time (s)", fontsize=8)
    for ax in axes:
        for f in faults:
            ax.axvspan(f.t0, min(f.t1, t[-1]), color="#ff9800", alpha=0.18, lw=0)
    if faults:
        axes[0].text(0.01, 0.97, "shaded: fault active", transform=axes[0].transAxes, fontsize=6.5, va="top", color="#e65100")
    for ax in axes:
        ax.tick_params(labelsize=7)
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.canvas.draw()
    img = np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy()
    spans = [(ax.bbox.y0, ax.bbox.y1) for ax in axes]
    x_of = lambda tt: axes[0].transData.transform((tt, 0))[0]          # noqa: E731
    plt.close(fig)
    return img, x_of, [(height - y1, height - y0) for y0, y1 in spans]


def write_video(cfg, scene, traj, series, summary, controllers, path, fps=None, view="task", log=print, faults=(),
                after=None, task_name="swap"):
    """after (T4): {"t": run time the setup is drawn moved from, "scene", "controllers", "cfg", "events": [(t, text)]}."""
    import cv2
    fps = fps or cfg.viewer.fps
    W, H = cfg.viewer.width, cfg.viewer.height
    W3 = W - PANEL_W + 240 if W > 1100 else W                            # 3D view width
    r = Renderer(scene, W3, H)
    r2 = Renderer(after["scene"], W3, H) if after else None
    panel, x_of, spans = plot_panel(cfg, series, summary, PANEL_W, H, faults, traj.get("mode"))
    t = series["t"]
    frames = np.arange(0.0, t[-1] + 1e-9, 1.0 / fps)
    exe = ffmpeg_exe()
    size = (W3 + PANEL_W, H)
    if exe:
        proc = subprocess.Popen([exe, "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                                 "-s", f"{size[0]}x{size[1]}", "-r", str(fps), "-i", "-", "-c:v", "libx264",
                                 "-pix_fmt", "yuv420p", "-crf", "23", str(path)], stdin=subprocess.PIPE)
        put = lambda img: proc.stdin.write(img.tobytes())                # noqa: E731
    else:                                                                # no ffmpeg: OpenCV's mp4v
        vw = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), fps, size)
        put = lambda img: vw.write(img[:, :, ::-1])                       # noqa: E731
    plan_h = float(np.median(np.r_[traj["ref"]["right"][:, 2], traj["ref"]["left"][:, 2]]))
    # close-up inset while a gripper's jaws are open (T12, user 2026-12-12: "include the gripper's spreading in the sim
    # video"): the jaws are 10 mm long and partly in the sponge, so the main view does not show them. Seen along the
    # cut line, sponge drawn see-through; shown from 3 s before the jaws open to 3 s after they close
    inset = None
    for a, j in traj.get("jaw", {}).items():
        if np.any(j > 1.0):
            op = np.flatnonzero(j > 1.0)
            IW, IH = 440, 330
            m = scene.model
            sid = [g for g in range(m.ngeom) if (m.geom(g).name or "").startswith("sponge_") and m.geom(g).name != "sponge_zone"]
            inset = {"arm": a, "t0": t[op[0]] - 3.0, "t1": t[op[-1]] + 3.0, "r": Renderer(scene, IW, IH), "sid": sid,
                     "size": (IW, IH)}
            tk = cfg.tasks.get(task_name, {})
            sc_cut = next((x.get("side_cut") for x in [tk] + [cfg.tasks.get(leg["task"], {}) for leg in tk.get("legs", [])]
                           if x.get("side_cut")), None)
            sp = cfg.task.sponge
            inset["cut"] = ([([float(ps["x"]), sp.center_xy[1] - sp.size_xy[1] / 2, sp.top_z + 0.3],
                              [float(ps["x"]), sp.center_xy[1] + sp.size_xy[1] / 2, sp.top_z + 0.3], (1.0, 0.15, 0.1, 1.0))
                             for ps in sc_cut.passes] if sc_cut else [])
    # task_setups/rope_cut: the rope drawn moving (nova2scots/rope_anim.py; a scripted picture, not physics): the fixed
    # rope geoms are hidden and the rope is drawn each frame from the gripper's and the knife's tips
    from .rope_anim import RopeAnimation
    rope = RopeAnimation.for_config(cfg, task_name)
    if rope is not None:
        from .mjscene import COLORS
        m = scene.model
        rope_geoms = [g for g in range(m.ngeom) if (m.geom(g).name or "").startswith(("rope", "tube"))]
        m.geom_rgba[rope_geoms, 3] = 0.0
        rope_rgba = [float(v) for v in COLORS[getattr(rope, "color", "rope")].split()]
        g_arm = str(cfg.tasks[task_name].grasp.get("arm", "left"))
        k_arm = next(a for a in ARMS if a != g_arm)
        g_jaw = np.asarray(traj.get("jaw", {}).get(g_arm, np.zeros(len(t))), float)
        opened = np.maximum.accumulate(g_jaw > 50.0)              # the jaws opened over the rope once ...
    # task_setups/scoring (2026-12-30): the soft flap (turned up by the gripper) and the score marks (nova2scots/flap_anim.py)
    from . import flap_anim
    flap = flap_anim.for_config(cfg, task_name)          # (margin_excision: the plug, lifted and cut free)
    if flap is not None:
        f_jaw = np.asarray(traj.get("jaw", {}).get(flap.arm, np.zeros(len(t))), float)
        f_knife = next(a for a in ARMS if a != flap.arm)
        if isinstance(flap, flap_anim.FlapAnimation):    # scoring (user 2026-12-30: "put wax under the flap (yellow),
            from .mjscene import COLORS                  # not silicon"): the block drawn as wax
            for gid in [g for g in range(scene.model.ngeom) if scene.model.geom(g).name == "silicone_block"]:
                scene.model.geom_rgba[gid] = [float(v) for v in COLORS["wax"].split()]
    # tasks.<t>.turn (tube_cut_free_end, 2026-12-31: the knife's blade turned flat under the tube): a close-up from the
    # front, low, at the tube's bottom where the blade is, the block see-through, while the knife's wrist is turned
    turn_inset = None
    tk = cfg.tasks.get(task_name, {}) if task_name else {}
    if tk.get("turn") and rope is not None:
        ka = str(tk.turn.get("arm", "right"))
        th = np.asarray(traj["theta"][ka], float)
        bent = np.flatnonzero(np.abs(th).max(axis=1) > np.radians(5.0))
        if len(bent):
            m = scene.model
            turn_inset = {"arm": ka, "t0": t[bent[0]], "t1": t[bent[-1]], "r": Renderer(scene, 440, 330),
                          "sid": [g for g in range(m.ngeom) if (m.geom(g).name or "").startswith("silicone")],
                          "x": float(np.mean([e[0] for e in cfg.task.tube.ends])), "z": float(cfg.task.tube.z)}
    # task_setups/wax_layers: the wax layers drawn changing (nova2scots/wax_anim.py; a scripted picture, not physics):
    # each layer takes the cut colour once the knife has sliced under it and fades out as the nozzle sweeps it
    from .wax_anim import WaxAnimation
    wax = WaxAnimation.for_config(cfg, task_name)
    if wax is not None:
        m = scene.model
        wax_geoms = [m.geom(g).id for g in wax.geoms]
        wax_keep = m.geom_rgba[wax_geoms].copy()
        wax_r = Renderer(scene, 440, 330)                         # close-up of the wax
        wax_look = (float(wax.cx), float(wax.cy), float(np.mean(wax.layers[0])) - 4.0)
    # task_setups/rcm (user 2026-12-22: "draw the rcm point in all the videos"): each arm's remote centre of motion (its
    # skin port, rcm.arms.<arm>.port, world mm) as an orange point, drawn on top in every frame; the shafts pivot there
    rc = cfg.get("rcm") or {}
    # (7 mm: the shaft passes through its port, so a smaller point is hidden inside the 8.4 mm shaft)
    rcm_pts = ([(np.asarray(rc["arms"][a]["port"], float), 7.0, (1.0, 0.55, 0.0, 1.0)) for a in ARMS
                if a in (rc.get("arms") or {})] if rc.get("enabled") else [])
    if rcm_pts and view == "task":      # the ports are far above the work: the camera takes in both planned paths and
        from .render import VIEWS       # both ports (the task view's angles; the close-ups keep the detail)
        pts = np.vstack([np.asarray(traj["ref"][a], float) for a in ARMS] + [p for p, _, _ in rcm_pts])
        lo, hi = pts.min(0), pts.max(0)
        span = float(np.linalg.norm(hi - lo))
        view = (tuple((lo + hi) / 2), 1.7 * span / 1000.0 / 2.0 / np.tan(np.radians(22.5)), VIEWS["task"][2], VIEWS["task"][3])
    start = time.monotonic()
    for i, tt in enumerate(frames):
        k = int(min(np.searchsorted(t, tt), len(t) - 1))
        moved = after is not None and tt >= after["t"]
        sc, rr = (after["scene"], r2) if moved else (scene, r)
        for a in ARMS:
            sc.set_arm(a, traj["q"][a][k], traj["theta"][a][k])
            if a in traj.get("jaw", {}):
                sc.set_jaw(a, traj["jaw"][a][k])
        sc.forward()
        paths, goals, boxes = overlay_geoms(after["cfg"] if moved else cfg, after["controllers"] if moved else controllers,
                                            traj, k, plan_h, task_name)
        modes = " | ".join(f"{a}: {traj['mode'][a][k]}" for a in ARMS)
        labels = [f"t = {tt:5.1f} s   {summary['robot']}",
                  f"{modes}",
                  f"tip-tip {series['tip_tip'][k]:5.1f} mm   shaft-shaft {series['shaft_shaft'][k]:5.1f} mm",
                  "light: plan, solid: executed; shaded: certified cells at the plan height (red right, blue left);",
                  "thin red boxes: inflated keep-outs"]
        active = [f.describe().split(", t =")[0] for f in faults if f.t0 <= tt < f.t1]
        if after is not None:
            past = [text for te, text in after["events"] if te <= tt]
            labels.insert(1, past[-1] if past else "T4: the sponge is at its first place")
        if active:
            labels.insert(1, "FAULT: " + "; ".join(active))
        elif faults:
            labels.insert(1, "fault windows: " + ", ".join(f"{f.t0:g}-{f.t1:g} s" for f in faults) + " (shaded in the plots)")
        if wax is not None and not moved:
            for gid, c in zip(wax_geoms, wax.update(sc.tip(wax.knife), sc.tip(wax.vac))):
                sc.model.geom_rgba[gid] = c
        tubes = ()
        if rope is not None and not moved:                        # ... and have closed on it since: held
            held = bool(opened[k] and g_jaw[k] < 5.0)
            tubes = [(rope.update(sc.tip(g_arm), sc.tip(k_arm), held), rope.radius, rope_rgba)]
        if flap is not None and not moved:
            tubes = list(tubes) + flap.update(sc.tip(flap.arm), sc.tip(f_knife), float(f_jaw[k]))
        if rcm_pts:
            labels.append("orange points: the RCM points (each shaft pivots about its port)")
        img = rr.render(view, overlays={"keepout_wire"}, paths=paths, spheres=goals + rcm_pts, boxes=boxes, labels=labels,
                        tubes=tubes)
        if wax is not None and not moved:
            wimg = wax_r.render((wax_look, 0.075 + 0.0045 * wax.R, 230.0, -28.0), tips=False)
            what = {1: "layers", 2: "half layers"}.get(len(wax.strips), "strips")
            cv2.putText(wimg, f"wax close-up: {wax.n_cut}/{len(wax.pieces)} {what} cut, {wax.n_clean} cleaned", (8, 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (20, 20, 20), 1, cv2.LINE_AA)
            cv2.rectangle(wimg, (0, 0), (439, 329), (30, 30, 30), 2)
            img[H - 340:H - 10, 10:450] = wimg
        if turn_inset is not None and not moved and turn_inset["t0"] <= tt <= turn_inset["t1"]:
            m, sid = scene.model, turn_inset["sid"]
            keep = m.geom_rgba[sid].copy()
            m.geom_rgba[sid, 3] = 0.25
            kt = np.asarray(scene.tip(turn_inset["arm"]), float)
            look = ((turn_inset["x"] - 6.0, float(kt[1]) - 10.0, turn_inset["z"] - 4.0), 0.11, 90.0, -12.0)
            jimg = turn_inset["r"].render(look, tips=False, tubes=tubes)
            m.geom_rgba[sid] = keep
            cv2.putText(jimg, "close-up from the front: the knife's blade turned flat, under the tube", (8, 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (20, 20, 20), 1, cv2.LINE_AA)
            cv2.rectangle(jimg, (0, 0), (439, 329), (30, 30, 30), 2)
            img[H - 340:H - 10, 10:450] = jimg
        if inset is not None and not moved and inset["t0"] <= tt <= inset["t1"]:
            m, sid = scene.model, inset["sid"]
            keep = m.geom_rgba[sid].copy()
            m.geom_rgba[sid, 3] = 0.3
            tip = np.asarray(scene.tip(inset["arm"]), float)
            look = (tuple(tip + [0.0, 0.0, 4.0]), 0.075, 90.0, -28.0)
            if isinstance(flap, flap_anim.FlapAnimation):   # scoring (user 2026-12-30: "the flap blocks the view"): follow
                # the knife from the side away from the hinge, so the turned-up flap stands behind the pad, not in front
                kt = np.asarray(scene.tip(f_knife), float)
                look = (tuple(kt + [0.0, 0.0, 2.0]), 0.09, 90.0 + 180.0 * (flap.sign > 0), -40.0)
            jimg = inset["r"].render(look, segments=inset["cut"], tips=False,
                                     tubes=tubes)        # the moving rope / tube too (its fixed geoms are hidden)
            m.geom_rgba[sid] = keep
            what = "close-up along the cut line (red)" if inset["cut"] else "close-up"
            cv2.putText(jimg, f"{what}: jaws {traj['jaw'][inset['arm']][k]:3.0f} % open", (8, 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (20, 20, 20), 1, cv2.LINE_AA)
            cv2.rectangle(jimg, (0, 0), (inset["size"][0] - 1, inset["size"][1] - 1), (30, 30, 30), 2)
            img[H - inset["size"][1] - 10:H - 10, 10:10 + inset["size"][0]] = jimg
        side = panel.copy()
        x = int(round(x_of(tt)))
        for y0, y1 in spans:
            cv2.line(side, (x, int(y0)), (x, int(y1)), (220, 0, 0), 1)
        put(np.ascontiguousarray(np.hstack([img, side])))
        if i % (fps * 10) == 0 and i:
            log(f"    video {tt:5.1f} / {t[-1]:.1f} s")
    if exe:
        proc.stdin.close()
        proc.wait()
    else:
        vw.release()
    if rope is not None:                                          # the fixed rope again for later views
        scene.model.geom_rgba[rope_geoms, 3] = 1.0
    if wax is not None:                                           # the whole wax again for later views
        scene.model.geom_rgba[wax_geoms] = wax_keep
        wax_r.close()
    r.close()
    if r2 is not None:
        r2.close()
    return len(frames), time.monotonic() - start, size


def save_ticks(series, path):
    """Every 20 ms tick of a run (simulated, fake, rehearsal or the REAL arms), per arm: t, measured tip and plan
    reference (world, mm), tracking error |p - p_ref| (mm), requested u_N and sent u (mm/s), filter changed it,
    supervisor mode."""
    data = {"t": np.asarray(series["t"], float)}
    for a in ARMS:
        tr = series["track"][a]
        data.update({f"{a}_p": series["tips"][a], f"{a}_ref": series["ref"][a], f"{a}_err": tr["err"],
                     f"{a}_uN": tr["uN"], f"{a}_u": tr["u"], f"{a}_modified": tr["modified"],
                     f"{a}_mode": tr["mode"].astype(str)})
    np.savez_compressed(path, **data)


def plot_tracking(cfg, series, path):
    """Tracking error of both tips over the run, with the schedule slow-down threshold, and requested vs sent tip
    speed (|u_N|, |u|) per arm."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    colors = {"right": "#B4461F", "left": "#2F6DB5"}
    names = {"right": "knife (right)",
             "left": "nozzle (left)" if cfg.arms.left.get("instrument") == "suction" else "gripper (left)"}
    t = np.asarray(series["t"], float)
    fig, axes = plt.subplots(3, 1, figsize=(12, 7.5), sharex=True, gridspec_kw={"height_ratios": [1.4, 1, 1]})
    ax = axes[0]
    for a in ARMS:
        e = series["track"][a]["err"]
        ax.plot(t, e, color=colors[a], lw=1.5, label=f"{names[a]} (max {np.nanmax(e):.1f} mm)")
    lim = float(cfg.monitors.schedule_max_dev)
    ax.axhline(lim, color="k", ls="--", lw=1, label=f"{lim:g} mm: slowed, plan clock waits")
    ax.set_ylabel("tracking error |p - p_ref| (mm)")
    ax.set_ylim(0, max(lim * 1.15, max(np.nanmax(series["track"][a]["err"]) for a in ARMS) * 1.1))
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, 1.0), ncol=3, fontsize=9, frameon=False)
    for bx, a in zip(axes[1:], ARMS):
        tr = series["track"][a]
        bx.plot(t, np.linalg.norm(tr["uN"], axis=1), color=colors[a], lw=0.8, alpha=0.6, label="requested |u_N|")
        bx.step(t, np.linalg.norm(tr["u"], axis=1), where="post", color="k", lw=1.1, label="sent |u|")
        mod = tr["modified"]
        if mod.any():
            bx.plot(t[mod], np.linalg.norm(tr["u"], axis=1)[mod], "o", ms=3, color="#D97706", label="changed by the filter")
        bx.set_ylabel(f"{names[a]}\nspeed (mm/s)")
        bx.legend(loc="upper right", fontsize=9, frameon=False, ncol=3)
    axes[-1].set_xlabel("time (s)")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def plot_clearances(cfg, series, summary, path, faults=(), modes=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    panel, _, _ = plot_panel(cfg, series, summary, 900, 1000 if modes else 900, faults, modes)
    plt.imsave(path, panel)


def play_interactive(cfg, scene, traj, series, controllers, speed=1.0):
    """Replay in the MuJoCo viewer window (close it to finish). Overlays: keys 3 / 4 / 5."""
    import mujoco.viewer
    t = series["t"]
    plan_h = float(np.median(np.r_[traj["ref"]["right"][:, 2], traj["ref"]["left"][:, 2]]))
    with mujoco.viewer.launch_passive(scene.model, scene.data) as v:
        v.opt.geomgroup[3] = 1
        c = scene.cfg.task.sponge.center_xy                      # 2026-12-11: the view follows the sponge (set up for its 2026-11-25 place)
        v.cam.lookat[:] = np.array([260.0 + c[0] - 356.3, 300.0 + c[1] - 80.0, 150.0]) * 1e-3
        v.cam.distance, v.cam.azimuth, v.cam.elevation = 1.0, 68.0, -32.0
        while v.is_running():
            t0 = time.monotonic()
            for k in range(len(t)):
                if not v.is_running():
                    return
                for a in ARMS:
                    scene.set_arm(a, traj["q"][a][k], traj["theta"][a][k])
                    if a in traj.get("jaw", {}):
                        scene.set_jaw(a, traj["jaw"][a][k])
                scene.forward()
                paths, goals, boxes = overlay_geoms(cfg, controllers, traj, k, plan_h)
                with v.lock():
                    v.user_scn.ngeom = 0
                    for pts, rgba in paths:
                        add_polyline(v.user_scn, pts, rgba, 3.0, max_segments=300)
                    for p, rad, rgba in goals:
                        add_sphere(v.user_scn, p, rad, rgba)
                    for lo, hi, rgba in boxes:
                        add_box(v.user_scn, lo, hi, rgba)
                v.sync()
                sleep = t0 + t[k] / speed - time.monotonic()
                if sleep > 0:
                    time.sleep(sleep)
            time.sleep(1.0)                                                # then loop the replay

