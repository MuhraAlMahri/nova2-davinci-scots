import time, numpy as np
from nova2scots import config, turn, rcm
from nova2scots.arm import Arm
from nova2scots.fake import FakeControllers
from nova2scots.robot_io import HardwareRobot
from nova2scots.geometry import arm_offset
cfg = config.for_task(config.load_setup("scratch_rcm/joint/params_tube_cut_free_end_joint.yaml"), "tube_cut_free_end")
arm, c1, c2 = turn.phase_configs(cfg, "tube_cut_free_end")
T = turn.Turn(c1, c2, "tube_cut_free_end", arm)
at = np.asarray(cfg.tasks.tube_cut_free_end.turn.at, float); S = np.asarray(cfg.tasks.tube_cut_free_end.grasp.point, float)
A = {a: Arm(c1, a) for a in ("right", "left")}; off = {a: arm_offset(c1, a) for a in A}
q0 = {"right": A["right"].ik(at + off["right"], A["right"].pivot.seed_near(at + off["right"])),
      "left": A["left"].ik(S + off["left"], A["left"].pivot.seed_near(S + off["left"]))}
dur = T.steps * T.dt
with FakeControllers(c1, q0) as fake:
    base = HardwareRobot(c1, ["right", "left"], fake=True)
    try:
        t0 = time.monotonic(); dev = []; k = 0
        while True:
            now = k / 50.0
            if now > dur + 2.0: break
            rcm.set_blade("right", T.R(now / dur))
            st = base.state()
            p = st["right"][0] - off["right"]
            dev.append((now, float(np.linalg.norm(p - at)), np.degrees(st["right"][3]).round(1).tolist()))
            base.command("right", np.zeros(3), 0.02); base.command("left", np.zeros(3), 0.02)
            k += 1
            lag = t0 + k / 50.0 - time.monotonic()
            if lag > 0: time.sleep(lag)
    finally:
        base.stop(); rcm.clear_blade()
for row in dev[::25]: print(round(row[0], 2), round(row[1], 2), row[2])
print("max dev", max(d[1] for d in dev))
