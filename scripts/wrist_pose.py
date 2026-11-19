#!/usr/bin/env python3
"""
Wrist pose test (the ARM DOES NOT MOVE; only the instrument wrist / jaws): hold one instrument's wrist at a chosen
(roll, pitch, yaw) and jaw opening, to find the knife pose for the side cut (T8) and the gripper's jaw opening.

The fork's instrument node must run in a mode that follows the console topics (it ignores them in locked mode):

    ros2 run davinci_instrument_control right_gripper_node --ros-args -p wrist_mode:=full   # knife: jaws stay closed
    ros2 run davinci_instrument_control left_gripper_node --ros-args -p wrist_mode:=full    # gripper: wrist + jaws

Then (system python with ROS 2 sourced, NOT the project .venv):

    python3 scripts/wrist_pose.py --arm right --roll 90                       # knife: roll 90 deg
    python3 scripts/wrist_pose.py --arm right --roll 90 --pitch -55           # roll, then bend the wrist
    python3 scripts/wrist_pose.py --arm left --jaw 60                         # gripper: jaws 60 % open
    python3 scripts/wrist_pose.py --arm right --interactive                   # type "roll pitch yaw [jaw]" lines

It stands in for the master console: it publishes /master/<arm>/pose (a quaternion relative to a home it sends first
for 2 s, which the node captures) and /master/<arm>/gripper (jaw % open) at 100 Hz, ramps every change at
--speed deg/s, prints the angles the node reports on /instrument/<arm>/joint_states, and on Ctrl+C ramps back to
straight / closed before it exits. The node's own limits stay in force (roll 300, pitch 65, yaw 87.5 deg).

SAFETY: the arm must be stopped and the instrument tip free in the air (>= 5 cm from anything): bending the wrist
moves the knife tip up to ~35 mm. Nothing here commands the Nova 2.
"""

import argparse
import math
import sys
import threading
import time
from pathlib import Path

FORK = Path.home() / "nova2-dual-arm-teleop" / "ros2_ws" / "src" / "davinci_instrument_control"
sys.path.insert(0, str(FORK))
from davinci_instrument_control import orientation_kinematics as ok  # noqa: E402  (the node's own mapping)

SIGNS = {"right": (-1.0, +1.0, -1.0), "left": (-1.0, -1.0, +1.0)}   # CONSOLE_*_SIGN in each node (fork 29c34bb)
BASIS = {"right": None, "left": None}
BOARDS = {"right": (0x0A, 0x0B), "left": (0x08, 0x09)}                     # calibration.py INSTRUMENTS                              # CONSOLE_BASIS_QUATERNION (None = default)
LIMITS = (ok.ROLL_LIMIT_DEG, ok.PITCH_LIMIT_DEG, ok.YAW_LIMIT_DEG)
RATE_HZ = 100.0
HOME_S = 2.5                      # > HOME_SAMPLE_COUNT (180) / 100 Hz


def axis_quat(axis, deg):
    h = math.radians(deg) / 2.0
    s = math.sin(h)
    v = [0.0, 0.0, 0.0]
    v["xyz".index(axis)] = s
    return (v[0], v[1], v[2], math.cos(h))


def master_quaternion(arm, roll, pitch, yaw):
    """The console quaternion (relative to an identity home) that the node maps to (roll, pitch, yaw) deg."""
    sr, sp, sy = SIGNS[arm]
    raw = (roll / sr, pitch / sp, yaw / sy)                                     # undo the node's console signs
    inst = ok.multiply_quaternions(ok.multiply_quaternions(axis_quat("z", raw[0]), axis_quat("x", raw[1])),
                                   axis_quat("y", raw[2]))                    # R = Rz(roll) Rx(pitch) Ry(yaw)
    basis = ok.normalize_quaternion(BASIS[arm] or ok.MASTER_TO_INSTRUMENT_QUATERNION)
    q = ok.multiply_quaternions(ok.multiply_quaternions(ok.inverse_quaternion(basis), inst), basis)
    back = ok.master_quaternion_to_instrument_joint_angles((0.0, 0.0, 0.0, 1.0), q, None, basis=BASIS[arm])
    got = tuple(s * a for s, a in zip(SIGNS[arm], back))
    if any(abs(math.remainder(g - w, 360.0)) > 1e-6 for g, w in zip(got, (roll, pitch, yaw))):
        raise ValueError(f"mapping check failed: wanted {(roll, pitch, yaw)}, the node would see {got}")
    return q


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--arm", choices=("right", "left"), required=True)
    ap.add_argument("--roll", type=float, default=0.0)
    ap.add_argument("--pitch", type=float, default=0.0)
    ap.add_argument("--yaw", type=float, default=0.0)
    ap.add_argument("--jaw", type=float, default=0.0, help="jaw opening %% (0 closed .. 100 open); ignored for the knife")
    ap.add_argument("--no-unlock", action="store_true", help="do not send the boards' unlock command at the start")
    ap.add_argument("--speed", type=float, default=15.0, help="deg/s (and %%/s for the jaw) ramp")
    ap.add_argument("--interactive", action="store_true", help='type "roll pitch yaw [jaw]" lines; empty line = straight')
    ap.add_argument("--watch", metavar="FILE", help='follow FILE: its last "roll pitch yaw [jaw]" line is the target '
                    "(written by someone else, e.g. the assistant); a missing or empty file = straight")
    args = ap.parse_args()
    for v, lim, name in zip((args.roll, args.pitch, args.yaw), LIMITS, ("roll", "pitch", "yaw")):
        if abs(v) > lim:
            raise SystemExit(f"{name} {v:g} deg is beyond the node's limit {lim:g}")
    if args.arm == "right" and args.jaw:
        print("knife: the jaws stay closed (the node ignores the gripper value with the knife installed)")

    import rclpy
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float32

    rclpy.init()
    node = rclpy.create_node(f"wrist_pose_{args.arm}")
    pub_pose = node.create_publisher(PoseStamped, f"/master/{args.arm}/pose", 10)
    pub_jaw = node.create_publisher(Float32, f"/master/{args.arm}/gripper", 10)
    measured = {"v": None}
    node.create_subscription(JointState, f"/instrument/{args.arm}/joint_states",
                             lambda m: measured.__setitem__("v", dict(zip(m.name, m.position))), 10)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    cur = [0.0, 0.0, 0.0, 0.0]                 # roll, pitch, yaw (deg), jaw %
    target = [args.roll, args.pitch, args.yaw, args.jaw]
    lock = threading.Lock()

    def send(q, jaw):
        m = PoseStamped()
        m.header.stamp = node.get_clock().now().to_msg()
        m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = q
        pub_pose.publish(m)
        pub_jaw.publish(Float32(data=float(jaw)))

    if not args.no_unlock:
        # After a power cycle the instrument boards start LOCKED and ignore position commands; the fork's calibration,
        # home and trim tools unlock them, its gripper nodes do not (2026-11-19: nothing moved until this was sent).
        import can
        bus = can.interface.Bus(interface="socketcan", channel="can0", bitrate=500000)
        for board in BOARDS[args.arm]:
            bus.send(can.Message(arbitration_id=0x1000 | board, data=bytes(8), is_extended_id=True))
        bus.shutdown()
        print(f"unlocked the {args.arm} instrument boards " + ", ".join(f"0x{b:02X}" for b in BOARDS[args.arm]))
    print(f"home: sending straight / closed for {HOME_S:g} s (the node captures it)")
    t_end = time.monotonic() + HOME_S
    while time.monotonic() < t_end:
        send((0.0, 0.0, 0.0, 1.0), 0.0)
        time.sleep(1.0 / RATE_HZ)

    stop = threading.Event()

    def reader():
        print('type "roll pitch yaw [jaw]" (deg, deg, deg, %) and Enter; empty line = straight; Ctrl+C = back and quit')
        for line in sys.stdin:
            try:
                vals = [float(v) for v in line.split()] or [0.0, 0.0, 0.0, 0.0]
                vals = (vals + [0.0] * 4)[:4]
                if any(abs(v) > lim for v, lim in zip(vals, LIMITS)):
                    print("beyond the node's limits (roll 300, pitch 65, yaw 87.5)")
                    continue
                with lock:
                    target[:] = vals
            except ValueError:
                print('expected numbers: "roll pitch yaw [jaw]"')
        stop.set()
    if args.interactive:
        target[:] = [0.0, 0.0, 0.0, 0.0]
        threading.Thread(target=reader, daemon=True).start()

    def watcher(path):
        last = None
        while not stop.is_set():
            try:
                lines = [ln for ln in Path(path).read_text().splitlines() if ln.strip()]
                vals = [float(v) for v in lines[-1].split()] if lines else []
            except (OSError, ValueError):
                vals = None
            if vals is not None:
                vals = (vals + [0.0] * 4)[:4]
                if vals != last:
                    if any(abs(v) > lim for v, lim in zip(vals, LIMITS)):
                        print(f"{vals}: beyond the node's limits, ignored")
                    else:
                        print(f"new target from {path}: roll {vals[0]:g} pitch {vals[1]:g} yaw {vals[2]:g} jaw {vals[3]:g}%")
                        with lock:
                            target[:] = vals
                    last = vals
            time.sleep(0.2)
    if args.watch:
        target[:] = [0.0, 0.0, 0.0, 0.0]
        threading.Thread(target=watcher, args=(args.watch,), daemon=True).start()

    last_print = 0.0
    step = args.speed / RATE_HZ
    try:
        while not stop.is_set():
            with lock:
                goal = list(target)
            for i in range(4):
                cur[i] += max(-step, min(step, goal[i] - cur[i]))
            send(master_quaternion(args.arm, *cur[:3]), cur[3])
            now = time.monotonic()
            if now - last_print > 0.5:
                m = measured["v"]
                meas = (" | node reports " + ", ".join(f"{k} {math.degrees(v) if k != 'jaw' else v:.1f}"
                                                       for k, v in m.items())) if m else " | (no joint_states yet)"
                print(f"commanded roll {cur[0]:6.1f}  pitch {cur[1]:6.1f}  yaw {cur[2]:6.1f}  jaw {cur[3]:5.1f}%{meas}")
                last_print = now
            time.sleep(1.0 / RATE_HZ)
    except KeyboardInterrupt:
        pass
    print("returning to straight / closed ...")
    while any(abs(c) > 1e-6 for c in cur):
        for i in range(4):
            cur[i] += max(-step, min(step, -cur[i]))
        send(master_quaternion(args.arm, *cur[:3]), cur[3])
        time.sleep(1.0 / RATE_HZ)
    for _ in range(50):
        send((0.0, 0.0, 0.0, 1.0), 0.0)
        time.sleep(1.0 / RATE_HZ)
    node.destroy_node()
    rclpy.shutdown()
    print("done: straight and closed")


if __name__ == "__main__":
    main()
