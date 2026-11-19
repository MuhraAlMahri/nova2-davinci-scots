"""
Fake instrument wrist read-back for testing the live I/O without the instruments: publishes what the fork's gripper
nodes publish (davinci_instrument_control instrument_state.py), on an isolated ROS domain.

    /instrument/<arm>/joint_states   sensor_msgs/JointState, name [roll, pitch, yaw, jaw], rad / open fraction, 10 Hz
                                     (the fork's locked mode rate)
    /instrument/<arm>/calibration    std_msgs/String (JSON), latched

    python -m nova2scots.fake_wrist --arms right left [--bend left:pitch:10:4:8] [--silence right:6:9]
      --bend arm:joint:deg:t0:t1   bend that wrist joint by deg between t0 and t1 (s after start)
      --silence arm:t0:t1          stop publishing that arm between t0 and t1 (a stale read-back)

Needs ROS 2 Humble sourced. Test helper only: it always publishes on ROS_DOMAIN_ID 87 with ROS_LOCALHOST_ONLY=1,
whatever the shell says, so it can never appear next to the real instrument nodes. The live I/O never publishes.
"""

import argparse
import json
import math
import os
import time

FAKE_ROS_DOMAIN = "87"           # the fake publishes ONLY here, localhost only: never next to the lab's instrument nodes


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--arms", nargs="+", default=["right", "left"])
    ap.add_argument("--rate", type=float, default=10.0)
    ap.add_argument("--bend", action="append", default=[])
    ap.add_argument("--silence", action="append", default=[])
    ap.add_argument("--held", action="append", default=[], help="arm:roll:pitch:yaw (deg): the wrist's resting pose (T8)")
    ap.add_argument("--duration", type=float, default=3600.0)
    args = ap.parse_args()
    os.environ["ROS_DOMAIN_ID"], os.environ["ROS_LOCALHOST_ONLY"] = FAKE_ROS_DOMAIN, "1"   # before rclpy loads
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    bends = [(a, j, math.radians(float(d)), float(t0), float(t1)) for a, j, d, t0, t1 in (b.split(":") for b in args.bend)]
    silences = [(a, float(t0), float(t1)) for a, t0, t1 in (b.split(":") for b in args.silence)]
    held = {h.split(":")[0]: [math.radians(float(v)) for v in h.split(":")[1:4]] for h in args.held}
    rclpy.init()
    node = rclpy.create_node("nova2scots_fake_wrist")
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pubs = {a: node.create_publisher(JointState, f"/instrument/{a}/joint_states", 10) for a in args.arms}
    cal = {a: node.create_publisher(String, f"/instrument/{a}/calibration", latched) for a in args.arms}
    for a in args.arms:
        cal[a].publish(String(data=json.dumps({"arm": a, "fake": True, "units": "roll/pitch/yaw rad, jaw open fraction"})))
    names = ["roll", "pitch", "yaw", "jaw"]
    t_start = time.monotonic()
    try:
        while time.monotonic() - t_start < args.duration:
            t = time.monotonic() - t_start
            for a in args.arms:
                if any(sa == a and t0 <= t < t1 for sa, t0, t1 in silences):
                    continue
                pos = list(held.get(a, [0.0, 0.0, 0.0])) + [0.0]
                for ba, j, rad, t0, t1 in bends:
                    if ba == a and t0 <= t < t1:
                        pos[names.index(j)] += rad
                msg = JointState(name=names, position=pos)
                msg.header.stamp = node.get_clock().now().to_msg()
                pubs[a].publish(msg)
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(1.0 / args.rate)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
