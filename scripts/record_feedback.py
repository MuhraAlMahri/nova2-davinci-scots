#!/usr/bin/env python3
"""
Record both arms' feedback (port 30004, READ ONLY: nothing is ever sent) while a run streams from elsewhere
(2026-12-31: the joint speed / acceleration the real arms reach, for scripts/joint_accel_report.py).

    python scripts/record_feedback.py results/hardware/feedback_<name> [--seconds 900]

Saves <out>/feedback.npz (same columns as HardwareRobot.feedback_log) every 5 s and at the end (Ctrl+C / SIGTERM /
--seconds). Copy the run's servoj_commands.txt next to it to compare with what was sent.
"""

import argparse
import signal
import socket
import sys
import threading
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from nova2scots import config, live  # noqa: E402

STOP = threading.Event()


def reader(ip, rows, info):
    while not STOP.is_set():
        try:
            with socket.create_connection((ip, live.PORTS["feedback"]), timeout=1.0) as s:
                s.settimeout(1.0)
                buf, first, bad = b"", True, 0
                info["connects"] += 1
                while not STOP.is_set():
                    data = s.recv(live.PACKET * 4)
                    if not data:
                        raise ConnectionError("closed")
                    buf += data
                    n = len(buf) // live.PACKET
                    if n == 0:
                        continue
                    pkts, buf = buf[:n * live.PACKET], buf[n * live.PACKET:]
                    if first:                                     # the first read may start mid-packet
                        first = False
                        continue
                    now = time.monotonic()
                    for i in range(n):
                        row = live.parse_joint_log(pkts[i * live.PACKET:(i + 1) * live.PACKET], True)
                        if row is None:
                            bad += 1
                            info["bad"] += 1
                            if bad >= live.RESYNC_AFTER:
                                raise ConnectionError("misaligned: reconnecting")
                            continue
                        bad = 0
                        rows.append((now,) + row)
        except (OSError, ConnectionError) as e:
            info["error"] = str(e)
            time.sleep(0.2)


def save(out, rows):
    np.savez_compressed(out / "feedback.npz", **{a: np.array(list(r), float).reshape(-1, 32) for a, r in rows.items()})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--seconds", type=float, default=900.0)
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    cfg = config.load()
    rows = {a: [] for a in ("right", "left")}
    info = {a: {"connects": 0, "bad": 0, "error": ""} for a in rows}
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: STOP.set())
    for a in rows:
        threading.Thread(target=reader, args=(cfg.arms[a].ip, rows[a], info[a]), daemon=True).start()
    t0 = time.monotonic()
    last = t0
    while not STOP.is_set() and time.monotonic() - t0 < args.seconds:
        time.sleep(0.2)
        if time.monotonic() - last > 5.0:
            save(out, rows)
            last = time.monotonic()
            print(f"{time.monotonic() - t0:6.0f} s  packets " + ", ".join(f"{a} {len(r)}" for a, r in rows.items())
                  + f"  {info}", flush=True)
    STOP.set()
    time.sleep(0.3)
    save(out, rows)
    print(f"saved {out / 'feedback.npz'}: " + ", ".join(f"{a} {len(r)} packets" for a, r in rows.items()), flush=True)


if __name__ == "__main__":
    main()
