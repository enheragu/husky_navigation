#!/usr/bin/env python3
"""Continuity check of a recorded odometry (odomcheck.continuity): rate, gaps > --max-gap, steps > --max-step.

  check_odometry.py <odom.bag> [--topic /Odometry] [--max-gap 0.5] [--max-step 1.0] [--json out.json]

Prints one summary line (+ the first gaps / jumps) and exits 1 if the odometry is not continuous: such a
trajectory must not reach a map session. Needs rosbags + numpy (Python 3.8 or 3.12).
"""
import argparse
import json
import os
import sys
from pathlib import Path

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
from husky_nav_replay.odomcheck import continuity  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("bag")
    ap.add_argument("--topic", default="/Odometry")
    ap.add_argument("--max-gap", type=float, default=0.5)
    ap.add_argument("--max-step", type=float, default=1.0)
    ap.add_argument("--json")
    a = ap.parse_args()
    from rosbags.highlevel import AnyReader
    t, p = [], []
    with AnyReader([Path(a.bag)]) as r:
        conns = [c for c in r.connections if c.topic == a.topic]
        if not conns:
            sys.exit("no %s in %s" % (a.topic, a.bag))
        for conn, _, raw in r.messages(connections=conns):
            m = r.deserialize(raw, conn.msgtype)
            t.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
            q = m.pose.pose.position
            p.append((q.x, q.y, q.z))
    res = continuity(t, p, a.max_gap, a.max_step)
    res["bag"], res["topic"] = a.bag, a.topic
    if a.json:
        with open(a.json, "w") as f:
            json.dump(res, f, indent=1)
    print("%s: %s - %d poses, %.0f s, %.2f Hz, %d gaps > %.1f s (%.1f s), %d steps > %.1f m (max %.2f m), path %.0f m, "
          "z %.1f..%.1f m%s" % ("OK" if res["ok"] else "FAIL", a.bag, res["n"], res.get("span_s", 0), res.get("rate_hz") or 0,
                                res.get("n_gaps", 0), a.max_gap, res.get("gap_total_s", 0), res.get("n_jumps", 0),
                                a.max_step, res.get("max_step_m", 0), res.get("path_m", 0), res.get("z_min", 0),
                                res.get("z_max", 0), "" if res["ok"] else " (" + res.get("reason", "") + ")"))
    sys.exit(0 if res["ok"] else 1)


if __name__ == "__main__":
    main()
