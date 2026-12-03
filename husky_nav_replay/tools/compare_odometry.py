#!/usr/bin/env python3
"""Compare FAST-LIO /Odometry trajectories by identical header stamps (same clouds -> same stamps).

  compare_odometry.py <out.json> NAME=bag[:topic] NAME=bag[:topic] ... [--span S] [--pairs a,b c,d]

Default pairs: every trajectory against the first one. Over the first --span seconds (from the first common stamp):
position difference raw (both start at identity in the first scan's IMU frame) and after a rigid 3D alignment,
yaw difference, path length, and how many stamps match. Needs rosbags + numpy (either env).
"""
import argparse
import json
from pathlib import Path

import numpy as np


def load(spec):
    name, path = spec.split("=", 1)
    topic = "/Odometry"
    if ".bag:" in path:
        path, topic = path.split(".bag:", 1)
        path += ".bag"
    from rosbags.highlevel import AnyReader
    rows = []
    with AnyReader([Path(path)]) as r:
        for c, _t, raw in r.messages(connections=[c for c in r.connections if c.topic == topic]):
            m = r.deserialize(raw, c.msgtype)
            p, q = m.pose.pose.position, m.pose.pose.orientation
            rows.append([m.header.stamp.sec * 1000000000 + m.header.stamp.nanosec, p.x, p.y, p.z, q.x, q.y, q.z, q.w])
    a = np.array(rows, dtype=object)
    return name, np.array([int(x) for x in a[:, 0]], dtype=np.int64), a[:, 1:].astype(np.float64)


def yaw(q):
    x, y, z, w = q.T
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def rigid(src, dst):
    ms, md = src.mean(0), dst.mean(0)
    u, _, vt = np.linalg.svd((src - ms).T.dot(dst - md))
    d = np.sign(np.linalg.det(vt.T.dot(u.T)))
    r = vt.T.dot(np.diag([1, 1, d])).dot(u.T)
    return src.dot(r.T) + (md - r.dot(ms))


def compare(a, b, span):
    (na, ta, pa), (nb, tb, pb) = a, b
    common = np.intersect1d(ta, tb)
    t0 = common[0]
    common = common[common <= t0 + int(span * 1e9)]
    ia, ib = np.searchsorted(ta, common), np.searchsorted(tb, common)
    in_a = (ta >= t0) & (ta <= common[-1])
    in_b = (tb >= t0) & (tb <= common[-1])
    xa, xb = pa[ia, :3], pb[ib, :3]
    d = np.linalg.norm(xa - xb, axis=1)
    dal = np.linalg.norm(rigid(xb, xa) - xa, axis=1)
    dy = np.degrees(np.angle(np.exp(1j * (yaw(pa[ia, 3:]) - yaw(pb[ib, 3:])))))
    path = float(np.sum(np.linalg.norm(np.diff(xa, axis=0), axis=1)))
    return {"a": na, "b": nb, "span_s": float((common[-1] - t0) / 1e9), "matched": int(len(common)),
            "poses_a_in_span": int(in_a.sum()), "poses_b_in_span": int(in_b.sum()), "path_a_m": path,
            "pos_diff_m": {"max": float(d.max()), "rms": float(np.sqrt(np.mean(d ** 2))), "end": float(d[-1]),
                           "p95": float(np.percentile(d, 95))},
            "pos_diff_after_rigid_alignment_m": {"max": float(dal.max()), "rms": float(np.sqrt(np.mean(dal ** 2)))},
            "end_diff_pct_of_path": float(100 * d[-1] / max(path, 1e-9)),
            "yaw_diff_deg": {"max_abs": float(np.abs(dy).max()), "rms": float(np.sqrt(np.mean(dy ** 2)))},
            "z_diff_end_m": float(xa[-1, 2] - xb[-1, 2])}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("traj", nargs="+")
    ap.add_argument("--span", type=float, default=300.0)
    ap.add_argument("--pairs", nargs="*", default=None)
    a = ap.parse_args()
    T = dict((t[0], t) for t in map(load, a.traj))
    names = [s.split("=", 1)[0] for s in a.traj]
    pairs = [p.split(",") for p in a.pairs] if a.pairs else [(names[0], n) for n in names[1:]]
    res = [compare(T[x], T[y], a.span) for x, y in pairs]
    for r in res:
        print("%-22s vs %-22s %5d matched, %6.1f s, path %6.1f m: pos diff max %.3f rms %.3f end %.3f m "
              "(%.2f %% of path), aligned rms %.3f m, yaw max %.2f deg" % (
                  r["a"], r["b"], r["matched"], r["span_s"], r["path_a_m"], r["pos_diff_m"]["max"],
                  r["pos_diff_m"]["rms"], r["pos_diff_m"]["end"], r["end_diff_pct_of_path"],
                  r["pos_diff_after_rigid_alignment_m"]["rms"], r["yaw_diff_deg"]["max_abs"]))
    with open(a.out, "w") as f:
        json.dump(res, f, indent=1)


if __name__ == "__main__":
    main()
