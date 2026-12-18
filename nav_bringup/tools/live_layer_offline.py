#!/usr/bin/env python3
"""DEV tool: the live traversability layer (nav_bringup.live_layer) offline on decoded scan segments
(tools/extract_scans.py) with a FAST-LIO trajectory (lidar_localization tools/record_fastlio.py odom_*.npz).
No ROS. CPU time per stage (process time: not inflated by other jobs on the core), false positives on the path the robot actually drove next, renders.

  live_layer_offline.py --scans <seg.npz> --odom <fastlio_rec dir> --out <dir> [--update-every 2] [--render-every 5]
      [--params live.yaml] [--max-scans N] [--every 2] [--near-out near.npz]

False positives: at every update, the robot footprint (shrunk by --fp-margin) swept along the NEXT --ahead metres of
the FAST-LIO trajectory; lethal cells there are cells the robot drove through moments later (unless a person / object
left in between; reported per update with the distance ahead)."""
import argparse
import glob
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
for p in ("../src", "../../umh_map_builder/src", "../../map_session_logger/src"):
    sys.path.insert(0, os.path.join(HERE, p))

from map_session_logger.extrinsics import T_BASE_IMU, T_BASE_SENSOR, T_IMU_SENSOR  # noqa: E402
from map_session_logger.geometry import Trajectory, inv, pose_matrix, transform  # noqa: E402
from nav_bringup import live_layer as LL  # noqa: E402
from umh_map_builder import products as PRD  # noqa: E402
from umh_map_builder import traversability as T  # noqa: E402


def load_odom(d):
    S, Tt, Q = [], [], []
    for f in sorted(glob.glob(os.path.join(d, "odom_*.npz"))):
        z = np.load(f)
        S.append(z["stamp"])
        Tt.append(z["t"])
        Q.append(z["q"])
    S = np.concatenate(S)
    return Trajectory(S, pose_matrix(np.concatenate(Tt), np.concatenate(Q)))


class StaticMap(object):
    """Static products of a map version in the FAST-LIO world frame of this run: SE(2) + z offset fitted between the
    FAST-LIO base_link poses and the version's corrected trajectory of the same session (keyframes)."""

    def __init__(self, map_root, version, session, traj, t0, t1, margin=60.0):
        import csv
        vdir = os.path.join(map_root, version)
        rows = list(csv.DictReader(open(os.path.join(vdir, "trajectories", "%s_base_link.csv" % session))))
        K = np.array([[float(r["stamp"]), float(r["x"]), float(r["y"]), float(r["z"])] for r in rows])
        K = K[(K[:, 0] > t0 - margin) & (K[:, 0] < t1 + margin)]
        Tf, ok = traj.interpolate(K[:, 0], max_gap=0.25)
        B = (Tf @ inv(T_BASE_IMU))[:, :3, 3]
        K, B = K[ok], B[ok]
        a, b = B[:, :2] - B[:, :2].mean(0), K[:, 1:3] - K[:, 1:3].mean(0)
        H = a.T @ b
        U, _, Vt = np.linalg.svd(H)
        R = (U @ Vt).T
        if np.linalg.det(R) < 0:
            Vt[-1] *= -1
            R = (U @ Vt).T
        self.R = R
        self.t = K[:, 1:3].mean(0) - R @ B[:, :2].mean(0)
        self.dz = float(np.median(K[:, 3] - B[:, 2]))
        self.rms = float(np.sqrt(np.mean(np.sum((B[:, :2] @ R.T + self.t - K[:, 1:3]) ** 2, 1))))
        M = B[:, :2] @ R.T + self.t
        lo, hi = M.min(0) - 25, M.max(0) + 25
        self.grid, self.L = PRD.read_layers(vdir, "traversability", ["cls", "reasons"], lo, hi)
        _, self.Ed = PRD.read_layers(vdir, "elevation", ["driven", "obstacle_h", "overhang_h"], lo, hi)

    def to_map(self, xy):
        return np.asarray(xy)[:, :2] @ self.R.T + self.t

    def lookup(self, xy):
        q = self.to_map(xy)
        i, j, ok = self.grid.index(q)
        out = {"cls": np.zeros(len(q), np.uint8), "reasons": np.zeros(len(q), np.uint16),
               "driven": np.zeros(len(q), np.uint8)}
        out["cls"][ok] = self.L["cls"][j[ok], i[ok]]
        out["reasons"][ok] = self.L["reasons"][j[ok], i[ok]]
        out["driven"][ok] = self.Ed["driven"][j[ok], i[ok]]
        out["inside"] = ok
        return out


def render(path, res, T_wb, future, scan_pts=None, static=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    g = res["grid"]
    rgb = np.full(g.shape + (3,), 0.85)
    rgb[res["free"]] = (1.0, 1.0, 1.0)
    rgb[res["lethal"]] = (0.85, 0.1, 0.1)
    rgb[(res["reasons"] & LL.R_DROP) > 0] = (0.6, 0.0, 0.6)
    st = (res["reasons"] & T.R_STEP) > 0
    rgb[st & res["lethal"]] = (0.95, 0.55, 0.0)
    rgb[res["hint"]] = (0.6, 0.8, 1.0)
    fig, ax = plt.subplots(1, 3 if static is not None else 2, figsize=(24 if static is not None else 16, 8))
    ax[0].imshow(rgb, origin="lower", extent=g.extent, interpolation="nearest")
    ax[0].plot(future[:, 0], future[:, 1], "b-", lw=1)
    ax[0].plot(T_wb[0, 3], T_wb[1, 3], "bo")
    ax[0].set_title("red obstacle, orange step, purple drop, blue = footprint hint; line = next path")
    ov = res["elev"]["overhang_h"]
    G = res["elev"]["ground_z"]
    im = ax[1].imshow(G - T_wb[2, 3], origin="lower", extent=g.extent, cmap="terrain", vmin=-1.5, vmax=0.5)
    ax[1].contour(np.isfinite(ov), levels=[0.5], extent=g.extent, colors="k", linewidths=0.5)
    plt.colorbar(im, ax=ax[1], fraction=0.04, label="ground z - base_link z (m); contour: overhang")
    if static is not None:
        Xc, Yc = g.centers()
        lk = static.lookup(np.c_[Xc.ravel(), Yc.ravel()])
        cl = lk["cls"].reshape(g.shape)
        srgb = np.full(g.shape + (3,), 0.85)
        srgb[cl == T.FREE] = (1, 1, 1)
        srgb[cl == T.COSTLY] = (1.0, 0.95, 0.7)
        srgb[cl == T.LETHAL] = (0.85, 0.1, 0.1)
        srgb[(lk["driven"].reshape(g.shape) > 0) & (cl != T.LETHAL)] = (0.75, 0.9, 0.75)
        ax[2].imshow(srgb, origin="lower", extent=g.extent, interpolation="nearest")
        ax[2].plot(future[:, 0], future[:, 1], "b-", lw=1)
        ax[2].set_title("static map (v0002) in this frame: red lethal, green driven, yellow costly")
    for a in ax:
        a.set_aspect("equal")
    fig.tight_layout()
    fig.savefig(path, dpi=70)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scans", required=True)
    ap.add_argument("--odom", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--update-every", type=int, default=2)
    ap.add_argument("--render-every", type=float, default=5.0, help="seconds (0 = never)")
    ap.add_argument("--params")
    ap.add_argument("--max-scans", type=int, default=0)
    ap.add_argument("--every", type=int, default=1, help="use every n-th scan (the node's process_every)")
    ap.add_argument("--near-out", help="npz with the near-zone points of every update (world frame) and the poses")
    ap.add_argument("--ahead", type=float, default=4.0)
    ap.add_argument("--fp-margin", type=float, default=0.05)
    ap.add_argument("--map-root", default=os.environ.get("NAV_MAP_ROOT"), help="default $NAV_MAP_ROOT")
    ap.add_argument("--version", default="v0002")
    ap.add_argument("--session", default="husky_a200_2026-11-30_18h44m_fastlio")
    ap.add_argument("--T-base-body", type=float, nargs=7, metavar="V", help="os_imu in base_link, x y z qx qy qz qw (default: the URDF's of 2026-12-16)")
    a = ap.parse_args()
    if a.T_base_body:
        global T_BASE_IMU, T_BASE_SENSOR
        T_BASE_IMU = pose_matrix(np.array(a.T_base_body[:3]), np.array(a.T_base_body[3:]))
        T_BASE_SENSOR = T_BASE_IMU @ T_IMU_SENSOR
    if not a.map_root:
        ap.error("--map-root not given and NAV_MAP_ROOT not set (source dev/dev_env.sh)")
    os.makedirs(a.out, exist_ok=True)
    params = {}
    if a.params:
        import yaml
        params = yaml.safe_load(open(a.params)) or {}
    traj = load_odom(a.odom)
    z = np.load(a.scans)
    stamps = z["stamp_ns"] / 1e9
    XYZ, TC = z["xyz"], z["t_ns"]
    n_rings, n_cols = XYZ.shape[1], XYZ.shape[2]
    layer = LL.LiveLayer(params, T_base_sensor=T_BASE_SENSOR)
    near_t = {"near_scan": [], "near_points": []}            # the near zone's own share of add_scan / update
    for name in near_t:
        def timed(fn, acc):
            def w(*a, **k):
                tic = time.process_time()
                out = fn(*a, **k)
                acc.append(time.process_time() - tic)
                return out
            return w
        setattr(layer, "_" + name if name == "near_scan" else name, timed(getattr(layer, "_" + name if name == "near_scan"
                                                                             else name), near_t[name]))
    static = None
    if a.session:
        static = StaticMap(a.map_root, a.version, a.session, traj, stamps[0], stamps[-1])
        print("static map alignment rms %.2f m" % static.rms)
    agree = {"live_lethal": 0, "static_lethal": 0, "static_free": 0, "static_free_driven": 0, "static_unknown": 0,
             "static_obstacle_cells": 0, "static_obstacle_live_lethal": 0, "static_obstacle_live_free": 0}
    fp_static = {}
    timing = {"filter_deskew": [], "add_scan": [], "update": []}
    rows = []
    near_rec = {"t": [], "T_wb": [], "points": []}
    last_render = -1e9
    n = len(stamps) if a.max_scans <= 0 else min(a.max_scans, len(stamps))
    ring_idx = np.repeat(np.arange(n_rings), n_cols)
    col_idx = np.tile(np.arange(n_cols), n_rings)
    for k in range(0, n, a.every):
        s = stamps[k]
        tcol = TC[k].astype(np.int64)
        tcol = np.where(tcol > 2e8, 0, tcol) / 1e9 + s
        t_end = s + 0.1
        Ts, ok = traj.interpolate(np.array([s, t_end, s + 0.05]), max_gap=0.25)
        if not ok.all():
            continue
        tic = time.process_time()
        P = XYZ[k].reshape(-1, 3).astype(np.float64)
        keep, coarse = layer.scan_masks(P)
        Ws0, Ws1, Wmid = Ts[0] @ T_IMU_SENSOR, Ts[1] @ T_IMU_SENSOR, Ts[2] @ T_IMU_SENSOR
        Pw = LL.deskew_scan(P[keep], col_idx[keep], tcol, Ws0, Ws1, s, t_end)
        Ps = transform(inv(Wmid), Pw)
        timing["filter_deskew"].append(time.process_time() - tic)
        tic = time.process_time()
        st = layer.add_scan(Pw, Wmid, P_sensor=Ps, ring=ring_idx[keep], n_rings=n_rings, t=s, coarse=coarse)
        T_wb = Ts[1] @ inv(T_BASE_IMU)
        layer.add_pose(t_end, T_wb)
        timing["add_scan"].append(time.process_time() - tic)
        if (k // a.every) % a.update_every:
            continue
        tic = time.process_time()
        res = layer.update(T_wb)
        timing["update"].append(time.process_time() - tic)
        if a.near_out and res.get("near") is not None:
            near_rec["t"].append(s)
            near_rec["T_wb"].append(T_wb)
            near_rec["points"].append(res["near"].astype(np.float32))
        # future path of the robot (next a.ahead metres)
        tf = np.arange(t_end, t_end + 30.0, 0.1)
        Tf, okf = traj.interpolate(tf, max_gap=0.25)
        Tf = Tf[okf] @ inv(T_BASE_IMU)
        fx, fy = Tf[:, 0, 3], Tf[:, 1, 3]
        dist = np.r_[0, np.cumsum(np.hypot(np.diff(fx), np.diff(fy)))]
        m = dist <= a.ahead
        fyaw = np.arctan2(Tf[:, 1, 0], Tf[:, 0, 0])
        fut = T.densify_poses(fx[m], fy[m], fyaw[m], step=0.1) if m.sum() > 1 else np.c_[fx[m], fy[m], fyaw[m]]
        sw = T.sweep_footprint(fut, res["grid"], 0.99, 0.67, margin=a.fp_margin)
        fp = sw & res["lethal"]
        fp_d = None
        if fp.any():
            jj, ii = np.nonzero(fp)
            X = res["grid"].x0 + (ii + 0.5) * res["grid"].res
            Y = res["grid"].y0 + (jj + 0.5) * res["grid"].res
            fp_d = float(np.min(np.hypot(X - T_wb[0, 3], Y - T_wb[1, 3])))
        speed = dist[min(10, len(dist) - 1)] / 1.0 if len(dist) > 10 else 0.0
        if static is not None:
            g = res["grid"]
            Xc, Yc = g.centers()
            near = np.hypot(Xc - T_wb[0, 3], Yc - T_wb[1, 3]) <= 10.0
            lk = static.lookup(np.c_[Xc[near], Yc[near]])
            lv = res["lethal"][near]
            fr = res["free"][near]
            agree["live_lethal"] += int(lv.sum())
            agree["static_lethal"] += int((lv & (lk["cls"] == T.LETHAL)).sum())
            agree["static_free"] += int((lv & ((lk["cls"] == T.FREE) | (lk["cls"] == T.COSTLY))).sum())
            agree["static_free_driven"] += int((lv & (lk["cls"] != T.LETHAL) & (lk["driven"] > 0)).sum())
            agree["static_unknown"] += int((lv & (lk["cls"] == T.UNKNOWN)).sum())
            so = (lk["reasons"] & T.R_OBSTACLE) > 0
            agree["static_obstacle_cells"] += int(so.sum())
            agree["static_obstacle_live_lethal"] += int((so & lv).sum())
            agree["static_obstacle_live_free"] += int((so & fr).sum())
            if fp.any():
                jj, ii = np.nonzero(fp)
                lf = static.lookup(np.c_[g.x0 + (ii + 0.5) * g.res, g.y0 + (jj + 0.5) * g.res])
                for c, rsn, dv in zip(lf["cls"], lf["reasons"], lf["driven"]):
                    key = "%s%s" % (T.CLASS_NAMES[int(c)], "+driven" if dv else "")
                    fp_static[key] = fp_static.get(key, 0) + 1
        rows.append({"t": round(s - stamps[0], 2), "fp_cells": int(fp.sum()), "fp_min_dist_m": fp_d,
                     "swept_cells": int(sw.sum()), "speed": round(speed, 2), **res["stats"],
                     "cleared": st.get("cleared", 0), "voxels": st.get("voxels")})
        if a.render_every > 0 and (s - last_render >= a.render_every or fp.sum() > 0 and s - last_render > 1.0):
            last_render = s
            render(os.path.join(a.out, "frame_%07.2f.png" % (s - stamps[0])), res, T_wb, np.c_[fx[m], fy[m]],
                   static=static)
    summ = {k: {"median_ms": round(1e3 * float(np.median(v)), 1), "p95_ms": round(1e3 * float(np.percentile(v, 95)), 1),
                "n": len(v)} for k, v in timing.items() if v}
    fpu = [r for r in rows if r["fp_cells"] > 0]
    summ["updates"] = len(rows)
    summ["updates_with_fp"] = len(fpu)
    summ["moving_updates"] = sum(1 for r in rows if r["speed"] > 0.2)
    summ["moving_updates_with_fp"] = sum(1 for r in fpu if r["speed"] > 0.2)
    summ["static_agreement"] = agree
    summ["fp_cells_static_class"] = fp_static
    summ["static_alignment_rms_m"] = static.rms if static is not None else None
    summ["fp_times"] = [(r["t"], r["fp_cells"], r["fp_min_dist_m"]) for r in fpu][:200]
    for k, v in near_t.items():
        if v:
            summ[k] = {"mean_ms": round(1e3 * float(np.mean(v)), 1), "n": len(v)}
    hz = 10.0 / a.every
    if near_t["near_scan"]:
        summ["near_cores"] = round(hz * float(np.mean(near_t["near_scan"])) +
                                   hz / a.update_every * float(np.mean(near_t["near_points"] or [0.0])), 3)
    summ["cpu_cores"] = round(hz * (np.mean(timing["filter_deskew"]) + np.mean(timing["add_scan"])) +
                              hz / a.update_every * np.mean(timing["update"]), 3) if timing["update"] else None
    if a.near_out and near_rec["t"]:
        np.savez_compressed(a.near_out, t=np.array(near_rec["t"]), T_wb=np.array(near_rec["T_wb"]),
                            n=np.array([len(p) for p in near_rec["points"]]),
                            points=np.concatenate(near_rec["points"]) if near_rec["points"] else np.zeros((0, 3)))
    with open(os.path.join(a.out, "summary.json"), "w") as f:
        json.dump({"summary": summ, "rows": rows}, f, indent=1)
    print(json.dumps({k: v for k, v in summ.items() if k != "fp_times"}, indent=1))
    print("fp:", summ["fp_times"][:30])


if __name__ == "__main__":
    main()
