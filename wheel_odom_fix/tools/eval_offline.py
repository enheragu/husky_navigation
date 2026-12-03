#!/usr/bin/env python3
"""Offline evaluation of wheel_odom_fix on a recorded outing (no ROS, no bag read: uses the small.npz extract).

  eval_offline.py <small.npz> <out dir> --kiss <kiss_poses_tum.txt> [--fastlio <odom.bag|tum.txt> --fastlio-end S]
                  [--extra name=tum.txt ...]

Runs the core with several configurations and compares every 2D trajectory (base_link, odom frame) against the LiDAR
trajectories: ATE after a 2D rigid alignment, and the KITTI-style drift over 100 m windows (translation % and yaw).
Also fits the wheel speed scale, the skid-steer effective track width and the UM7 / gyro yaw errors.
small.npz keys: joint_states [t, pos x4, vel x4 (FL, FR, RL, RR)], imu__data [t_bag, t_hdr, wx, wy, wz, ax, ay, az,
qx, qy, qz, qw], husky_velocity_controller__odom / odometry__* [t, x, y, z, qx, qy, qz, qw, vx, wz].
Writes <out>/eval.json and <out>/eval.png (if matplotlib is importable). Python 3.8+, numpy.
"""
import argparse
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
from wheel_odom_fix.core import Config, WheelOdomFix  # noqa: E402

JOINTS = ("front_left_wheel", "front_right_wheel", "rear_left_wheel", "rear_right_wheel")
# lever arms in base_link (URDF 2026-11-30): os_sensor (0.0062, 0, 0.825); os_imu = os_sensor + (6.253, -11.775) mm
SENSOR_XY = (0.0062, 0.0)
OS_IMU_XY = (0.0062 + 0.006253, -0.011775)


def quat_yaw(q):
    x, y, z, w = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def to_base(t, xy, yaw, lever):
    """Pose of a frame mounted at `lever` (base_link coords, no rotation) -> base_link position."""
    c, s = np.cos(yaw), np.sin(yaw)
    return t, np.c_[xy[:, 0] - (c * lever[0] - s * lever[1]), xy[:, 1] - (s * lever[0] + c * lever[1])], yaw


def load_tum(path, dt=0.0, lever=SENSOR_XY):
    a = np.loadtxt(path)
    return to_base(a[:, 0] + dt, a[:, 1:3], quat_yaw(a[:, 4:8]), lever)


def load_odom_bag(path, topic="/Odometry"):
    from pathlib import Path
    from rosbags.highlevel import AnyReader
    rows = []
    with AnyReader([Path(path)]) as r:
        for c, _t, raw in r.messages(connections=[c for c in r.connections if c.topic == topic]):
            m = r.deserialize(raw, c.msgtype)
            p, q = m.pose.pose.position, m.pose.pose.orientation
            rows.append([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, p.z, q.x, q.y, q.z, q.w])
    return np.array(rows)


def align_se2(src, dst):
    """R, t minimizing |R src + t - dst| (2D Umeyama, no scale)."""
    ms, md = src.mean(0), dst.mean(0)
    h = (src - ms).T.dot(dst - md)
    u, _, vt = np.linalg.svd(h)
    r = vt.T.dot(u.T)
    if np.linalg.det(r) < 0:
        vt[1] *= -1
        r = vt.T.dot(u.T)
    return r, md - r.dot(ms)


def interp_traj(t_ref, t, xy, yaw):
    ok = (t_ref >= t[0]) & (t_ref <= t[-1])
    yu = np.unwrap(yaw)
    return ok, np.c_[np.interp(t_ref, t, xy[:, 0]), np.interp(t_ref, t, xy[:, 1])], np.interp(t_ref, t, yu)


def evaluate(ref, est, seg=100.0):
    tr, xyr, yawr = ref
    ok, xye, yawe = interp_traj(tr, est[0], est[1], est[2])
    tr, xyr, yawr, xye, yawe = tr[ok], xyr[ok], np.unwrap(yawr[ok]), xye[ok], yawe[ok]
    r, t = align_se2(xye, xyr)
    xya = xye.dot(r.T) + t
    err = np.linalg.norm(xya - xyr, axis=1)
    dyaw = math.atan2(r[1, 0], r[0, 0])
    yaw_err = np.degrees(np.angle(np.exp(1j * (yawe + dyaw - yawr))))
    # drift over `seg` m of reference path (each trajectory in its own frame at the window start)
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(xyr, axis=0), axis=1))]
    rel, rel_yaw = [], []
    step = max(1, int(len(s) / max(s[-1] / 5.0, 1)))  # a window start every ~5 m
    for i in range(0, len(s), step):
        j = np.searchsorted(s, s[i] + seg)
        if j >= len(s):
            break
        def local(xy, yaw):
            d = xy[j] - xy[i]
            c, sn = math.cos(yaw[i]), math.sin(yaw[i])
            return np.array([c * d[0] + sn * d[1], -sn * d[0] + c * d[1]])
        rel.append(np.linalg.norm(local(xye, yawe) - local(xyr, yawr)))
        rel_yaw.append(abs(math.degrees(math.atan2(math.sin((yawe[j] - yawe[i]) - (yawr[j] - yawr[i])),
                                                   math.cos((yawe[j] - yawe[i]) - (yawr[j] - yawr[i]))))))
    rel, rel_yaw = np.array(rel), np.array(rel_yaw)
    path_est = float(np.sum(np.linalg.norm(np.diff(xye, axis=0), axis=1)))
    return {
        "ate_rmse_m": float(np.sqrt(np.mean(err ** 2))), "ate_median_m": float(np.median(err)),
        "ate_p95_m": float(np.percentile(err, 95)), "ate_max_m": float(err.max()),
        "yaw_err_rmse_deg": float(np.sqrt(np.mean(yaw_err ** 2))),
        "per100m_trans_err_pct": {"median": float(np.median(rel)) if len(rel) else None,
                                  "rmse": float(np.sqrt(np.mean(rel ** 2))) if len(rel) else None,
                                  "p95": float(np.percentile(rel, 95)) if len(rel) else None},
        "per100m_yaw_err_deg": {"median": float(np.median(rel_yaw)) if len(rel) else None,
                                "p95": float(np.percentile(rel_yaw, 95)) if len(rel) else None},
        "windows": int(len(rel)), "path_ref_m": float(s[-1]), "path_est_m": path_est,
        "span_s": [float(tr[0]), float(tr[-1])], "_aligned": (tr, xya),
    }


def run_core(d, use_imu=True, **cfg):
    js, imu = d["joint_states"], d["imu__data"]
    core = WheelOdomFix(Config(**cfg))
    # merge both streams by time (IMU by header stamp, wheels by record time, like the node's callbacks)
    ev = [(r[1], 0, i) for i, r in enumerate(imu)] + [(r[0], 1, i) for i, r in enumerate(js)]
    ev.sort()
    out = []
    for t, kind, i in ev:
        if kind == 0:
            if use_imu:
                r = imu[i]
                core.on_imu(r[1], r[4], tuple(r[8:12]))
        else:
            st = core.on_joints(t, JOINTS, js[i, 5:9])
            if st is not None:
                out.append((st.t, st.x, st.y, st.yaw, st.v, st.wz))
    o = np.array(out)
    return (o[:, 0], o[:, 1:3], o[:, 3]), core


def odom_from_npz(a):
    return a[:, 0], a[:, 1:3], quat_yaw(a[:, 4:8])


def fit_params(d, ref):
    """Speed scale, effective track width and the UM7 yaw / gyro errors against a LiDAR trajectory."""
    tr, xyr, yawr = ref
    js, imu = d["joint_states"], d["imu__data"]
    r = 0.1651
    grid = np.arange(tr[0] + 1, tr[-1] - 1, 0.5)
    vref = np.linalg.norm(np.diff(np.c_[np.interp(grid, tr, xyr[:, 0]), np.interp(grid, tr, xyr[:, 1])], axis=0),
                          axis=1) / 0.5
    wref = np.diff(np.interp(grid, tr, np.unwrap(yawr))) / 0.5
    gm = 0.5 * (grid[1:] + grid[:-1])
    vl = r * 0.5 * (js[:, 5] + js[:, 7])
    vr = r * 0.5 * (js[:, 6] + js[:, 8])
    vw = np.interp(gm, js[:, 0], 0.5 * (vl + vr))
    dv = np.interp(gm, js[:, 0], vr - vl)
    m = (vw > 0.3) & (np.abs(wref) < 0.05)
    scale = float(np.sum(vref[m] * vw[m]) / np.sum(vw[m] ** 2))
    m2 = np.abs(wref) > 0.2
    track = float(np.sum(dv[m2] ** 2) / np.sum(dv[m2] * wref[m2]))
    yaw_um7 = np.unwrap(quat_yaw(imu[:, 8:12]))
    yu = np.interp(tr, imu[:, 1], yaw_um7)
    dy = np.unwrap(yawr) - yu
    off = math.atan2(np.mean(np.sin(dy)), np.mean(np.cos(dy)))
    res = np.degrees(np.angle(np.exp(1j * (dy - off))))
    gz = np.interp(gm, imu[:, 1], imu[:, 4])
    still = np.abs(vw) < 0.01
    return {"speed_scale_vs_lidar": scale, "straight_windows": int(m.sum()),
            "track_width_eff_m": track, "turn_windows": int(m2.sum()),
            "um7_yaw_minus_lidar": {"offset_deg": math.degrees(off), "std_deg": float(np.std(res)),
                                    "p95_abs_deg": float(np.percentile(np.abs(res), 95)),
                                    "max_abs_deg": float(np.abs(res).max())},
            "gyro_z_minus_lidar_rate_mean_rad_s": {"moving": float(np.mean((gz - wref)[~still])),
                                                   "still": float(np.mean((gz - wref)[still])) if still.any() else None}}


def gyro_analysis(d, ref):
    """Why integrating the UM7 gyro fails: time bases, sign/scale vs the LiDAR yaw rate, bias at true standstills
    over the outing (both wheel sides still, so pivot turns are excluded), integrated error growth; same for the
    Ouster IMU gyro (os_imu z is up, aligned with base_link)."""
    tr, _, yawr = ref
    js, imu = d["joint_states"], d["imu__data"]
    out = {"um7_header_minus_record_ms": [float(v) for v in np.percentile((imu[:, 1] - imu[:, 0]) * 1e3, [1, 50, 99])],
           "um7_dt_ms": [float(v) for v in np.percentile(np.diff(imu[:, 1]) * 1e3, [0, 50, 100])]}
    grid = np.arange(tr[0] + 1, tr[-1] - 1, 1.0)
    wref = np.diff(np.interp(grid, tr, np.unwrap(yawr)))
    gm = grid[:-1] + 0.5
    lr = np.abs(np.c_[np.interp(gm, js[:, 0], js[:, 5]), np.interp(gm, js[:, 0], js[:, 6])]).max(1)
    still = lr < 0.02
    for key, a, tcol in (("um7", imu, 1), ("ouster", d.get("ouster__imu"), 1)):
        if a is None:
            continue
        cs = np.r_[0, np.cumsum(a[:-1, 4] * np.diff(a[:, tcol]))]
        g = np.diff(np.interp(grid, a[:, tcol], cs))
        mov = ~still
        k = np.linalg.lstsq(np.c_[wref[mov], np.ones(mov.sum())], g[mov], rcond=None)[0]
        segs = []
        idx = np.flatnonzero(still)
        for grp in np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1):
            if len(grp) >= 5:
                segs.append({"t_rel_s": [float(gm[grp[0]] - tr[0]), float(gm[grp[-1]] - tr[0])],
                             "gyro_mean_rad_s": float(g[grp].mean()), "lidar_rate_rad_s": float(wref[grp].mean())})
        err = np.cumsum(g - wref)
        out[key] = {"fit_moving": {"scale": float(k[0]), "offset_rad_s": float(k[1])},
                    "mean_error_moving_rad_s": float(np.mean((g - wref)[mov])),
                    "standstills": segs,
                    "integrated_minus_lidar_deg_every_200s": [float(np.degrees(err[i])) for i in range(0, len(err), 200)],
                    "integrated_minus_lidar_deg_end": float(np.degrees(err[-1]))}
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("npz")
    ap.add_argument("out")
    ap.add_argument("--kiss", required=True)
    ap.add_argument("--kiss-dt", type=float, default=0.05, help="KISS pose = scan start + 50 ms (mid-scan deskew)")
    ap.add_argument("--fastlio", default=None)
    ap.add_argument("--fastlio-end", type=float, default=None, help="relative s after which FAST-LIO is not trusted")
    ap.add_argument("--scale", type=float, default=None, help="speed scale for the main config (default: fitted)")
    ap.add_argument("--extra", action="append", default=[],
                    help="more trajectories: 'label=file.bag:/topic' (nav_msgs/Odometry) or 'label=file.tum'")
    ap.add_argument("--only-extra", action="store_true", help="skip the built-in core variants")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    d = dict(np.load(a.npz, allow_pickle=True))
    refs = {"kiss": load_tum(a.kiss, a.kiss_dt)}
    if a.fastlio:
        fl = load_odom_bag(a.fastlio) if a.fastlio.endswith(".bag") else np.loadtxt(a.fastlio)
        if a.fastlio_end:
            fl = fl[fl[:, 0] <= fl[0, 0] + a.fastlio_end]
        refs["fastlio"] = to_base(fl[:, 0], fl[:, 1:3], quat_yaw(fl[:, 4:8]), OS_IMU_XY)
    fit = fit_params(d, refs["kiss"])
    fits = {"kiss": fit, "gyro_analysis_vs_kiss": gyro_analysis(d, refs["kiss"])}
    if "fastlio" in refs:
        fits["fastlio"] = fit_params(d, refs["fastlio"])
    scale = a.scale or round(fit["speed_scale_vs_lidar"], 3)
    track = round(fit["track_width_eff_m"], 2)
    variants = {
        "um7 yaw (scale %.3f)" % scale: dict(speed_scale=scale, track_width_eff=track, yaw_source="um7"),
        "um7 yaw, scale 1.0": dict(speed_scale=1.0, track_width_eff=track, yaw_source="um7"),
        "fused tau 20 s": dict(speed_scale=scale, track_width_eff=track, yaw_source="fused", fused_tau=20.0,
                               gyro_scale=1.04),
        "fused tau 60 s": dict(speed_scale=scale, track_width_eff=track, yaw_source="fused", fused_tau=60.0,
                               gyro_scale=1.04),
        "fused tau 120 s": dict(speed_scale=scale, track_width_eff=track, yaw_source="fused", fused_tau=120.0,
                                gyro_scale=1.04),
        "gyro + standstill bias": dict(speed_scale=scale, yaw_source="gyro", track_width_eff=track, gyro_scale=1.04),
        "gyro, no bias update": dict(speed_scale=scale, yaw_source="gyro", zupt=False, track_width_eff=track),
        "wheels only, no IMU (track %.2f m)" % track: dict(speed_scale=scale, track_width_eff=track, _no_imu=True),
    }
    trajs = {}
    cores = {}
    if a.only_extra:
        variants = {}
    for name, cfg in variants.items():
        use_imu = not cfg.pop("_no_imu", False)
        trajs[name], cores[name] = run_core(d, use_imu, **cfg)
    for k, label in (("husky_velocity_controller__odom", "controller odom (robot)"),
                     ("odometry__dead_reckoning", "EKF dead_reckoning (robot)"),
                     ("odometry__combined", "EKF combined (robot, with GNSS)")):
        if k in d:
            trajs[label] = odom_from_npz(d[k])
    for e in a.extra:
        label, path = e.split("=", 1)
        if ".bag:" in path:
            bag, topic = path.split(".bag:", 1)
            o = load_odom_bag(bag + ".bag", topic)
        else:
            o = np.loadtxt(path)
        trajs[label] = (o[:, 0], o[:, 1:3], quat_yaw(o[:, 4:8]))
    res = {"fit": fits, "config": {"speed_scale": scale, "track_width_eff": track}, "results": {}}
    for rname, ref in refs.items():
        res["results"][rname] = {}
        for name, tr in trajs.items():
            e = evaluate(ref, tr)
            e.pop("_aligned")
            res["results"][rname][name] = e
    for name, c in cores.items():
        res.setdefault("core_stats", {})[name] = {"rejected": c.n_rejected, "gaps": c.n_gaps,
                                                 "bias_updates": c.n_bias_updates, "final_bias": c.bias,
                                                 "gated": c.n_gated, "resets": c.n_resets}
    with open(os.path.join(a.out, "eval.json"), "w") as f:
        json.dump(res, f, indent=1)
    for rname in res["results"]:
        print("== vs %s" % rname)
        for name, e in res["results"][rname].items():
            print("  %-38s ATE %7.2f m  (p95 %7.2f)  per-100m %5.2f %% (p95 %5.2f)  yaw/100m %5.2f deg  path %6.0f m" % (
                name, e["ate_rmse_m"], e["ate_p95_m"], e["per100m_trans_err_pct"]["median"] or -1,
                e["per100m_trans_err_pct"]["p95"] or -1, e["per100m_yaw_err_deg"]["median"] or -1, e["path_est_m"]))
    print(json.dumps(fits, indent=1))
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 2, figsize=(16, 8))
        ref = refs["kiss"]
        ax[0].plot(ref[1][:, 0], ref[1][:, 1], "k", lw=2, label="KISS-ICP (LiDAR)")
        for name in [n for n in trajs if n.startswith("um7 yaw (") or n.startswith("EKF proposed") or "controller" in n
                     or "dead_reckoning" in n]:
            e = evaluate(ref, trajs[name])
            ax[0].plot(e["_aligned"][1][:, 0], e["_aligned"][1][:, 1], lw=1, label=name)
            tt, xya = e["_aligned"]
            ok, xyr, _ = interp_traj(tt, ref[0], ref[1], ref[2])
            ax[1].plot(tt - tt[0], np.linalg.norm(xya - xyr, axis=1), label=name)
        ax[0].axis("equal")
        ax[0].legend(fontsize=8)
        ax[0].set_title("2D trajectories aligned to KISS-ICP")
        ax[1].set_xlabel("s")
        ax[1].set_ylabel("position error after alignment (m)")
        ax[1].set_yscale("log")
        ax[1].legend(fontsize=8)
        fig.tight_layout()
        fig.savefig(os.path.join(a.out, "eval.png"), dpi=90)
    except ImportError:
        pass
    print("->", os.path.join(a.out, "eval.json"))


if __name__ == "__main__":
    main()
