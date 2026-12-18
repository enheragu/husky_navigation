#!/usr/bin/env python3
"""Offline evaluation of lidar_localization on a recorded run (no ROS; Python 3.8 venv or 3.12).

  eval_offline.py --rec <fastlio_rec dir> --small <small.npz> --map-root <maps/umh> --version v0001 --db <placedb.npz>
                  --gt <tum in --gt-version> [--gt-version v0002] --out <dir>
                  [--start S] [--duration S] [--no-gnss] [--gnss-offset DX DY] [--prior T:X:Y:YAWDEG:SXY:SYAWDEG]
                  [--fault diverge:T | jump:T:DX:DY:DYAW | gap:T:DUR ...] [--params localization.yaml] [--est-offset 0]

Feeds the FAST-LIO recording (tools/record_fastlio.py) and the bag's light topics through the same Localizer as the
node (lidar_localization.offline.run) and compares the map pose of os_sensor with the ground truth (the run's
corrected trajectory, re-expressed in --version through the common keyframes when it comes from a later version).
Times (S, T) are seconds from the start of the recording. Writes <out>/summary.json, events.jsonl, result.npz and
plot.png."""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
for p in ("../src", "../../map_session_logger/src", "../../umh_map_builder/src"):
    sys.path.insert(0, os.path.join(HERE, p))

from map_session_logger.extrinsics import ANTENNA_IN_BASE, T_BASE_IMU, T_IMU_SENSOR  # noqa: E402
from map_session_logger.geometry import pose_matrix, rot_z  # noqa: E402
from map_session_logger.odometry_bag import read_odometry  # noqa: E402
from lidar_localization import evaluation as E  # noqa: E402
from lidar_localization.localizer import Localizer  # noqa: E402
from lidar_localization.maps import MapVersion, PlaceDB  # noqa: E402
from lidar_localization.offline import Faults, Recording, run  # noqa: E402


def ground_truth(args, mapv):
    gt_t, gt_T = E.load_tum(args.gt)
    info = {"file": args.gt, "version": args.gt_version or mapv.version}
    if args.gt_version and args.gt_version != mapv.version:
        B = MapVersion(args.map_root, args.gt_version, load_points=False)
        common = [s for s in mapv.sessions if s in B.sessions]
        kA = np.concatenate([np.load(os.path.join(mapv.dir, "graph", "poses_%s.npy" % s)) for s in common])
        kB = np.concatenate([np.load(os.path.join(B.dir, "graph", "poses_%s.npy" % s)) for s in common])
        gt_T, spread = E.reexpress(gt_T, kA, kB, radius=args.gt_radius)
        info.update({"reexpressed_via": common, "radius_m": args.gt_radius,
                     "defined_fraction": float(np.isfinite(gt_T[:, 0, 0]).mean()), "spread": E.stats(spread)})
    return gt_t, gt_T, info


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--rec", required=True)
    ap.add_argument("--small", required=True)
    ap.add_argument("--map-root", required=True)
    ap.add_argument("--version", default=None)
    ap.add_argument("--db", default=None)
    ap.add_argument("--gt", default=None)
    ap.add_argument("--gt-version", default=None)
    ap.add_argument("--gt-radius", type=float, default=20.0)
    ap.add_argument("--out", required=True)
    ap.add_argument("--start", type=float, default=0.0)
    ap.add_argument("--duration", type=float, default=None)
    ap.add_argument("--no-gnss", action="store_true")
    ap.add_argument("--gnss-offset", type=float, nargs=2, default=(0.0, 0.0))
    ap.add_argument("--prior", action="append", default=[])
    ap.add_argument("--fault", action="append", default=[])
    ap.add_argument("--odom-from", default=None, help="bag with the odometry of another FAST-LIO run of the same bag (used "
                    "until the localizer requests a FAST-LIO restart; then the recording, re-based)")
    ap.add_argument("--params", default=os.path.join(HERE, "..", "config", "localization.yaml"))
    ap.add_argument("--set", action="append", default=[], help="param=value overrides (YAML values)")
    ap.add_argument("--est-offset", type=float, default=0.0, help="estimate stamp -> ground truth's time (a trajectory "
                    "of a map made before v0008: -0.035 s; with the wrong one the yaw error grows with the turning rate)")
    ap.add_argument("--T-base-body", type=float, nargs=7, metavar="V", help="os_imu in base_link, x y z qx qy qz qw (default: the URDF's)")
    ap.add_argument("--antenna", type=float, nargs=3, default=ANTENNA_IN_BASE, help="GNSS antenna in base_link (default: the URDF's)")
    ap.add_argument("--no-plot", action="store_true")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    logf = open(os.path.join(a.out, "log.txt"), "w")

    def log(s):
        logf.write(s + "\n")
        logf.flush()

    params = {}
    if a.params and os.path.exists(a.params):
        with open(a.params) as f:
            params = yaml.safe_load(f) or {}
    for kv in a.set:
        k, v = kv.split("=", 1)
        params[k] = yaml.safe_load(v)
    t_wall = time.time()
    mapv = MapVersion(a.map_root, a.version, log=log)
    db = PlaceDB.load_or_build(a.db, mapv, log=log) if a.db else None
    rec = Recording(a.rec, a.small)
    t_from = rec.t0 + a.start
    t_to = t_from + a.duration if a.duration else None
    loc = Localizer(mapv, db, params, antenna_base=a.antenna, T_base_body=T_BASE_IMU if a.T_base_body is None
                    else pose_matrix(np.array(a.T_base_body[:3]), np.array(a.T_base_body[3:])),
                    lookup_odom_base=rec.ekf_lookup, log=log)
    priors = []
    for s in a.prior:
        t, x, y, yaw, sxy, syaw = [float(v) for v in s.split(":")]
        T = np.eye(4)
        T[:3, :3] = rot_z(math.radians(yaw))
        T[:3, 3] = [x, y, 0.0]
        priors.append((rec.t0 + t, T, sxy, math.radians(syaw)))
    other = None
    if a.odom_from:
        st, _, tq, _ = read_odometry(a.odom_from)
        other = (st, pose_matrix(tq[:, :3], tq[:, 3:]))
    faults = Faults(a.fault, rec.t0, replacement=other)
    print("running %s from %.0f s ..." % (a.out, a.start), flush=True)
    res = run(loc, rec, t_from, t_to, faults=faults, gnss=not a.no_gnss, gnss_offset=a.gnss_offset, priors=priors,
              progress=lambda t, l: print("  t=%.0f s  %s (%s)" % (t - rec.t0, l.status, l.reason), flush=True))
    t = res["t"]
    st = res["status"]
    est_sensor = res["T"] @ T_IMU_SENSOR
    summary = {"rec": a.rec, "map": mapv.version, "start_s": a.start, "duration_s": res["sim_s"], "gnss": not a.no_gnss,
               "gnss_offset": list(a.gnss_offset), "priors": a.prior, "faults": a.fault, "odom_from": a.odom_from,
               "cpu_s": res["cpu_s"], "cpu_cores_avg": res["cpu_s"] / max(res["sim_s"], 1e-9),
               "work_cpu_s": res["work_cpu_s"], "wall_s": time.time() - t_wall,
               "time_fraction": E.time_fractions(t, st)}
    # locks
    evs = res["events"]
    first = {}
    for e in evs:
        if e["kind"] in ("lock_tentative", "lock_confirmed") and e["kind"] not in first:
            first[e["kind"]] = e["t"] - t_from
    summary["time_to_first_lock_s"] = first.get("lock_tentative")
    summary["time_to_confirmed_s"] = first.get("lock_confirmed")
    summary["n_events"] = {k: sum(1 for e in evs if e["kind"] == k) for k in sorted(set(e["kind"] for e in evs))}
    rr = res["registrations"]
    summary["registrations"] = {"n": len(rr), "ok": sum(1 for r in rr if r.get("ok")),
                                "wide": sum(1 for r in rr if r.get("mode") == "wide"),
                                "corr_m": E.stats([r["corr_m"] for r in rr if r.get("ok")]),
                                "d2": E.stats([r["d2"] for r in rr if "d2" in r])}
    if a.gt:
        gt_t, gt_T, gi = ground_truth(a, mapv)
        m = (gt_t >= t[0]) & (gt_t <= t[-1]) if len(t) else np.zeros(len(gt_t), bool)
        gt_t, gt_T = gt_t[m], gt_T[m]
        err = E.errors_at(gt_t, gt_T, t, est_sensor, est_offset=a.est_offset)
        # status at each GT stamp
        j = np.clip(np.searchsorted(t, gt_t + a.est_offset), 0, len(t) - 1)
        st_gt = st[j]
        lk_gt = res["lock"][j]
        summary["gt"] = gi
        summary["errors"] = {"all_locked": {k: E.stats(v) for k, v in err.items()}}
        for s in ("OK", "DEGRADED", "OUT_OF_MAP", "LOST"):
            sel = st_gt == s
            if sel.any():
                summary["errors"][s] = {k: E.stats(v[sel]) for k, v in err.items()}
        summary["gt_coverage"] = {"gt_samples": int(len(gt_t)), "with_gt_defined": int(np.isfinite(gt_T[:, 0, 0]).sum()),
                                  "with_estimate": int(np.isfinite(err["xy"]).sum())}
        # wrong lock check: locked (OK) with xy error > 2 m; largest error while holding any lock (tentative too)
        bad = (st_gt == "OK") & (err["xy"] > 2.0)
        summary["ok_with_error_gt_2m"] = int(bad.sum())
        locked = lk_gt != "none"
        exy = np.where(locked, err["xy"], np.nan)
        summary["max_xy_error_locked"] = float(np.nanmax(exy)) if np.isfinite(exy).any() else None
        summary["max_yaw_error_locked_deg"] = float(np.nanmax(np.where(locked, err["yaw_deg"], np.nan))) \
            if np.isfinite(exy).any() else None
        np.savez_compressed(os.path.join(a.out, "errors.npz"), gt_t=gt_t, status=st_gt, lock=lk_gt, **err)
    np.savez_compressed(os.path.join(a.out, "result.npz"), t=t, status=st, lock=res["lock"], T=res["T"],
                        sxy=res["sxy"], syaw=res["syaw"], Tmo=res["Tmo"], segment=res["segment"])
    with open(os.path.join(a.out, "events.jsonl"), "w") as f:
        for e in evs:
            f.write(json.dumps(e, default=float) + "\n")
    with open(os.path.join(a.out, "registrations.jsonl"), "w") as f:
        for r in rr:
            f.write(json.dumps(r, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)) + "\n")
    with open(os.path.join(a.out, "summary.json"), "w") as f:
        json.dump(summary, f, indent=1, default=float)
    print(json.dumps({k: summary[k] for k in summary if k in ("time_fraction", "time_to_first_lock_s",
                                                              "time_to_confirmed_s", "cpu_cores_avg",
                                                              "ok_with_error_gt_2m")}, default=float))
    if "errors" in summary:
        for k, v in summary["errors"].items():
            print("  %-12s xy %s  yaw %s" % (k, {q: round(w, 3) for q, w in v["xy"].items()},
                                             {q: round(w, 2) for q, w in v["yaw_deg"].items()}))
    if not a.no_plot:
        try:
            plot(a.out, res, est_sensor, summary, a, t_from, gt=(gt_t, gt_T, err) if a.gt else None, mapv=mapv)
        except ImportError:
            pass


def plot(out, res, est_sensor, summary, a, t0, gt=None, mapv=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    colors = {"OK": "tab:green", "DEGRADED": "tab:orange", "OUT_OF_MAP": "tab:purple", "LOST": "tab:red"}
    fig, ax = plt.subplots(1, 2, figsize=(16, 7), gridspec_kw={"width_ratios": [1.4, 1]})
    if mapv is not None:
        k = mapv.kf_T[:, :2, 3]
        ax[0].plot(k[:, 0], k[:, 1], ".", ms=1, color="0.75", label="map keyframes (%s)" % mapv.version)
    if gt is not None:
        ax[0].plot(gt[1][:, 0, 3], gt[1][:, 1, 3], "-", color="k", lw=0.6, label="ground truth")
    p = est_sensor[:, :2, 3]
    st = res["status"]
    for s, c in colors.items():
        m = st == s
        if m.any():
            ax[0].plot(p[m, 0], p[m, 1], ".", ms=2, color=c, label=s)
    ax[0].set_aspect("equal")
    ax[0].legend(fontsize=8, markerscale=4)
    ax[0].set_title("%s: estimate coloured by status" % os.path.basename(out))
    t = res["t"] - t0
    if gt is not None:
        gt_t, gt_T, err = gt
        ax[1].plot(gt_t - t0, err["xy"], ".", ms=2, color="tab:blue", label="xy error (m)")
        ax[1].plot(gt_t - t0, err["yaw_deg"] / 10.0, ".", ms=2, color="tab:gray", label="yaw error / 10 (deg)")
    ax[1].plot(t, res["sxy"], "-", lw=0.8, color="tab:cyan", label="sigma xy (m)")
    for s, c in colors.items():
        m = st == s
        ax[1].plot(t[m], np.full(m.sum(), -0.1), "|", color=c, ms=8)
    ax[1].set_yscale("symlog", linthresh=0.1)
    ax[1].set_xlabel("time from start (s)")
    ax[1].legend(fontsize=8)
    ax[1].grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "plot.png"), dpi=110)


if __name__ == "__main__":
    main()
