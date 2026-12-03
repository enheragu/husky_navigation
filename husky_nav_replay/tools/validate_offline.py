#!/usr/bin/env python3
"""Offline check of the replay decoder against a recorded Husky bag folder (one sequential read, no ROS master).

  validate_offline.py <bag dir> <out dir> [--max-s S] [--backend sdk|numpy] [--crosscheck-scans N]
                      [--check-every K] [--fixture-s S]

Writes <out dir>/validate_<backend>.json with:
  imu:        every /ouster/imu_packets message decoded and matched by stamp to the robot's recorded /ouster/imu
              (max |diff| per component, covariances, frame, orientation)
  crosscheck: first N scans decoded by BOTH ouster-sdk and the exact numpy port of ouster_ros 0.5.2
              (field arrays and the final 48-byte points must be identical)
  cloud:      every K-th scan: valid fraction, ground height in os_sensor, ring order vs beam altitudes,
              per-point t (0 at the first column, monotonic, span), scan period, missing columns
  samples:    first messages of the small topics (frames, covariances, joint names) for wheel_odom_fix tests
and, with --fixture-s, <out dir>/fixture_packets.npz (the first S seconds of packets + recorded /ouster/imu).
Needs: numpy, rosbags, (ouster-sdk for --backend sdk / crosscheck). Python 3.8+.
"""
import argparse
import glob
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
from husky_nav_replay import ouster_legacy as ol  # noqa: E402
from husky_nav_replay.decoder import OusterDecoder, sdk_version  # noqa: E402

SMALL = ("/imu/data", "/husky_velocity_controller/odom", "/joint_states", "/tf_static", "/odometry/dead_reckoning",
         "/odometry/combined", "/gnss/fix")


def stamp_ns(h):
    return int(h.stamp.sec) * 1000000000 + int(h.stamp.nanosec)


def cov(a):
    return [float(x) for x in a]


def msg_sample(top, m):
    if top == "/tf_static":
        return [{"parent": t.header.frame_id, "child": t.child_frame_id,
                 "xyz": [t.transform.translation.x, t.transform.translation.y, t.transform.translation.z],
                 "q": [t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w]}
                for t in m.transforms]
    if top == "/imu/data":
        return {"frame_id": m.header.frame_id, "orientation_cov": cov(m.orientation_covariance),
                "gyro_cov": cov(m.angular_velocity_covariance), "accel_cov": cov(m.linear_acceleration_covariance)}
    if top == "/joint_states":
        return {"frame_id": m.header.frame_id, "name": list(m.name), "has_effort": len(m.effort)}
    if top == "/gnss/fix":
        return {"frame_id": m.header.frame_id, "cov_type": int(m.position_covariance_type)}
    return {"frame_id": m.header.frame_id, "child_frame_id": m.child_frame_id,
            "pose_cov_diag": cov(np.array(m.pose.covariance).reshape(6, 6).diagonal()),
            "twist_cov_diag": cov(np.array(m.twist.covariance).reshape(6, 6).diagonal())}


class CloudStats(object):
    def __init__(self, meta):
        self.meta = meta
        self.rows = []
        self.ring_alt = []

    def add(self, stamp, pts, scan):
        m = self.meta
        rng = pts["range"].reshape(m.h, m.w)
        t = pts["t"].reshape(m.h, m.w)[0].astype(np.int64)
        valid_cols = scan.timestamp > 0
        x, y, z = (pts[k].reshape(m.h, m.w).astype(np.float64) for k in ("x", "y", "z"))
        rxy = np.hypot(x, y)
        ok = rng > 0
        # ground: lowest dense z level of the returns 2-10 m away horizontally, below the sensor
        g = ok & (rxy > 2.0) & (rxy < 10.0) & (z < -0.3)
        ground = float(np.percentile(z[g], 10)) if g.sum() > 200 else float("nan")
        hist_mode = float("nan")
        if g.sum() > 200:
            h_, e_ = np.histogram(z[g], bins=np.arange(-2.0, -0.3, 0.02))
            hist_mode = float(e_[np.argmax(h_)] + 0.01)
        # ring order: elevation of far returns (> 15 m, beam-origin offsets negligible) seen from the lidar origin
        # (os_lidar is 36.18 mm above os_sensor), median per ring vs beam_altitude_angles
        z0 = m.lidar_to_sensor[2, 3] * 1e-3
        elev = np.degrees(np.arctan2(z - z0, rxy))
        far = ok & (rng > 15000)
        ring_med = np.array([np.median(elev[u][far[u]]) if far[u].sum() > 20 else np.nan for u in range(m.h)])
        self.ring_alt.append(ring_med)
        tv = t[valid_cols]
        self.rows.append({
            "stamp": stamp, "valid_frac": float(ok.mean()), "missing_cols": int((~valid_cols).sum()),
            "ground_p10": ground, "ground_mode": hist_mode,
            "t_first": int(tv[0]) if tv.size else -1, "t_max": int(tv.max()) if tv.size else -1,
            "t_monotonic": bool(np.all(np.diff(tv) >= 0)) if tv.size else False,
            "ring_monotonic": bool(np.all(np.diff(ring_med[np.isfinite(ring_med)]) < 0)),
        })

    def summary(self):
        r = self.rows
        if not r:
            return {}
        st = np.array([x["stamp"] for x in r], dtype=np.int64)
        ring_med = np.nanmedian(np.array(self.ring_alt), axis=0)
        alt = np.array(self.meta.altitude_deg)
        f = lambda k: np.array([x[k] for x in r], dtype=np.float64)  # noqa: E731
        return {
            "scans_checked": len(r),
            "valid_frac_median": float(np.median(f("valid_frac"))),
            "scans_with_missing_cols": int((f("missing_cols") > 0).sum()),
            "ground_z_mode_median_m": float(np.nanmedian(f("ground_mode"))),
            "ground_z_p10_median_m": float(np.nanmedian(f("ground_p10"))),
            "t_first_all_zero": bool(np.all(f("t_first") == 0)),
            "t_max_ms_min_max": [float(f("t_max").min() / 1e6), float(f("t_max").max() / 1e6)],
            "t_monotonic_all": bool(all(x["t_monotonic"] for x in r)),
            "t_max_ms_p1_p50_p99": [float(v) for v in np.percentile(f("t_max") / 1e6, [1, 50, 99])],
            "ring_monotonic_frac": float(np.mean([x["ring_monotonic"] for x in r])),
            "ring_median_elev_monotonic": bool(np.all(np.diff(ring_med[np.isfinite(ring_med)]) < 0)),
            "ring0_ring127_median_elev_deg": [float(ring_med[0]), float(ring_med[-1])],
            "ring_elev_minus_beam_alt_deg_max_abs": float(np.nanmax(np.abs(ring_med - alt))),
            "ring_elev_minus_beam_alt_deg_median_abs": float(np.nanmedian(np.abs(ring_med - alt))),
        }


def compare_scans(a, b):
    out = {}
    for k in ("range", "signal", "reflectivity", "near_ir", "timestamp", "status"):
        x, y = getattr(a, k).astype(np.int64), getattr(b, k).astype(np.int64)
        out[k] = int((x != y).sum())
    return out


def crosscheck(xc, dec, ref, scan, scan_ref):
    xc["scans"] += 1
    for k, v in compare_scans(scan, scan_ref).items():
        xc["field_mismatch"][k] = xc["field_mismatch"].get(k, 0) + v
    stamp, pts = dec.scan_to_points(scan)
    stamp2, pts2 = ref.scan_to_points(scan_ref)
    if stamp2 != stamp:
        xc["stamp_mismatch"] += 1
    if pts is not None and pts2 is not None:
        if pts.tobytes() == pts2.tobytes():
            xc["points_bytes_identical"] += 1
        d = max(float(np.abs(pts[k] - pts2[k]).max()) for k in ("x", "y", "z"))
        xc["xyz_max_abs_diff_m"] = max(xc["xyz_max_abs_diff_m"], d)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag_dir")
    ap.add_argument("out_dir")
    ap.add_argument("--max-s", type=float, default=1e12)
    ap.add_argument("--backend", default="sdk", choices=("sdk", "numpy"))
    ap.add_argument("--crosscheck-scans", type=int, default=200)
    ap.add_argument("--check-every", type=int, default=10)
    ap.add_argument("--fixture-s", type=float, default=0.0)
    a = ap.parse_args()
    from rosbags.highlevel import AnyReader

    os.makedirs(a.out_dir, exist_ok=True)
    meta_json = open(os.path.join(a.bag_dir, "ouster_metadata.json")).read()
    dec = OusterDecoder(meta_json, a.backend)
    ref = OusterDecoder(meta_json, "numpy" if a.backend == "sdk" else "sdk") if a.crosscheck_scans > 0 else None
    stats = CloudStats(dec.meta)
    imu_dec, imu_rec = {}, {}
    imu_meta = {"frames": set(), "orientation": set(), "cov_ok": True}
    xc = {"scans": 0, "field_mismatch": {}, "points_bytes_identical": 0, "xyz_max_abs_diff_m": 0.0, "stamp_mismatch": 0}
    samples, fixture = {}, {"lidar": [], "imu": [], "imu_rec": [], "imu_rec_stamp": []}
    n_scans = 0
    pend_main, pend_ref = {}, {}
    all_stamps, missing_cols = [], []
    t_wall = time.time()
    dec_time = 0.0
    files = sorted(glob.glob(os.path.join(a.bag_dir, "*.bag")))
    topics = {"/ouster/lidar_packets", "/ouster/imu_packets", "/ouster/imu"} | set(SMALL)
    with AnyReader([Path(f) for f in files]) as r:
        conns = [c for c in r.connections if c.topic in topics]
        digests = {c.topic: (c.msgtype, c.digest) for c in conns}
        t0 = None
        for conn, t, raw in r.messages(connections=conns):
            t0 = t0 or t
            rel = (t - t0) / 1e9
            if rel > a.max_s:
                break
            top = conn.topic
            m = r.deserialize(raw, conn.msgtype)
            if top in SMALL:
                if top not in samples:
                    samples[top] = msg_sample(top, m)
                continue
            if top == "/ouster/imu":
                s = stamp_ns(m.header)
                imu_rec[s] = (m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z,
                              m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z)
                imu_meta["frames"].add(m.header.frame_id)
                imu_meta["orientation"].add((m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w))
                if (tuple(m.orientation_covariance) != ol.IMU_ORIENTATION_COV
                        or tuple(m.angular_velocity_covariance) != ol.IMU_GYRO_COV
                        or tuple(m.linear_acceleration_covariance) != ol.IMU_ACCEL_COV):
                    imu_meta["cov_ok"] = False
                if rel < a.fixture_s:
                    fixture["imu_rec_stamp"].append(s)
                    fixture["imu_rec"].append(list(imu_rec[s]))
                continue
            buf = bytes(m.buf)
            if top == "/ouster/imu_packets":
                smp = dec.imu(buf)
                imu_dec[smp.stamp_ns] = smp.accel + smp.gyro
                if ref is not None:
                    smp2 = ref.imu(buf)
                    if smp2.stamp_ns != smp.stamp_ns or smp2.accel + smp2.gyro != smp.accel + smp.gyro:
                        xc["imu_backend_mismatch"] = xc.get("imu_backend_mismatch", 0) + 1
                if rel < a.fixture_s:
                    fixture["imu"].append(np.frombuffer(buf, np.uint8))
                continue
            # lidar packet
            if rel < a.fixture_s:
                fixture["lidar"].append(np.frombuffer(buf, np.uint8))
            tic = time.time()
            scan = dec.add_lidar_packet(buf)
            if ref is not None and xc["scans"] < a.crosscheck_scans:
                scan_ref = ref.add_lidar_packet(buf)
                if scan_ref is not None:
                    pend_ref[scan_ref.frame_id] = scan_ref
                if scan is not None:
                    pend_main[scan.frame_id] = scan
                for fid in sorted(set(pend_main) & set(pend_ref)):
                    crosscheck(xc, dec, ref, pend_main.pop(fid), pend_ref.pop(fid))
                for d_ in (pend_main, pend_ref):  # unmatched frames (a backend skipped or split a frame)
                    while len(d_) > 3:
                        d_.pop(min(d_))
                        xc["unmatched_frames"] = xc.get("unmatched_frames", 0) + 1
            if scan is None:
                dec_time += time.time() - tic
                continue
            stamp, pts = dec.scan_to_points(scan)
            dec_time += time.time() - tic
            n_scans += 1
            if stamp is not None:
                all_stamps.append(stamp)
                missing_cols.append(int((scan.timestamp == 0).sum()))
            if pts is not None and n_scans % a.check_every == 1:
                stats.add(stamp, pts, scan)
            if n_scans % 500 == 0:
                print("%6d scans, bag %.0f s, wall %.0f s, decode %.1f ms/scan" % (
                    n_scans, rel, time.time() - t_wall, 1e3 * dec_time / n_scans), flush=True)

    common = sorted(set(imu_dec) & set(imu_rec))
    diffs = np.array([np.subtract(imu_dec[k], imu_rec[k]) for k in common]) if common else np.zeros((0, 6))
    exact = int(np.sum(np.all(diffs == 0, axis=1))) if common else 0
    res = {
        "bag_dir": a.bag_dir, "backend": a.backend, "ouster_sdk": sdk_version(), "python": sys.version.split()[0],
        "numpy": np.__version__, "topics": {k: list(v) for k, v in digests.items()},
        "scans": n_scans, "decode_ms_per_scan": 1e3 * dec_time / max(n_scans, 1), "wall_s": time.time() - t_wall,
        "imu": {"decoded": len(imu_dec), "recorded": len(imu_rec), "matched_by_stamp": len(common),
                "bit_identical": exact,
                "max_abs_diff": dict(zip(("ax", "ay", "az", "wx", "wy", "wz"),
                                         [float(v) for v in (np.abs(diffs).max(0) if len(diffs) else [math.nan] * 6)])),
                "recorded_frames": sorted(imu_meta["frames"]),
                "recorded_orientations": [list(q) for q in imu_meta["orientation"]],
                "recorded_covariances_equal_driver": imu_meta["cov_ok"]},
        "crosscheck": xc, "cloud": stats.summary(), "samples": samples,
        "scan_period_ms": (lambda d: {"median": float(np.median(d)), "min": float(d.min()), "max": float(d.max()),
                                      "n_gt_150": int((d > 150).sum())})(np.diff(np.array(all_stamps)) / 1e6)
        if len(all_stamps) > 2 else None,
        "scans_with_missing_cols": {"count": int(np.sum(np.array(missing_cols) > 0)),
                                    "indices_first10": [int(i) for i in np.flatnonzero(np.array(missing_cols))[:10]],
                                    "cols": [int(c) for c in np.array(missing_cols)[np.array(missing_cols) > 0][:10]]},
    }
    out = os.path.join(a.out_dir, "validate_%s.json" % a.backend)
    with open(out, "w") as f:
        json.dump(res, f, indent=1)
    if a.fixture_s > 0:
        np.savez_compressed(os.path.join(a.out_dir, "fixture_packets.npz"),
                            lidar=np.array(fixture["lidar"]), imu=np.array(fixture["imu"]),
                            imu_rec=np.array(fixture["imu_rec"], dtype=np.float64),
                            imu_rec_stamp=np.array(fixture["imu_rec_stamp"], dtype=np.int64), metadata=meta_json)
    print(json.dumps({k: res[k] for k in ("scans", "imu", "crosscheck", "cloud")}, indent=1))
    print("->", out)


if __name__ == "__main__":
    main()
