#!/usr/bin/env python3
"""Map session (map_session/1) from a multispectral capture session (DatasetUMH/<group>/mult_*), no ROS.

  session_from_mult.py <mult session dir> --out-root <dir> [--interval N|all] [--odom auto|odom|odom_repaired]
                       [--yaw auto|gyro|odom] [--steps <csv>] [--lo KEY=VALUE] [--max-frames N] [--name NAME]

The capture sessions keep, per camera frame (~1 Hz), the Ouster cloud cropped to the camera field of view, the EKF
odometry and the GNSS fix. The trajectory is LiDAR odometry over those clouds (sparse_lo: scan-to-local-map
point-to-plane ICP with an odometry prior; distance from the session's odometry, `odom_repaired/` when present, yaw
from the Ouster gyro when imu_ouster/samples.csv exists, else the stored EKF yaw). One session per recording interval
(gaps > 10 s split a capture); default: the longest. The input folder is only read.
`--steps`: CSV `frame,step_m[,dyaw_rad]` replacing the odometry distance (and yaw increment) per frame, e.g. LiDAR
pair registrations when the session's odometry must not be used (30-11-2026: odom_repaired comes from the SLAM map).
Run it under the heavy-IO lock and low priority, e.g.
  flock "$NAV_HEAVY_IO_LOCK" nice -n 19 python session_from_mult.py ...
(0.25-0.5 s per frame, one core). See docs/map_session_logger.md "Sessions from the multispectral captures".
"""
import argparse
import csv
import json
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
os.environ.setdefault("OMP_NUM_THREADS", "2")

import yaml  # noqa: E402

from map_session_logger.mult import MultSession, generate_session  # noqa: E402


def floats(n):
    def parse(s):
        v = [float(x) for x in s.replace(",", " ").split()]
        if len(v) != n:
            raise argparse.ArgumentTypeError("expected %d numbers" % n)
        return v
    return parse


def read_steps(path):
    """{frame: (step_m, dyaw_rad or None)} from a CSV with columns frame, step_m[, dyaw_rad]."""
    out = {}
    with open(path) as f:
        for r in csv.DictReader(f):
            s = float(r["step_m"]) if r.get("step_m") not in (None, "") else float("nan")
            y = r.get("dyaw_rad")
            out[int(r["frame"])] = (s, float(y) if y not in (None, "") else None)
    return out


def parse_params(items):
    """['key=value', ...] -> {key: YAML-parsed value} (numbers, lists such as [1.0, 0.6, 0.35])."""
    out = {}
    for it in items or []:
        k, v = it.split("=", 1)
        out[k] = yaml.safe_load(v)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mult_dir", help="DatasetUMH/<group>/mult_<date>_<time> (read only)")
    ap.add_argument("--out-root", required=True)
    ap.add_argument("--interval", default=None, help="recording interval index (default: the longest) or 'all'")
    ap.add_argument("--odom", default="auto", choices=("auto", "odom", "odom_repaired"),
                    help="odometry folder for the distance prior (auto: odom_repaired/ when present)")
    ap.add_argument("--yaw", default="auto", choices=("auto", "gyro", "odom"),
                    help="yaw prior: Ouster gyro (auto: when imu_ouster/samples.csv exists) or the odometry yaw")
    ap.add_argument("--steps", help="CSV frame,step_m[,dyaw_rad] overriding the odometry increments")
    ap.add_argument("--max-frames", type=int, default=None)
    ap.add_argument("--name", help="session folder name (default <robot>_<date>_<time>_mult[_<interval>])")
    ap.add_argument("--robot", default="husky_a200")
    ap.add_argument("--T-base-scan", type=floats(7), help="'x,y,z,qx,qy,qz,qw' (default tf_static.yaml, else URDF)")
    ap.add_argument("--antenna-in-base", type=floats(3), help="'x,y,z' (default tf_static.yaml, else URDF)")
    ap.add_argument("--extrinsics-note")
    ap.add_argument("--lo", action="append", metavar="KEY=VALUE", help="sparse_lo parameter override (repeatable)")
    ap.add_argument("--info", action="store_true", help="only print what the session contains")
    a = ap.parse_args()

    ms = MultSession(a.mult_dir, odom=a.odom)
    ivs = ms.recording_intervals()
    if a.info:
        d = ms.describe()
        d["intervals"] = [[i, s, e, round(float(ms.t_odom[e - 1] - ms.t_odom[s]), 1)] for i, (s, e) in enumerate(ivs)]
        d["lidar_clock"] = ms.lidar_clock()
        print(json.dumps(d, indent=1))
        return
    steps = read_steps(a.steps) if a.steps else None
    which = range(len(ivs)) if a.interval == "all" else [None if a.interval is None else int(a.interval)]
    os.makedirs(a.out_root, exist_ok=True)
    for iv in which:
        if iv is not None and ivs[iv][1] - ivs[iv][0] < 10:
            print("interval %d: %d frames, skipped" % (iv, ivs[iv][1] - ivs[iv][0]))
            continue
        path, res = generate_session(ms, a.out_root, name=a.name if len(which) == 1 else None, interval=iv,
                                     robot=a.robot, lo_params=parse_params(a.lo), steps=steps, yaw=a.yaw,
                                     T_base_scan=a.T_base_scan, antenna_in_base=a.antenna_in_base,
                                     extrinsics_note=a.extrinsics_note, max_frames=a.max_frames)
        print(json.dumps({"session": path, "stats": res["stats"]}), flush=True)


if __name__ == "__main__":
    main()
