#!/usr/bin/env python3
"""Session utilities (no ROS, Python 3.8+).

  session_tool.py info <session dir> [...]          size, MB/km, keyframes, points, GNSS coverage, source
  session_tool.py compact <session dir> --out-root <dir> [--store-max-range 40] [--window 60] [--refine 0.3]
        re-applies a stricter range cap / novelty filter to an existing session (same keyframes, range images,
        GNSS and odometry) and writes it as a new session: what the recorder would have stored with those settings
        (a stricter filter keeps a subset of the stored points, so replaying it over them is exact up to the range cap).
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

import numpy as np  # noqa: E402

from map_session_logger.keyframes import NoveltyFilter  # noqa: E402
from map_session_logger.session_format import (KEYFRAME_COLUMNS, Session, SessionWriter, encode_points,  # noqa: E402
                                               folder_bytes)


def info(path):
    s = Session(path)
    kf = s.kf
    n = len(s)
    path_m = float(kf["path_m"][-1]) if n else 0.0
    b = folder_bytes(path)
    tr = s.meta.get("source", {}).get("trajectory", {})
    g = s.gnss()
    ok = (g["status"] >= 0) if len(g["stamp"]) else np.zeros(0, bool)
    print("%s\n  closed %s, %d keyframes, %.0f s, path %.0f m, %.1f MB (%.1f MB/km), points/kf median %d (scan %d), "
          "GNSS fixes %d (%.0f %% valid), keyframes with fix %d, trajectory %s offset %s s" % (
              s.name, s.meta.get("closed"), n, (s.stamps[-1] - s.stamps[0]) if n else 0, path_m, b / 1e6,
              b / 1e6 / max(path_m, 1e-9) * 1000, np.median(kf["n_points"]) if n else 0,
              np.median(kf["n_scan_points"]) if n else 0, len(ok), 100.0 * ok.mean() if len(ok) else 0,
              int(np.isfinite(kf["lat"]).sum()), tr.get("name"), tr.get("time_offset_s")))


def compact(path, out_root, store_max_range, window, refine, name=None):
    s = Session(path, verify=True)
    meta = dict(s.meta)
    scan = dict(meta["scan"])
    voxel = float(scan["voxel_m"])
    nf = NoveltyFilter(voxel, window, refine)
    scan["store_max_range_m"] = float(store_max_range)
    scan["novelty_filter"] = nf.params()
    meta["scan"] = scan
    meta["derived_from"] = {"session": s.name, "path": s.path, "tool": "session_tool.py compact"}
    meta.pop("closed", None)
    stats = dict(meta.pop("stats", {}))
    name = name or s.name
    out = os.path.join(out_root, name)
    meta["session_id"] = name
    w = SessionWriter(out, meta, fsync_interval_s=30.0)
    fields = scan["fields"]
    for i in range(len(s)):
        d = s.load(i)
        xyz = d["xyz"].astype(np.float64)
        m = np.linalg.norm(xyz, axis=1) <= store_max_range
        keep = np.zeros(len(xyz), bool)
        keep[np.where(m)[0][nf.filter(s.poses[i], xyz[m], float(s.kf["path_m"][i]))]] = True
        arrays = encode_points(xyz[keep], {k: d[k][keep] for k in fields if k in d}, fields, float(scan["xyz_scale_m"]))
        if d.get("rimg") is not None:
            arrays["rimg"] = d["rimg"]
        row = {c: s.kf[c][i] for c in KEYFRAME_COLUMNS if c in s.kf}
        row["n_points"] = int(arrays["xyz"].shape[1])
        w.add_keyframe(row, arrays)
    for f in ("gnss.csv", "odom.csv"):
        with open(os.path.join(path, f)) as src:
            lines = src.read().split("\n")[1:]
        fh = w.gnss_csv if f == "gnss.csv" else w.odom_csv
        fh.write("\n".join(ln for ln in lines if ln) + "\n")
    keep_stats = {k: v for k, v in stats.items() if k in ("path_m", "n_gnss_fixes", "duration_s", "n_scans_decoded")}
    w.close({"stats": keep_stats})
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("command", choices=["info", "compact"])
    ap.add_argument("sessions", nargs="+")
    ap.add_argument("--out-root")
    ap.add_argument("--store-max-range", type=float, default=40.0)
    ap.add_argument("--window", type=float, default=60.0)
    ap.add_argument("--refine", type=float, default=0.3)
    a = ap.parse_intermixed_args()
    for p in a.sessions:
        if a.command == "info":
            info(p)
        else:
            if not a.out_root:
                ap.error("compact needs --out-root")
            os.makedirs(a.out_root, exist_ok=True)
            out = compact(p, a.out_root, a.store_max_range, a.window, a.refine)
            info(out)


if __name__ == "__main__":
    main()
