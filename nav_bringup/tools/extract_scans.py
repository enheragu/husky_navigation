#!/usr/bin/env python3
"""DEV tool: decode bag segments of Ouster packets into the clouds ouster_ros 0.5.2 publishes (husky_nav_replay decoder),
column-decimated, for the offline live-layer harness (tools/live_layer_offline.py). No ROS master needed.

  extract_scans.py <bag dir> <out dir> --seg NAME:START:DUR [--seg ...] [--col-step 2] [--backend sdk]

Per segment, <out>/<NAME>.npz: stamp_ns (K,), xyz float32 (K, 128, W/col_step, 3) in os_sensor, t_ns uint32 (K, W/step)
(per column), reflectivity uint16 (K, 128, W/step), plus the light topics of the window: joy_cmd (n, 3: t, vx, wz),
mux_cmd (n, 3) (/husky_velocity_controller/cmd_vel = twist_mux output). START is seconds after the first bag message.
Reads only the requested windows; for more than ~2 GB in total run it under
  flock "$NAV_HEAVY_IO_LOCK" chrt -i 0 nice -n 19 ionice -c3 ...
"""
import argparse
import glob
import os
import sys
import time
from pathlib import Path

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "husky_nav_replay", "src"))

from husky_nav_replay.decoder import OusterDecoder  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag_dir")
    ap.add_argument("out_dir")
    ap.add_argument("--seg", action="append", required=True, help="NAME:START_S:DUR_S")
    ap.add_argument("--col-step", type=int, default=2)
    ap.add_argument("--backend", default="sdk")
    a = ap.parse_args()
    from rosbags.highlevel import AnyReader
    os.makedirs(a.out_dir, exist_ok=True)
    meta_json = open(os.path.join(a.bag_dir, "ouster_metadata.json")).read()
    files = [Path(f) for f in sorted(glob.glob(os.path.join(a.bag_dir, "*.bag")))]
    segs = []
    for s in a.seg:
        name, st, du = s.split(":")
        segs.append((name, float(st), float(du)))
    with AnyReader(files) as r:
        t_first = r.start_time
        for name, st, du in segs:
            dec = OusterDecoder(meta_json, a.backend)
            conns = [c for c in r.connections if c.topic in ("/ouster/lidar_packets", "/joy_teleop/cmd_vel",
                                                             "/husky_velocity_controller/cmd_vel")]
            t0 = t_first + int(st * 1e9)
            t1 = t0 + int(du * 1e9)
            stamps, xyzs, ts, refl = [], [], [], []
            joy, mux = [], []
            tic = time.time()
            for conn, t, raw in r.messages(connections=conns, start=t0, stop=t1):
                if conn.topic != "/ouster/lidar_packets":
                    m = r.deserialize(raw, conn.msgtype)
                    (joy if conn.topic.startswith("/joy") else mux).append(
                        ((t - t_first) / 1e9, m.linear.x, m.angular.z))
                    continue
                m = r.deserialize(raw, conn.msgtype)
                scan = dec.add_lidar_packet(bytes(m.buf))
                if scan is None:
                    continue
                stamp, pts = dec.scan_to_points(scan)
                if pts is None:
                    continue
                h, w = 128, len(pts) // 128
                P = pts.reshape(h, w)[:, ::a.col_step]
                stamps.append(stamp)
                xyzs.append(np.stack([P["x"], P["y"], P["z"]], -1).astype(np.float32))
                ts.append(P["t"][0].astype(np.uint32))
                refl.append(P["reflectivity"].astype(np.uint16))
            np.savez_compressed(os.path.join(a.out_dir, name + ".npz"), stamp_ns=np.array(stamps, np.int64),
                                xyz=np.array(xyzs), t_ns=np.array(ts), reflectivity=np.array(refl),
                                joy_cmd=np.array(joy, float).reshape(-1, 3), mux_cmd=np.array(mux, float).reshape(-1, 3),
                                bag_start_ns=np.int64(t_first), seg_start_s=st)
            print("%s: %d scans (%.0f s) in %.0f s" % (name, len(stamps), du, time.time() - tic), flush=True)


if __name__ == "__main__":
    main()
