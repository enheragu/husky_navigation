#!/usr/bin/env python3
"""DEV: evaluation of a live replay run (tools/replay_eval.sh ... localize): reads <run>/localization_out.bag and
<run>/cpu.json (rosbags, no ROS; Python 3.8 venv or 3.12).

  eval_live.py <run dir> --map-root <maps/umh> --version v0001 --gt <trajectory.tum> [--gt-version v0002]
               [--est-offset 0]

Reports: status time fractions, events, errors of /localization/pose vs the ground truth (like eval_offline.py),
the TF check (publishers of map -> odom; map -> odom composed with the EKF's odom -> base_link at the same stamp vs
/localization/pose) and the CPU per node. Writes <run>/live_summary.json."""
import argparse
import collections
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
for p in ("../src", "../../map_session_logger/src", "../../umh_map_builder/src"):
    sys.path.insert(0, os.path.join(HERE, p))

from map_session_logger.extrinsics import T_BASE_SENSOR  # noqa: E402
from map_session_logger.geometry import Trajectory, pose_matrix  # noqa: E402
from lidar_localization import evaluation as E  # noqa: E402
from lidar_localization.maps import MapVersion  # noqa: E402


def read_bag(path):
    from rosbags.rosbag1 import Reader
    from rosbags.typesys import Stores, get_types_from_msg, get_typestore
    ts = get_typestore(Stores.ROS1_NOETIC)
    out = collections.defaultdict(list)
    callers = collections.defaultdict(set)
    with Reader(path) as r:
        for c in r.connections:
            if c.msgtype not in ts.types:
                ts.register(get_types_from_msg(c.msgdef.data if hasattr(c.msgdef, "data") else c.msgdef, c.msgtype))
        for c, t, raw in r.messages():
            m = ts.deserialize_ros1(raw, c.msgtype)
            caller = getattr(getattr(c, "ext", None), "callerid", None)
            if c.topic == "/tf":
                for tr in m.transforms:
                    key = (tr.header.frame_id, tr.child_frame_id)
                    callers[key].add(caller)
                    if key in (("map", "odom"), ("odom", "base_link")):
                        s = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
                        p, q = tr.transform.translation, tr.transform.rotation
                        out[key].append((s, p.x, p.y, p.z, q.x, q.y, q.z, q.w))
            elif c.topic == "/localization/pose":
                s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                p, q = m.pose.pose.position, m.pose.pose.orientation
                out["pose"].append((s, p.x, p.y, p.z, q.x, q.y, q.z, q.w, m.pose.covariance[0], m.pose.covariance[7]))
            elif c.topic == "/localization/status":
                out["status"].append((t * 1e-9, m.message))
            elif c.topic == "/localization/events":
                out["events"].append(json.loads(m.data))
    return out, callers


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--map-root", required=True)
    ap.add_argument("--version", default="v0001")
    ap.add_argument("--gt", required=True)
    ap.add_argument("--gt-version", default=None)
    ap.add_argument("--gt-radius", type=float, default=20.0)
    ap.add_argument("--est-offset", type=float, default=0.0, help="see eval_offline.py")
    ap.add_argument("--tolerance", type=float, default=0.1, help="the node's ~transform_tolerance")
    a = ap.parse_args()
    d, callers = read_bag(os.path.join(a.run, "localization_out.bag"))
    S = {"run": a.run}
    st = d["status"]
    ts = np.array([s[0] for s in st])
    S["time_fraction"] = E.time_fractions(ts, np.array([s[1] for s in st])) if len(st) > 1 else {}
    S["events"] = collections.Counter(e["kind"] for e in d["events"])
    first = [e["t"] for e in d["events"] if e["kind"] == "lock_tentative"]
    conf = [e["t"] for e in d["events"] if e["kind"] == "lock_confirmed"]
    t0 = ts[0] if len(ts) else 0.0
    S["first_lock_s_after_first_status"] = first[0] - t0 if first else None
    S["confirmed_s_after_first_status"] = conf[0] - t0 if conf else None
    S["tf_publishers"] = {"%s->%s" % k: sorted(str(c) for c in v) for k, v in callers.items()
                          if k[1] in ("odom", "base_link") or k[0] == "map"}
    P = np.array(d["pose"])
    if len(P):
        Tp = pose_matrix(P[:, 1:4], P[:, 4:8])
        # map -> odom (stamp - tolerance = odometry stamp) composed with odom -> base_link at that stamp vs the pose
        mo = np.array(d[("map", "odom")])
        ob = np.array(d[("odom", "base_link")])
        if len(mo) and len(ob):
            tr_ob = Trajectory(ob[:, 0], pose_matrix(ob[:, 1:4], ob[:, 4:8]))
            tr_p = Trajectory(P[:, 0], Tp)
            s = mo[:, 0] - a.tolerance
            Tob, v1 = tr_ob.interpolate(s, max_gap=0.2)
            Tpp, v2 = tr_p.interpolate(s, max_gap=0.2)
            Tmo = pose_matrix(mo[:, 1:4], mo[:, 4:8])
            dev = np.linalg.norm((Tmo @ Tob)[:, :3, 3] - Tpp[:, :3, 3], axis=1)[v1 & v2]
            S["map_odom_consistency_m"] = E.stats(dev)
        mapv = MapVersion(a.map_root, a.version, load_points=False)
        gt_t, gt_T = E.load_tum(a.gt)
        if a.gt_version and a.gt_version != a.version:
            B = MapVersion(a.map_root, a.gt_version, load_points=False)
            common = [x for x in mapv.sessions if x in B.sessions]
            kA = np.concatenate([np.load(os.path.join(mapv.dir, "graph", "poses_%s.npy" % x)) for x in common])
            kB = np.concatenate([np.load(os.path.join(B.dir, "graph", "poses_%s.npy" % x)) for x in common])
            gt_T, _ = E.reexpress(gt_T, kA, kB, radius=a.gt_radius)
        m = (gt_t >= P[0, 0]) & (gt_t <= P[-1, 0])
        err = E.errors_at(gt_t[m], gt_T[m], P[:, 0], Tp @ T_BASE_SENSOR, est_offset=a.est_offset)
        stat_at = np.array([s[1] for s in st])[np.clip(np.searchsorted(ts, gt_t[m]), 0, len(ts) - 1)] if len(ts) else None
        S["errors"] = {"all_published": {k: E.stats(v) for k, v in err.items()}}
        if stat_at is not None:
            for s_ in ("OK", "DEGRADED", "OUT_OF_MAP", "LOST"):
                sel = stat_at == s_
                if sel.any():
                    S["errors"][s_] = {k: E.stats(v[sel]) for k, v in err.items()}
        S["sigma_xy_published"] = E.stats(np.sqrt(np.maximum(P[:, 8], P[:, 9])))
    cpu = os.path.join(a.run, "cpu.json")
    if os.path.exists(cpu):
        with open(cpu) as f:
            c = json.load(f)
        S["cpu"] = {n: {k: v for k, v in s.items() if k != "series"} for n, s in c["nodes"].items()}
    with open(os.path.join(a.run, "live_summary.json"), "w") as f:
        json.dump(S, f, indent=1, default=float)
    print(json.dumps({k: v for k, v in S.items() if k != "errors"}, indent=1, default=float))
    for k, v in S.get("errors", {}).items():
        print("  %-14s xy %s  yaw %s" % (k, {q: round(w, 3) for q, w in v["xy"].items()},
                                         {q: round(w, 2) for q, w in v["yaw_deg"].items()}))


if __name__ == "__main__":
    main()
