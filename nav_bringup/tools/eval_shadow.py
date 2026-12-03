#!/usr/bin/env python3
"""DEV tool: evaluation of a shadow-mode replay (tools/shadow_eval.sh). Reads <run>/shadow_out.bag (rosbags, no ROS),
<run>/cpu.json, <run>/driver_events.jsonl and the map version's products. Python 3.8 venv or 3.12.

  eval_shadow.py <run dir> [--map-root maps/umh] [--version v0002] [--ahead 4] [--out summary.json]

Reports (JSON + markdown table to stdout):
- would-block: live lethal cells inside the robot footprint swept along the path the operator drove in the next
  --ahead metres (full footprint shrunk 0.05 m / core shrunk 0.15 m), per live-grid update while moving; blocking
  cells split by their static class (static lethal = a tight passage the map also marks; static free+driven = false
  positive or a moving object), clustered by map position;
- obstacles vs the static map (cells 2-10 m from the robot): known structure (static obstacle >= 0.5 m) marked lethal
  live; overhang-only cells (canopy, lintels) wrongly lethal; static steps (curbs) lethal live; new obstacles (live
  lethal on static free + driven cells: people, the operator next to the robot);
- shadow commands (gate output) vs the operator's /joy_teleop/cmd_vel and the measured wheel twist, where the robot
  was on the planned route; shadow stops while the operator drove; mission states; plan times; CPU per node."""
import argparse
import collections
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
for p in ("../src", "../../umh_map_builder/src", "../../map_session_logger/src"):
    sys.path.insert(0, os.path.join(HERE, p))

from map_session_logger.geometry import Trajectory, inv, pose_matrix  # noqa: E402
from umh_map_builder import products as PRD  # noqa: E402
from umh_map_builder import traversability as T  # noqa: E402
from umh_map_builder.elevation import GridSpec  # noqa: E402


def read_bag(path, want):
    from rosbags.rosbag1 import Reader
    from rosbags.typesys import Stores, get_types_from_msg, get_typestore
    ts = get_typestore(Stores.ROS1_NOETIC)
    out = collections.defaultdict(list)
    with Reader(path) as r:
        for c in r.connections:
            if c.msgtype not in ts.types:
                md = c.msgdef.data if hasattr(c.msgdef, "data") else c.msgdef
                try:
                    ts.register(get_types_from_msg(md, c.msgtype))
                except Exception:
                    pass
        conns = [c for c in r.connections if c.topic in want]
        for c, t, raw in r.messages(connections=conns):
            try:
                m = ts.deserialize_ros1(raw, c.msgtype)
            except Exception:
                continue
            out[c.topic].append((t / 1e9, m))
    return out


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def pose_of(p):
    return pose_matrix(np.array([p.position.x, p.position.y, p.position.z]),
                       np.array([p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--map-root", default=os.environ.get("NAV_MAP_ROOT"), help="default $NAV_MAP_ROOT")
    ap.add_argument("--version", default="v0002")
    ap.add_argument("--ahead", type=float, default=4.0)
    ap.add_argument("--out")
    a = ap.parse_args()
    if not a.map_root:
        ap.error("--map-root not given and NAV_MAP_ROOT not set (source dev/dev_env.sh)")
    topics = ["/odometry/dead_reckoning", "/odometry/wheel_fixed", "/localization/pose", "/localization/status",
              "/nav/live_traversability/grid", "/nav/live_traversability/stats", "/nav/cmd_vel_shadow",
              "/joy_teleop/cmd_vel", "/nav/route_manager/status", "/nav/cmd_gate/state",
              "/move_base_flex/exe_path/result", "/nav/route_manager/events"]
    B = read_bag(os.path.join(a.run, "shadow_out.bag"), set(topics))
    res = {"run": a.run}
    # ---------------------------------------------------------------- trajectories
    od = B["/odometry/dead_reckoning"]
    To = Trajectory(np.array([stamp(m.header) for _, m in od]), np.array([pose_of(m.pose.pose) for _, m in od]))
    lp = B["/localization/pose"]
    Tm = Trajectory(np.array([stamp(m.header) for _, m in lp]), np.array([pose_of(m.pose.pose) for _, m in lp])) \
        if lp else None
    wf = B["/odometry/wheel_fixed"]
    wt = np.array([stamp(m.header) for _, m in wf])
    wv = np.array([m.twist.twist.linear.x for _, m in wf])
    ww = np.array([m.twist.twist.angular.z for _, m in wf])
    # static products over the run's extent
    vdir = os.path.join(a.map_root, a.version)
    static = None
    if Tm is not None and len(Tm):
        P = Tm.T[:, :2, 3]
        lo, hi = P.min(0) - 15, P.max(0) + 15
        sg, SL = PRD.read_layers(vdir, "traversability", ["cls", "reasons"], lo, hi)
        _, SE = PRD.read_layers(vdir, "elevation", ["driven", "obstacle_h", "overhang_h"], lo, hi)
        static = (sg, SL, SE)

    def lookup(xy):
        sg, SL, SE = static
        i, j, ok = sg.index(xy)
        o = {k: np.zeros(len(xy), v.dtype) for k, v in (("cls", SL["cls"]), ("reasons", SL["reasons"]),
                                                          ("driven", SE["driven"]))}
        o["obstacle_h"] = np.full(len(xy), np.nan, np.float32)
        o["overhang_h"] = np.full(len(xy), np.nan, np.float32)
        for k in ("cls", "reasons"):
            o[k][ok] = SL[k][j[ok], i[ok]]
        for k in ("driven", "obstacle_h", "overhang_h"):
            o[k][ok] = SE[k][j[ok], i[ok]]
        return o
    # ---------------------------------------------------------------- live grids
    p = {"block_margin_m": 0.05, "robot_length_m": 0.99, "robot_width_m": 0.67}
    wb = {"updates": 0, "moving": 0, "block_full": 0, "block_core": 0, "core_static": collections.Counter(),
          "events": []}
    ob = collections.Counter()
    t_last_rec = -1e9
    lst = [(stamp(m.header) if hasattr(m, "header") else t, m.message.strip()) for t, m in B["/localization/status"]]
    lst_t = np.array([t for t, _ in B["/localization/status"]])
    lst_v = [v for _, v in lst]
    wb["skipped_not_ok"] = 0
    for t, g in B["/nav/live_traversability/grid"]:
        ts_ = stamp(g.header)
        Tg, ok = To.interpolate(np.array([ts_]), max_gap=0.5)
        if not ok[0] or Tm is None:
            continue
        # localization must be OK (map poses are the reference of the future path and of the static map)
        kk = np.searchsorted(lst_t, t, side="right") - 1
        if kk < 0 or lst_v[kk] != "OK":
            wb["skipped_not_ok"] += 1
            continue
        Tmm, okm = Tm.interpolate(np.array([ts_]), max_gap=1.0)
        if not okm[0]:
            continue
        T_ob = Tg[0]
        T_mo = Tmm[0] @ inv(T_ob)
        grid = GridSpec(g.info.origin.position.x, g.info.origin.position.y, g.info.resolution, g.info.width,
                        g.info.height)
        d = np.asarray(g.data, np.int8).reshape(grid.shape)
        lethal = d >= 100
        free = d == 0
        # future path of the robot: localization poses (map) expressed in this grid's odom frame
        tf = np.arange(ts_, ts_ + 40.0, 0.1)
        Tf, okf = Tm.interpolate(tf, max_gap=1.0)
        Tf = inv(T_mo)[None] @ Tf[okf]
        if len(Tf) < 3:
            continue
        fx, fy = Tf[:, 0, 3], Tf[:, 1, 3]
        dist = np.r_[0, np.cumsum(np.hypot(np.diff(fx), np.diff(fy)))]
        k1 = np.searchsorted(dist, 1.0)
        tt = tf[okf]
        speed = 1.0 / max(tt[min(k1, len(tt) - 1)] - tt[0], 0.1) if k1 < len(tt) else 0.0
        wb["updates"] += 1
        if speed < 0.2:
            continue
        wb["moving"] += 1
        m = dist <= a.ahead
        yaw = np.arctan2(Tf[:, 1, 0], Tf[:, 0, 0])
        fut = T.densify_poses(fx[m], fy[m], yaw[m], step=0.1)
        sw_full = T.sweep_footprint(fut, grid, 0.99, 0.67, margin=0.05)
        sw_core = T.sweep_footprint(fut, grid, 0.99, 0.67, margin=0.15)
        bf, bc = (sw_full & lethal), (sw_core & lethal)
        if bf.any():
            wb["block_full"] += 1
        if bc.any():
            wb["block_core"] += 1
            if T_mo is not None and static is not None:
                jj, ii = np.nonzero(bc)
                q = np.c_[grid.x0 + (ii + 0.5) * grid.res, grid.y0 + (jj + 0.5) * grid.res]
                qm = q @ T_mo[:2, :2].T + T_mo[:2, 3]
                lk = lookup(qm)
                for c, dv in zip(lk["cls"], lk["driven"]):
                    wb["core_static"]["%s%s" % (T.CLASS_NAMES[int(c)], "+driven" if dv else "")] += 1
                rp = (T_mo @ T_ob)[:2, 3]
                wb["events"].append({"t": round(ts_, 1), "cells": int(bc.sum()), "map_xy": [round(float(v), 1)
                                     for v in qm.mean(0)], "robot_map_xy": [round(float(v), 1) for v in rp],
                                     "static_lethal_frac": round(float(np.mean(lk["cls"] == T.LETHAL)), 2)})
        # obstacles vs static (every ~2 s)
        if T_mo is None or static is None or ts_ - t_last_rec < 2.0:
            continue
        t_last_rec = ts_
        Xc, Yc = grid.centers()
        rx, ry = T_ob[0, 3], T_ob[1, 3]
        dd = np.hypot(Xc - rx, Yc - ry)
        sel = (dd >= 2.0) & (dd <= 10.0)
        q = np.c_[Xc[sel], Yc[sel]]
        qm = q @ T_mo[:2, :2].T + T_mo[:2, 3]
        lk = lookup(qm)
        L, F = lethal[sel], free[sel]
        U = ~(L | F)
        struct = np.nan_to_num(lk["obstacle_h"]) >= 0.5
        over = np.isfinite(lk["overhang_h"]) & ~np.isfinite(lk["obstacle_h"]) & (lk["cls"] != T.LETHAL)
        step = ((lk["reasons"] & T.R_STEP) > 0) & ((lk["reasons"] & T.R_OBSTACLE) == 0)
        drv = (lk["driven"] > 0) & (lk["cls"] != T.LETHAL)
        for name, msk in (("struct", struct), ("overhang_only", over), ("static_step", step), ("driven_free", drv)):
            ob[name + "_n"] += int(msk.sum())
            ob[name + "_lethal"] += int((msk & L).sum())
            ob[name + "_free"] += int((msk & F).sum())
            ob[name + "_unknown"] += int((msk & U).sum())
        # new obstacles next to the robot (operator, people): live lethal on static driven-free cells within 3 m
        near = sel & (dd <= 3.0)
        qn = np.c_[Xc[near], Yc[near]] @ T_mo[:2, :2].T + T_mo[:2, 3]
        lkn = lookup(qn)
        newobs = lethal[near] & (lkn["driven"] > 0) & (lkn["cls"] != T.LETHAL)
        ob["samples"] += 1
        ob["samples_newobs_near"] += int(newobs.sum() >= 3)
    blk = dict(wb)
    blk["core_static"] = dict(wb["core_static"])
    # cluster events by map position (5 m)
    cl = []
    for e in wb["events"]:
        for c in cl:
            if np.hypot(e["map_xy"][0] - c["map_xy"][0], e["map_xy"][1] - c["map_xy"][1]) < 5.0:
                c["n"] += 1
                c["t_last"] = e["t"]
                c["static_lethal_frac"] = max(c["static_lethal_frac"], e["static_lethal_frac"])
                break
        else:
            cl.append({"map_xy": e["map_xy"], "n": 1, "t_first": e["t"], "t_last": e["t"],
                       "static_lethal_frac": e["static_lethal_frac"]})
    blk["clusters"] = sorted(cl, key=lambda c: -c["n"])
    blk.pop("events")
    res["would_block"] = blk
    res["obstacles_vs_static"] = {k: v for k, v in ob.items()}
    for name in ("struct", "overhang_only", "static_step", "driven_free"):
        n = max(ob[name + "_n"], 1)
        res["obstacles_vs_static"][name + "_lethal_frac"] = round(ob[name + "_lethal"] / n, 4)
        res["obstacles_vs_static"][name + "_unknown_frac"] = round(ob[name + "_unknown"] / n, 4)
    # ---------------------------------------------------------------- commands
    sh = B["/nav/cmd_vel_shadow"]
    jy = B["/joy_teleop/cmd_vel"]
    st = B["/nav/route_manager/status"]
    sts = [(t, json.loads(m.data)) for t, m in st]
    gate = [(t, json.loads(m.data)) for t, m in B["/nav/cmd_gate/state"]]
    if wt.size and sts:
        grid_t = np.arange(wt[0], wt[-1], 0.1)
        sht = np.array([t for t, _ in sh]) if sh else np.zeros(0)
        shv = np.array([m.linear.x for _, m in sh]) if sh else np.zeros(0)
        shw = np.array([m.angular.z for _, m in sh]) if sh else np.zeros(0)
        jt = np.array([t for t, _ in jy]) if jy else np.zeros(0)
        jv = np.array([m.linear.x for _, m in jy]) if jy else np.zeros(0)
        jw = np.array([m.angular.z for _, m in jy]) if jy else np.zeros(0)
        stt = np.array([t for t, _ in sts])

        def last(tarr, varr, t, maxage):
            k = np.searchsorted(tarr, t, side="right") - 1
            ok = (k >= 0) & (t - tarr[np.clip(k, 0, None)] <= maxage)
            out = np.where(ok, varr[np.clip(k, 0, None)], np.nan) if len(tarr) else np.full(len(t), np.nan)
            return out
        v_act = np.interp(grid_t, wt, wv)
        w_act = np.interp(grid_t, wt, ww)
        v_sh = np.nan_to_num(last(sht, shv, grid_t, 0.35)) if len(sht) else np.zeros(len(grid_t))
        w_sh = np.nan_to_num(last(sht, shw, grid_t, 0.35)) if len(sht) else np.zeros(len(grid_t))
        v_j = last(jt, jv, grid_t, 0.3) if len(jt) else np.full(len(grid_t), np.nan)
        w_j = last(jt, jw, grid_t, 0.3) if len(jt) else np.full(len(grid_t), np.nan)
        k = np.clip(np.searchsorted(stt, grid_t, side="right") - 1, 0, len(stt) - 1)
        state = np.array([sts[i][1].get("state") for i in k])
        xt = np.array([sts[i][1].get("cross_track_m") if sts[i][1].get("cross_track_m") is not None else 99.0
                       for i in k], float)
        stale = grid_t - stt[k] > 2.0
        follow = np.isin(state, ["FOLLOWING", "DETOUR"]) & ~stale
        on_route = follow & (xt < 0.5)
        moving = v_act > 0.3
        sel = on_route & moving
        cmd = {"samples_10hz": int(len(grid_t)), "following_frac": round(float(follow.mean()), 3),
               "on_route_frac": round(float(on_route.mean()), 3), "on_route_moving": int(sel.sum())}
        if sel.any():
            shadow_stop = sel & (v_sh < 0.05)
            cmd["shadow_stop_frac_on_route_moving"] = round(float(shadow_stop.mean() / max(sel.mean(), 1e-9)), 4)
            cmd["v_shadow_median"] = round(float(np.median(v_sh[sel])), 3)
            cmd["v_actual_median"] = round(float(np.median(v_act[sel])), 3)
            # turn agreement: curvature (w / v) of the shadow command vs the measured motion
            ks = w_sh[sel] / np.maximum(v_sh[sel], 0.05)
            ka = w_act[sel] / np.maximum(v_act[sel], 0.05)
            okk = v_sh[sel] > 0.1
            if okk.sum() > 10:
                cmd["curvature_corr"] = round(float(np.corrcoef(ks[okk], ka[okk])[0, 1]), 3)
                cmd["curvature_abs_diff_median"] = round(float(np.median(np.abs(ks[okk] - ka[okk]))), 3)
                cmd["yaw_rate_abs_diff_median"] = round(float(np.median(np.abs(w_sh[sel][okk] -
                                                                              ka[okk] * v_sh[sel][okk]))), 3)
                turn = np.abs(ka[okk]) > 0.2
                if turn.sum() > 5:
                    cmd["turn_sign_agreement"] = round(float(np.mean(np.sign(ks[okk][turn]) == np.sign(ka[okk][turn]))), 3)
            vj = v_j[sel]
            okj = np.isfinite(vj)
            if okj.sum() > 10:
                cmd["v_joy_median"] = round(float(np.median(vj[okj])), 3)
                kj = w_j[sel][okj] / np.maximum(np.abs(vj[okj]), 0.05)
                okk2 = (v_sh[sel][okj] > 0.1)
                if okk2.sum() > 10:
                    cmd["curvature_corr_vs_joy"] = round(float(np.corrcoef(ks[okj][okk2], kj[okk2])[0, 1]), 3)
            # reasons for shadow stops (gate state)
            gt = np.array([t for t, _ in gate]) if gate else np.zeros(0)
            if len(gt):
                kg = np.clip(np.searchsorted(gt, grid_t[shadow_stop], side="right") - 1, 0, len(gt) - 1)
                cmd["shadow_stop_gate_reasons"] = dict(collections.Counter(gate[i][1].get("reason") for i in kg))
            cmd["shadow_stop_states"] = dict(collections.Counter(state[shadow_stop]))
        cmd["state_time_frac"] = {s: round(float(np.mean(state == s)), 3) for s in sorted(set(state))}
        res["commands"] = cmd
    # ---------------------------------------------------------------- misc
    res["exe_path_outcomes"] = dict(collections.Counter(int(m.result.outcome) for _, m in
                                                        B["/move_base_flex/exe_path/result"]))
    evs = [json.loads(m.data).get("event", "") for _, m in B["/nav/route_manager/events"]]
    res["route_manager_events"] = {"detour": sum("detour of" in e for e in evs),
                                   "blocked": sum("-> BLOCKED" in e for e in evs),
                                   "rerouted": sum("re-routed" in e for e in evs),
                                   "stopped_localization": sum("-> STOPPED_LOCALIZATION" in e for e in evs),
                                   "succeeded": sum("-> SUCCEEDED" in e for e in evs),
                                   "failed": sum("-> FAILED" in e for e in evs)}
    res["route_manager_events_sample"] = evs[:40]
    dv = []
    pth = os.path.join(a.run, "driver_events.jsonl")
    if os.path.exists(pth):
        dv = [json.loads(l) for l in open(pth)]
    plans = [e for e in dv if e.get("event") == "plan"]
    res["plans"] = {"n": len(plans), "ok": sum(1 for e in plans if e["ok"]),
                    "wall_s_median": round(float(np.median([e["wall_s"] for e in plans])), 3) if plans else None,
                    "wall_s_max": round(float(np.max([e["wall_s"] for e in plans])), 3) if plans else None,
                    "length_m_median": round(float(np.median([e["length_m"] for e in plans if e["ok"]])), 1)
                    if any(e["ok"] for e in plans) else None,
                    "failures": [e["msg"] for e in plans if not e["ok"]][:10]}
    res["driver"] = dict(collections.Counter(e.get("event") for e in dv))
    res["driver_results"] = dict(collections.Counter(str(e.get("outcome")) for e in dv if e.get("event") == "result"))
    stl = [json.loads(m.data) for _, m in B["/nav/live_traversability/stats"]]
    if stl:
        res["live_layer_ms_median"] = {k: round(float(np.median([s[k] for s in stl if k in s])), 1)
                                       for k in ("parse", "scan", "update", "publish")}
    ls = [m.message for _, m in B["/localization/status"]]
    res["localization_status_frac"] = {k: round(v / max(len(ls), 1), 3) for k, v in collections.Counter(ls).items()}
    cpu = os.path.join(a.run, "cpu.json")
    if os.path.exists(cpu):
        c = json.load(open(cpu))
        res["cpu"] = {n: {k: v for k, v in s.items() if k != "series"} for n, s in c["nodes"].items()}
    out = a.out or os.path.join(a.run, "shadow_summary.json")
    with open(out, "w") as f:
        json.dump(res, f, indent=1)
    print(json.dumps({k: v for k, v in res.items() if k not in ("route_manager_events_sample",)}, indent=1)[:6000])


if __name__ == "__main__":
    main()
