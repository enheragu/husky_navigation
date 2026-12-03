#!/usr/bin/env python3
"""PC tool for the black box's incidents (nav_blackbox; copy <root>/incidents/<incident> from the robot first).

  incident_tool.py list <root | incidents dir>                    table: time, triggers, mission state, files
  incident_tool.py show <incident> [--every 1.0]                  summary + timeline from light.bag (mission states,
                                                                  gate reason, localization, cmd_vel at each stage)
  incident_tool.py sim <incident> <out> [--lead 40] [--rate 0.5] [--port 11501] [--map-root R]
        closed-loop re-run in the simulator (nav_bringup/tools/sim_campaign.py one): the robot starts where it was
        `lead` s before the trigger, follows the incident's route (its GeoJSON), meets the unexpected obstacles of the
        live grid at the trigger (cells the static map does not explain, as standing discs) and the same operator /
        system events (dead-man released, STOP, takeovers, LOST / DEGRADED) at the same times; exit 0 clean,
        1 failing, 75 starved of CPU (INCONC: re-run later or at a lower --rate)
  incident_tool.py shadow <incident> <out> [--version V] [--port 11501] [--map-root R]
        open-loop replay of the recorded sensors through the real stack in shadow mode (nav_bringup/tools/
        shadow_eval.sh: husky_nav_replay on heavy.bag + ouster_metadata.json -> FAST-LIO -> lidar_localization ->
        nav_bringup shadow), driven along the robot's recorded path (/localization/pose of light.bag, written as the
        trajectory CSV of a scratch map root that links the real version)
Needs the RoboStack Noetic env (+ nav_ws for sim / shadow).
"""
import argparse
import glob
import json
import math
import os
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.join(HERE, "..", "..")
for _p in ("nav_blackbox/src", "nav_bringup/src", "umh_map_builder/src", "map_session_logger/src"):
    _q = os.path.join(REPO, _p)
    if os.path.isdir(_q) and _q not in sys.path:
        sys.path.append(_q)
MAP_ROOT = os.environ.get("NAV_MAP_ROOT")   # dev/dev_env.sh
NAV_TOOLS = os.path.join(REPO, "nav_bringup", "tools")


def load_summary(inc):
    p = os.path.join(inc, "summary.json")
    return json.load(open(p)) if os.path.exists(p) else {}


def cmd_list(a):
    root = a.root
    d = os.path.join(root, "incidents") if os.path.isdir(os.path.join(root, "incidents")) else root
    for name in sorted(os.listdir(d)):
        inc = os.path.join(d, name)
        if not os.path.isdir(inc):
            continue
        s = load_summary(inc)
        m = s.get("mission") or {}
        size = sum(os.path.getsize(p) for p in glob.glob(os.path.join(inc, "*"))) / 1e6
        print("%-32s %-30s %-22s %-8s %6.0f MB  %s" % (
            name, ",".join(q["kind"] for q in s.get("triggers", [])) or "(being written?)", m.get("state"),
            (s.get("gate") or {}).get("reason"), size, (m.get("message") or "")[:60]))
    return 0


def read_light(inc, topics=None):
    """[(t, topic, msg)] of light.bag (deserialized)."""
    import rosbag
    out = []
    with rosbag.Bag(os.path.join(inc, "light.bag")) as b:
        for topic, msg, t in b.read_messages(topics=topics):
            out.append((t.to_sec(), topic, msg))
    return out


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def cmd_show(a):
    inc = a.incident
    md = os.path.join(inc, "summary.md")
    if os.path.exists(md):
        print(open(md).read())
    s = load_summary(inc)
    T = s.get("time")
    msgs = read_light(inc, ["/nav/route_manager/status", "/nav/cmd_gate/state", "/localization/status",
                            "/nav/cmd_vel_raw", "/cmd_vel", "/nav/cmd_vel", "/husky_velocity_controller/cmd_vel",
                            "/joy_teleop/cmd_vel", "/localization/pose"])
    if not msgs:
        return 0
    T = T or msgs[-1][0]
    cur = {}
    t_next = msgs[0][0]
    print("\n## Timeline (t - trigger, s)\n\n  t      mission               gate reason            loc        raw   gate   mux   joy   pose")
    for t, topic, m in msgs:
        if topic == "/nav/route_manager/status":
            d = json.loads(m.data)
            cur["state"] = d.get("state")
        elif topic == "/nav/cmd_gate/state":
            cur["gate"] = json.loads(m.data).get("reason")
        elif topic == "/localization/status":
            cur["loc"] = m.message
        elif topic == "/localization/pose":
            cur["pose"] = "(%.1f, %.1f)" % (m.pose.pose.position.x, m.pose.pose.position.y)
        else:
            k = {"/nav/cmd_vel_raw": "raw", "/cmd_vel": "out", "/nav/cmd_vel": "out",
                 "/husky_velocity_controller/cmd_vel": "mux", "/joy_teleop/cmd_vel": "joy"}[topic]
            cur[k] = (m.linear.x, t)
        if t >= t_next:
            t_next = t + a.every

            def v(k):
                q = cur.get(k)
                return "%5.2f" % q[0] if q and t - q[1] < 0.6 else "    -"
            print("%7.1f  %-20s  %-22s %-9s %s  %s  %s  %s  %s" % (t - T, cur.get("state"), cur.get("gate"),
                                                             cur.get("loc"), v("raw"), v("out"), v("mux"), v("joy"),
                                                             cur.get("pose", "")))
    return 0


# ------------------------------------------------------------------------------------------------ sim
def windows(series, pred, t0, t1):
    """[(a, b)] (absolute) where pred(value) holds, from a time series [(t, value)] clipped to [t0, t1]."""
    out, start = [], None
    for t, v in series:
        if pred(v) and start is None:
            start = t
        elif not pred(v) and start is not None:
            out.append((start, t))
            start = None
    if start is not None:
        out.append((start, t1))
    return [(max(a, t0), min(b, t1)) for a, b in out if b > t0 and a < t1]


def scenario_from_incident(inc, lead, map_root):
    """nav_sim / sim_campaign scenario dict from an incident folder."""
    import numpy as np
    from nav_bringup import route_core as RC
    from umh_map_builder.elevation import GridSpec
    s = load_summary(inc)
    T = s["time"]
    msgs = read_light(inc)
    version = (s.get("mission") or {}).get("map_version")
    route = None
    for t, topic, m in msgs:
        if topic == "/nav/route_manager/route_geojson" and t <= T:
            route = json.loads(m.data)
    if route is None:
        raise SystemExit("no route in the incident (light.bag /nav/route_manager/route_geojson)")
    version = version or route["features"][0]["properties"].get("map_version") or "v0002"
    t0 = max(T - lead, msgs[0][0])
    poses = [(t, m.pose.pose) for t, tp, m in msgs if tp == "/localization/pose"]
    if not poses:
        raise SystemExit("no /localization/pose in light.bag")
    tp_, p = min(poses, key=lambda q: abs(q[0] - t0))
    start = [round(p.position.x, 2), round(p.position.y, 2), round(yaw_of(p.orientation), 3)]
    t1 = T + 20.0
    ev = []
    gate = [(t, json.loads(m.data)) for t, tp, m in msgs if tp == "/nav/cmd_gate/state"]
    for a, b in windows([(t, g) for t, g in gate], lambda g: (g.get("deadman") or {}).get("configured") and
                        not (g.get("deadman") or {}).get("held"), t0, t1):
        ev.append({"type": "deadman", "t": round(a - t0, 1), "dur": round(b - a, 1)})
    for a, b in windows([(t, g) for t, g in gate], lambda g: (g.get("stop") or {}).get("latched"), t0, t1):
        ev.append({"type": "stop", "t": round(a - t0, 1), "dur": round(b - a, 1)})
    joy = [t for t, tp, m in msgs if tp == "/joy_teleop/cmd_vel"]
    if joy:
        series, prev = [], None
        for t in joy:
            if prev is not None and t - prev > 0.5:
                series.append((prev + 0.5, False))
            series.append((t, True))
            prev = t
        series.append((prev + 0.5, False))
        for a, b in windows(series, bool, t0, t1):
            ev.append({"type": "takeover", "t": round(a - t0, 1), "dur": round(b - a, 1), "v": 0.0, "w": 0.0,
                       "then": "resume"})
    loc = [(t, m.message) for t, tp, m in msgs if tp == "/localization/status"]
    for st in ("LOST", "DEGRADED"):
        for a, b in windows(loc, lambda v, st=st: v == st, t0, t1):
            ev.append({"type": "loc", "status": st, "t": round(a - t0, 1), "dur": round(b - a, 1)})
    # unexpected obstacles of the live grid at the trigger, in the map frame (map -> odom from /tf)
    people = []
    grids = [(t, m) for t, tp, m in msgs if tp == "/blackbox/live_grid" and t <= T + 1.0]
    tfs = [(t, tr) for t, tp, m in msgs if tp == "/tf" for tr in m.transforms
           if tr.header.frame_id == "map" and tr.child_frame_id == "odom"]
    if grids and tfs:
        tg, g = grids[-1]
        _, tr = min(tfs, key=lambda q: abs(q[0] - tg))
        yaw = yaw_of(tr.transform.rotation)
        c, s_ = math.cos(yaw), math.sin(yaw)
        info = g.info
        grid = GridSpec(info.origin.position.x, info.origin.position.y, info.resolution, info.width, info.height)
        d = np.asarray(g.data, np.int8).reshape(grid.shape)
        X, Y = grid.centers()
        sel = d >= 100
        P = np.c_[X[sel], Y[sel]]                                        # odom
        Pm = np.c_[c * P[:, 0] - s_ * P[:, 1] + tr.transform.translation.x,
                   s_ * P[:, 0] + c * P[:, 1] + tr.transform.translation.y]
        try:
            sg, mask = RC.load_static_mask(os.path.join(map_root, version), 0.5)
            Pm = Pm[~RC.explained_by_static(Pm, (sg, mask))]
        except Exception as e:
            print("static map not loaded (%s): every live obstacle becomes a disc" % e)
        if len(Pm):
            q = np.unique(np.round(Pm / 0.4) * 0.4, axis=0)
            people = [{"path": [[round(float(x), 2), round(float(y), 2)]], "radius": 0.25, "t0": 0.0, "kind": "live"}
                      for x, y in q[:400]]
    return {"name": "incident_" + os.path.basename(os.path.abspath(inc)), "seed": -1, "generator": 0,
            "map_version": version, "interactive": True, "start": start, "allow_inferred": True, "max_speed": 0.0,
            "goal": {"geojson": route}, "people": people, "walls": [], "events": sorted(ev, key=lambda q: q["t"]),
            "planned": {"length_m": float(route["features"][0]["properties"].get("length_m", 0.0)), "inferred_m": 0.0,
                        "edges": route["features"][0]["properties"].get("edges", [])},
            "budget_s": round(lead + 600.0, 0), "expect": "ANY", "permanent_obstacle_s": [1.0] if people else [],
            "start_delay_s": 4.0, "incident": {"dir": os.path.abspath(inc), "trigger_time": T, "lead_s": lead}}


def cmd_sim(a):
    sys.path.insert(0, NAV_TOOLS)
    import sim_campaign as SC
    sc = scenario_from_incident(a.incident, a.lead, a.map_root)
    os.makedirs(a.out, exist_ok=True)
    scp = os.path.join(os.path.abspath(a.out), "scenario.json")
    with open(scp, "w") as f:
        json.dump(sc, f, indent=1)
    print("scenario: start %s, %d obstacles, events %s -> %s" % (sc["start"], len(sc["people"]),
                                                               [e["type"] for e in sc["events"]], scp))
    res = SC.run_one(scp, a.out, a.port, a.rate, a.map_root)
    r = SC.evaluate(sc, res, os.path.abspath(a.out))
    print(json.dumps(r, indent=1))
    return 1 if r["fail"] else 75 if r.get("inconc") else 0


# ------------------------------------------------------------------------------------------------ shadow
def cmd_shadow(a):
    inc = os.path.abspath(a.incident)
    s = load_summary(inc)
    version = a.version or (s.get("mission") or {}).get("map_version") or "v0002"
    if not os.path.exists(os.path.join(inc, "heavy.bag")) or not os.path.exists(os.path.join(inc, "ouster_metadata.json")):
        raise SystemExit("the incident has no heavy.bag / ouster_metadata.json: no sensor replay possible")
    out = os.path.abspath(a.out)
    os.makedirs(out, exist_ok=True)
    from umh_map_builder.geodesy import EnuFrame
    import numpy as np
    import yaml
    real = os.path.join(a.map_root, version)
    root = os.path.join(out, "map_root")
    vdir = os.path.join(root, version)
    os.makedirs(os.path.join(vdir, "trajectories"), exist_ok=True)
    for n in os.listdir(real):
        if n != "trajectories" and not os.path.exists(os.path.join(vdir, n)):
            os.symlink(os.path.join(real, n), os.path.join(vdir, n))
    for n in ("cache", "annotations"):
        if os.path.exists(os.path.join(a.map_root, n)) and not os.path.exists(os.path.join(root, n)):
            os.symlink(os.path.join(a.map_root, n), os.path.join(root, n))
    with open(os.path.join(real, "georef.yaml")) as f:
        g = yaml.safe_load(f)
    enu = EnuFrame.from_dict(g.get("enu_origin", g))            # georef.yaml: the map frame's ENU origin
    session = "incident_" + os.path.basename(inc)
    csv = os.path.join(vdir, "trajectories", session + "_base_link.csv")
    poses = [(t, m.pose.pose) for t, tp, m in read_light(inc, ["/localization/pose"])]
    if a.traj:                                    # the robot's path from elsewhere (e.g. a version's trajectory CSV)
        shutil.copy(a.traj, csv)
    elif not poses:
        raise SystemExit("no /localization/pose in light.bag (localization not running?): pass --traj <stamp,x,y,...,lat,lon csv>")
    else:
        P = np.array([[t, p.position.x, p.position.y, p.position.z, math.degrees(yaw_of(p.orientation))]
                      for t, p in poses])
        lat, lon, alt = enu.to_geodetic(P[:, 1:4])
        with open(csv, "w") as f:
            f.write("stamp,x,y,z,yaw_deg,lat,lon,alt\n")
            for k in range(len(P)):
                f.write("%.6f,%.3f,%.3f,%.3f,%.2f,%.8f,%.8f,%.3f\n" % (P[k, 0], P[k, 1], P[k, 2], P[k, 3], P[k, 4],
                                                                      lat[k], lon[k], alt[k]))
    bags = os.path.join(out, "bags")
    os.makedirs(bags, exist_ok=True)
    for n in ("heavy.bag", "light.bag", "ouster_metadata.json"):
        if not os.path.exists(os.path.join(bags, n)):
            os.symlink(os.path.join(inc, n), os.path.join(bags, n))
    # shadow_eval.sh hard-codes its master port (11451): run a copy on our port
    src = open(os.path.join(NAV_TOOLS, "shadow_eval.sh")).read().replace("11451", str(a.port))
    sh = os.path.join(out, "shadow_eval_port%d.sh" % a.port)
    with open(sh, "w") as f:
        f.write(src.replace('NT=$(rospack find nav_bringup)/tools', 'NT=%s' % NAV_TOOLS))
    os.chmod(sh, 0o755)
    env = dict(os.environ, MAP_ROOT=root, MAP_VERSION=version)
    placedb = os.path.join(a.map_root, "cache", "lidar_localization", "%s_placedb.npz" % version)
    if os.path.exists(placedb):
        env["PLACEDB"] = placedb
    if not os.environ.get("NAV_DEV_ENV"):
        sys.exit("incident_tool.py: source dev/dev_env.sh first (the shadow replay needs the NAV_* paths)")
    cmd = ["flock", os.environ["NAV_HEAVY_IO_LOCK"], "nice", "-n", "15", "ionice", "-c3", sh, bags,
           os.path.join(out, "shadow"), session]
    print(" ".join(cmd))
    return subprocess.call(cmd, env=env)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sp = ap.add_subparsers(dest="cmd")
    p = sp.add_parser("list")
    p.add_argument("root")
    p = sp.add_parser("show")
    p.add_argument("incident")
    p.add_argument("--every", type=float, default=1.0)
    p = sp.add_parser("sim")
    p.add_argument("incident")
    p.add_argument("out")
    p.add_argument("--lead", type=float, default=40.0)
    p.add_argument("--rate", type=float, default=0.5)
    p.add_argument("--port", type=int, default=11501)
    p.add_argument("--map-root", default=MAP_ROOT)
    p = sp.add_parser("shadow")
    p.add_argument("incident")
    p.add_argument("out")
    p.add_argument("--version")
    p.add_argument("--traj", help="trajectory CSV (stamp,x,y,z,yaw_deg,lat,lon,alt) when light.bag has no poses")
    p.add_argument("--port", type=int, default=11501)
    p.add_argument("--map-root", default=MAP_ROOT)
    a = ap.parse_args(argv)
    f = {"list": cmd_list, "show": cmd_show, "sim": cmd_sim, "shadow": cmd_shadow}.get(a.cmd)
    if f is None:
        ap.print_help()
        return 2
    return f(a)


if __name__ == "__main__":
    sys.exit(main())
