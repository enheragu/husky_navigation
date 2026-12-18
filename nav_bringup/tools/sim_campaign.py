#!/usr/bin/env python3
"""DEV tool: fuzz / soak campaign of the navigation stack in the closed-loop simulation (tools/nav_sim.py), with
automatic checks, failure artefacts and a report. One run = one random scenario fully determined by (seed, map
version, GENERATOR_VERSION):

- a random route over the whole map: start on a driven edge (footprint free), 1-3 waypoints beside the graph (driven, or
  also inferred with allow_inferred) on ground the navigation grid lets the robot use, and which both planners reach: the
  scenario is the same whatever plans it in the stack (--planner grid | graph), so that they can be compared; on a map
  without a navigation grid, waypoints on the graph. Optional final heading (GeoJSON route with final_yaw_deg), length 40-260 m;
- random people (standing on / beside the route, crossing, walking towards the robot) and barriers across the corridor
  (transient or permanent), timed to meet the robot;
- random operator / system events: dead-man (L2) released, joystick takeovers (the operator drives the robot, then a
  fresh L2 press or the GUI's «Reanudar»), autonomy STOP latched / released, localization LOST / DEGRADED windows.

The stack is the real one (nav.launch: route manager, move_base_flex + TEB, cmd_gate armed with the L2 dead-man; the
robot's twist_mux configuration) on SIMULATED TIME: the simulator publishes /clock at `rate` x wall time (default 0.5:
at 1x and above the loaded shared PC changes the closed-loop behaviour, see docs/nav_bringup.md).

Checks per run (findings): outcome with its reason (FAILED / REFUSED need a code; FAILED without a permanent obstacle
on the route = unexpected), timeout (time budget from the route length and the events), stuck (robot still > 45 s
while the mission drives), oscillation (FOLLOWING / DETOUR / BLOCKED cycling without progress; pivoting back and forth
in place), collision with the simulator's truth obstacles (static map obstacles; people / barriers with the robot
moving), autonomy output (/cmd_vel from the gate) non-zero while it must be zero (dead-man released, STOP latched,
LOST, joystick takeover), speed above max_speed (DEGRADED: above degraded_speed).
CPU starvation (the PC is shared): /clock is wall-time based, so a starved stack falls behind it and its result says
nothing about the code. Each run measures the controller's late cycles (move_base_flex at 10 Hz of simulated time),
the simulator's own late physics steps, the /clock gaps and the stack's own missed-rate warnings in nav.log
(move_base_flex "Calculation needs too much time", costmap "Map update loop missed its desired rate"); beyond
STARVED_* the run is INCONC (its findings are listed, the run counts neither as a pass nor as a failure).
The operator clears the way: standing people and barriers within 12 m of a robot BLOCKED without alternative for 60 s
(operator_clear_s; 0: never) leave, so the rest of the route is tested too. Long re-routes (1-2 km on the campus) are
not accepted here; mission_fuzz.py covers that. BLOCKED without alternative for 120 s (blocked_giveup_s) with none of
them near is a static block: the run stops there as a budget timeout (WARN) and the finding names the map place.
Failed runs keep their folder: scenario.json (+ seed), sim_summary.json, sim.bag (route manager status / events, gate
state, every cmd_vel stage, truth, joystick, localization status, exe_path results), nav.log, ros_log/ (rosout);
passing runs keep only scenario.json + sim_summary.json + result.json.

  sim_campaign.py campaign <out> [--n 30] [--seed0 0] [--map-version LATEST] [--rate 0.5] [--port 11501] [--resume]
                  [--planner graph]        # plan on the path graph (default: the stack's, the navigation grid)
                  [--deadline HH:MM]       # no run started after it
                  [--max-budget-s S]       # only seeds whose time budget is <= S simulated seconds (shorter campaign)
  sim_campaign.py one <scenario.json> <out dir> [--planner graph] [--rate 0.5] [--port 11501]    # reproduce one run
  sim_campaign.py gen <seed> [--map-version LATEST]                              # print a scenario
  sim_campaign.py report <out>                                                   # rebuild summary.md / .json
Exit code (campaign, one): 0 clean, 1 failing runs, 75 no failing run but INCONC (starved) ones, 2 master busy.
Needs the RoboStack Noetic env + nav_ws (source fastlio/env.sh; source nav_ws/devel/setup.bash); one master per port
(default 11501). Nightly: tools/sim_nightly.sh; on the shared PC run it under tools/resguard.py's policy.
"""
import argparse
import json
import re
import math
import os
import shutil
import signal
import subprocess
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.join(HERE, "..", "..")
for _p in ("nav_bringup/src", "umh_map_builder/src", "map_session_logger/src"):
    _q = os.path.join(REPO, _p)
    if os.path.isdir(_q) and _q not in sys.path:
        sys.path.append(_q)            # after a catkin devel space (its nav_bringup has the generated messages)

GENERATOR_VERSION = 3                       # 3: waypoints on the navigation grid (same scenarios as 2 without one)
MAP_ROOT = os.environ.get("NAV_MAP_ROOT")   # dev/dev_env.sh
OUTCOME = {0: "SUCCEEDED", 1: "FAILED", 2: "CANCELED", 3: "REFUSED", -1: "NONE"}
ACTIVE = ("FOLLOWING", "DETOUR", "ALIGNING")
BAG_TOPICS = ["/sim/truth", "/nav/route_manager/status", "/nav/route_manager/events", "/nav/route_manager/route_geojson",
              "/nav/cmd_gate/state", "/nav/cmd_gate/stop_latched", "/nav/cmd_vel_raw", "/cmd_vel",
              "/husky_velocity_controller/cmd_vel", "/joy_teleop/cmd_vel", "/joy_teleop/joy", "/localization/status",
              "/move_base_flex/exe_path/result", "/rosout_agg"]


# ------------------------------------------------------------------------------------------------ generator
class MapData(object):
    """Routers (route_manager.yaml parameters; grid None: no navigation grid) and the simulator's static obstacles of a map
    version."""

    def __init__(self, map_root, version):
        import yaml
        from nav_bringup import grid_router as GR
        from nav_bringup import route_core as RC
        from umh_map_builder import pathgraph as PG
        from umh_map_builder import products as PRD
        from umh_map_builder import traversability as T
        if version in ("", "LATEST"):
            with open(os.path.join(map_root, "LATEST")) as f:
                version = f.read().strip()
        self.version = version
        vdir = os.path.join(map_root, version)
        with open(os.path.join(REPO, "nav_bringup", "config", "route_manager.yaml")) as f:
            rm = yaml.safe_load(f) or {}
        self.graph = PG.load_yaml(os.path.join(vdir, "products", "path_graph", "path_graph.yaml"))
        self.router = RC.GraphRouter(self.graph, rm.get("route") or {}, rm.get("routing") or {})
        self.grid = None
        if os.path.exists(GR.navgrid_path(vdir)):
            self.grid = GR.load_router(vdir, "grid", rm.get("route") or {}, rm.get("routing") or {})
        self.rp = RC.merged(rm.get("route") or {})
        self.g, L = PRD.read_layers(vdir, "traversability", ["cls", "reasons"])
        g = self.g
        _, Ev = PRD.read_layers(vdir, "elevation", ["driven"], (g.x0, g.y0), (g.x0 + g.nx * g.res, g.y0 + g.ny * g.res))
        self.lethal = (L["cls"] == T.LETHAL) & ((L["reasons"] & T.R_GEOMETRIC) > 0) & ~(Ev["driven"] > 0)
        pl = self.router.planner(allow_inferred=False)
        self.driven = [e for e in self.graph["edges"] if e.get("driven") and pl.usable(e) and e["length_m"] > 3.0]
        self.all = [e for e in self.graph["edges"] if e["length_m"] > 3.0]

    def usable(self, xy, allow_inferred):
        """The point can be given to both planners (it is on the grid's ground for this permission)."""
        return self.grid is None or self.grid.snap(xy, allow_inferred)["dist_m"] == 0.0

    def plan(self, pts, allow_inferred):
        """The route through the points as the stack plans it: on the grid, when the graph reaches them too. Raises
        ValueError."""
        r = self.router.plan_via(pts, allow_inferred=allow_inferred)
        if self.grid is None:
            return r
        g = self.grid.plan_via(pts, allow_inferred=allow_inferred)
        g.graph_m = r.length
        return g

    def refused(self, pts):
        """Neither planner reaches the points without permission for ground not driven."""
        for q in (self.router, self.grid):
            try:
                if q is not None and q.plan_via(pts, allow_inferred=False):
                    return False
            except ValueError:
                pass
        return True

    def free(self, x, y, yaw, margin=0.25):
        c, s = math.cos(yaw), math.sin(yaw)
        u, v = np.meshgrid(np.linspace(-0.495 - margin, 0.495 + margin, 9), np.linspace(-0.335 - margin, 0.335 + margin, 7))
        P = np.c_[x + c * u.ravel() - s * v.ravel(), y + s * u.ravel() + c * v.ravel()]
        i, j, ok = self.g.index(P)
        return bool(ok.all()) and not self.lethal[j, i].any()


def _point_on(rng, e):
    P = np.asarray(e["points"], float)
    k = int(rng.randint(1, len(P) - 1)) if len(P) > 2 else 0
    k2 = min(k + 1, len(P) - 1)
    yaw = math.atan2(P[k2, 1] - P[k, 1], P[k2, 0] - P[k, 0]) if k2 != k else 0.0
    return P[k, :2].copy(), yaw


def generate(seed, md):
    """Scenario dict for nav_sim / this campaign (times of people, barriers and events relative to the goal)."""
    rng = np.random.RandomState(seed)
    rp = md.rp
    route = None
    for _attempt in range(20):       # a start on a piece of the driven graph no request can be planned from: another
        for _ in range(200):
            e = md.driven[rng.randint(len(md.driven))]
            xy, yaw = _point_on(rng, e)
            yaw += math.pi if rng.random() < 0.5 else 0.0
            yaw += rng.uniform(-0.3, 0.3)
            if md.free(xy[0], xy[1], yaw) and md.usable(xy, False):
                break
        ai = bool(rng.random() < 0.2)
        pool = md.all if ai else md.driven
        for _ in range(200):
            wps = []
            for _k in range(rng.choice([1, 1, 2, 3])):
                q, _y = _point_on(rng, pool[rng.randint(len(pool))])
                if md.grid is not None:                      # beside the graph's line
                    q = q + rng.uniform(-1.0, 1.0, 2)
                wps.append(q)
            try:                                             # as the route manager plans it (driven only unless ai)
                if not all(md.usable(q, ai) for q in wps):
                    raise ValueError("a waypoint off the usable ground")
                r, rf = md.plan([xy] + wps, ai), False
            except ValueError:
                if rng.random() > 0.1:                       # keep ~10 % of the requests it must refuse
                    continue
                try:
                    r, rf = md.plan([xy] + wps, True), True
                except ValueError:
                    continue
                if md.grid is not None and not md.refused([xy] + wps):
                    continue
            route, goal_wps, refuse = r, wps, rf             # the last plannable request (its own waypoints)
            if 40.0 <= r.length <= 260.0:
                break
        if route is not None:
            break
    if route is None:
        raise ValueError("seed %d: no plannable request from 20 starts on map %s" % (seed, md.version))
    wps = goal_wps
    planned = {"length_m": round(route.length, 1), "inferred_m": round(route.inferred_length(), 1),
               "graph_m": round(getattr(route, "graph_m", route.length), 1), "edges": [int(x) for x in route.edges()]}
    sc = {"name": "c%05d" % seed, "seed": int(seed), "generator": GENERATOR_VERSION, "map_version": md.version,
          "interactive": True, "start": [round(float(xy[0]), 2), round(float(xy[1]), 2), round(float(yaw), 3)],
          "allow_inferred": ai, "max_speed": 0.0, "planned": planned, "people": [], "walls": [], "events": [],
          "start_delay_s": 4.0}
    if refuse:
        sc["expect"] = "REFUSED"
    fy = None
    if rng.random() < 0.3:
        fy = round(float(rng.uniform(-180, 180)), 1)
    if fy is None:
        sc["goal"] = {"waypoints_map": [[round(float(a), 2), round(float(b), 2)] for a, b in wps]}
    else:
        from umh_map_builder.geodesy import EnuFrame
        enu = EnuFrame.from_dict(md.graph["georef"])
        W = np.asarray(wps, float)
        lat, lon, _ = enu.to_geodetic(np.c_[W, np.zeros(len(W))])
        sc["goal"] = {"geojson": {"type": "FeatureCollection", "final_yaw_deg": fy, "features": [
            {"type": "Feature", "properties": {"order": k}, "geometry": {"type": "Point", "coordinates": [
                round(float(lon[k]), 8), round(float(lat[k]), 8)]}} for k in range(len(W))]}}
        sc["final_yaw_deg"] = fy
    L = route.length
    v_eta = 0.4
    hw = route.halfwidth(rp)
    n_obs = 0
    permanent = []
    for _k in range(rng.choice([0, 1, 1, 2, 3])):           # people
        s = rng.uniform(10.0, max(L - 6.0, 11.0))
        k = route.index_at(s)
        c, yw = np.array([route.x[k], route.y[k]]), route.yaw[k]
        nrm = np.array([-math.sin(yw), math.cos(yw)])
        eta = s / v_eta
        kind = rng.choice(["stand", "stand", "beside", "cross", "oncoming"])
        if kind in ("stand", "beside"):
            off = rng.uniform(-0.3, 0.3) if kind == "stand" else rng.choice([-1, 1]) * rng.uniform(0.6, 1.6)
            t0 = max(0.0, eta - rng.uniform(5, 30))
            perm = rng.random() < 0.2
            t1 = None if perm else t0 + rng.uniform(15, 90)
            p = {"path": [[round(float(v), 2) for v in c + off * nrm]], "radius": round(float(rng.uniform(0.25, 0.4)), 2),
                 "t0": round(t0, 1)}
            if t1 is not None:
                p["t1"] = round(t1, 1)
            else:
                permanent.append(s)
        elif kind == "cross":
            sd = rng.choice([-1, 1])
            a, b = c - sd * (hw[k] + 2.5) * nrm, c + sd * (hw[k] + 2.5) * nrm
            sp = rng.uniform(0.6, 1.3)
            t0 = max(0.0, eta - rng.uniform(0, 12))
            p = {"path": [[round(float(v), 2) for v in a], [round(float(v), 2) for v in b]], "speed": round(sp, 2),
                 "t0": round(t0, 1), "t1": round(t0 + 3 * np.hypot(*(b - a)) / sp, 1), "loop": True, "radius": 0.3}
        else:
            d = np.array([math.cos(yw), math.sin(yw)])
            a = c + rng.uniform(-0.6, 0.6) * nrm
            sp = rng.uniform(0.6, 1.2)
            t0 = max(0.0, eta - 15.0)
            p = {"path": [[round(float(v), 2) for v in a], [round(float(v), 2) for v in a - 20.0 * d]],
                 "speed": round(sp, 2), "t0": round(t0, 1), "t1": round(t0 + 20.0 / sp + 5, 1), "radius": 0.3}
        p["kind"] = kind
        sc["people"].append(p)
        n_obs += 1
    if rng.random() < 0.18:                                  # barrier across the corridor
        s = rng.uniform(12.0, max(L - 8.0, 13.0))
        k = route.index_at(s)
        c, yw = np.array([route.x[k], route.y[k]]), route.yaw[k]
        nrm = np.array([-math.sin(yw), math.cos(yw)])
        ext = hw[k] + 1.5
        w = {"p0": [round(float(v), 2) for v in c - ext * nrm], "p1": [round(float(v), 2) for v in c + ext * nrm],
             "t0": round(max(0.0, s / v_eta - 20.0), 1)}
        if rng.random() < 0.5:
            w["t1"] = round(w["t0"] + rng.uniform(20, 80), 1)
        else:
            permanent.append(s)
        sc["walls"].append(w)
        n_obs += 1
    T_est = L / v_eta
    ev = []
    if rng.random() < 0.3:
        for _k in range(rng.randint(1, 3)):
            ev.append({"type": "deadman", "t": round(rng.uniform(5, max(T_est, 6)), 1), "dur": round(rng.uniform(0.5, 15), 1)})
    if rng.random() < 0.25:                                  # the operator stops the robot, or moves it slowly
        moves = rng.random() < 0.4
        ev.append({"type": "takeover", "t": round(rng.uniform(5, max(T_est, 6)), 1), "dur": round(rng.uniform(2, 8), 1),
                   "v": round(float(rng.uniform(0.1, 0.3)), 2) if moves else 0.0,
                   "w": round(float(rng.uniform(-0.4, 0.4)), 2) if moves else 0.0,
                   "then": str(rng.choice(["press", "resume"]))})
    if rng.random() < 0.25:
        ev.append({"type": "loc", "status": "LOST", "t": round(rng.uniform(5, max(T_est, 6)), 1),
                   "dur": round(rng.uniform(1, 15), 1)})
    if rng.random() < 0.2:
        ev.append({"type": "loc", "status": "DEGRADED", "t": round(rng.uniform(5, max(T_est, 6)), 1),
                   "dur": round(rng.uniform(5, 30), 1)})
    if rng.random() < 0.2:
        ev.append({"type": "stop", "t": round(rng.uniform(5, max(T_est, 6)), 1), "dur": round(rng.uniform(1, 20), 1)})
    ev.sort(key=lambda q: q["t"])
    sc["events"] = ev
    sc["permanent_obstacle_s"] = [round(float(s), 1) for s in permanent]
    sc["budget_s"] = round(60.0 + max(L, planned["graph_m"]) / 0.3 + sum(q.get("dur", 0) + 5 for q in ev) + 30.0 * n_obs +
                           (40.0 if fy is not None else 0.0), 0)
    sc.setdefault("expect", "ANY")
    return sc


# ------------------------------------------------------------------------------------------------ simulator node
def sim_node():
    """The simulator (rospy): nav_sim.Sim on simulated time (/clock at ~rate x wall), the scenario's events, monitors."""
    import actionlib
    import rospy
    import rospy.impl.simtime
    from rosgraph_msgs.msg import Clock
    from geometry_msgs.msg import Point, Twist
    from std_msgs.msg import String
    from std_srvs.srv import SetBool, Trigger
    sys.path.insert(0, HERE)
    import nav_sim
    from nav_bringup.msg import FollowRouteAction, FollowRouteGoal

    rospy.init_node("nav_sim", disable_signals=False)
    if getattr(rospy.impl.simtime, "_clock_sub", None) is not None:
        rospy.impl.simtime._clock_sub.unregister()          # this process owns the clock
    rate = float(rospy.get_param("~rate", 2.0))
    pub_clock = rospy.Publisher("/clock", Clock, queue_size=10)
    t_wall0, t_sim0 = time.time(), time.time()
    stop_clock = threading.Event()
    clock_stats = {"ticks": 0, "gaps_over_50ms": 0, "max_gap_s": 0.0}

    def clock_loop():
        last = time.time()
        while not stop_clock.is_set() and not rospy.is_shutdown():
            now = time.time()
            t = rospy.Time.from_sec(t_sim0 + (now - t_wall0) * rate)
            rospy.rostime._set_rostime(t)
            pub_clock.publish(Clock(clock=t))
            gap = now - last                                   # wall time between two /clock ticks (CPU starvation)
            clock_stats["ticks"] += 1
            clock_stats["gaps_over_50ms"] += gap > 0.05
            clock_stats["max_gap_s"] = max(clock_stats["max_gap_s"], gap)
            last = now
            time.sleep(0.004)
    th = threading.Thread(target=clock_loop)
    th.daemon = True
    th.start()

    class CampaignSim(nav_sim.Sim):
        def __init__(self):
            nav_sim.Sim.__init__(self)
            self.mon = {"status": [], "gate": [], "auto": [], "loc_windows": [], "ctrl": []}
            self.t_goal = None
            self.last_state = None
            self.blocked_since = None
            self.steps = {"n": 0, "late": 0, "lost_s": 0.0, "max_dt_s": 0.0}
            rospy.Subscriber("/nav/route_manager/status", String, self.on_status, queue_size=20)
            rospy.Subscriber("/nav/cmd_gate/state", String, self.on_gate, queue_size=20)
            rospy.Subscriber("/cmd_vel", Twist, self.on_auto, queue_size=50)
            rospy.Subscriber("/nav/cmd_vel_raw", Twist, self.on_ctrl, queue_size=50)

        def step(self, ev):
            """nav_sim's physics step (50 Hz of simulated time) + its timing: a step later than 0.1 s of simulated
            time loses motion (nav_sim caps dt), i.e. the simulator itself was starved of CPU."""
            t = rospy.get_time()
            if getattr(self, "last", None) is not None and self.t0 is not None:
                dt = t - self.last
                self.steps["n"] += 1
                self.steps["max_dt_s"] = max(self.steps["max_dt_s"], dt)
                if dt > 0.1:
                    self.steps["late"] += 1
                    self.steps["lost_s"] += dt - 0.1
            nav_sim.Sim.step(self, ev)

        def on_ctrl(self, m):
            self.mon["ctrl"].append(round(self.rel(), 2))     # move_base_flex's controller output (10 Hz nominal)

        def rel(self):
            return self.now() - (self.t_goal if self.t_goal is not None else 0.0)

        def people(self, t):
            """nav_sim's people, but one whose spawn point is within its radius + 1.5 m of the robot at its start time
            waits until the robot has moved away (the generator times them only roughly)."""
            if not hasattr(self, "_spawned"):
                self._spawned = set()
            for k, p in enumerate(self.sc.get("people", [])):
                if k in self._spawned or t < p.get("t0", 0):
                    continue
                c = np.asarray(p["path"][0], float)
                if math.hypot(self.x - c[0], self.y - c[1]) < p.get("radius", 0.3) + 1.5:
                    d = t - p["t0"] + 0.5
                    p["t0"] += d
                    if "t1" in p:
                        p["t1"] += d
                else:
                    self._spawned.add(k)
            return nav_sim.Sim.people(self, t)

        def operator(self, ev):
            """Takeover windows: the operator's joystick command (teleop publishes only while L1 is held), never into
            an obstacle (a person driving the robot looks where it goes)."""
            st = self.now()
            for j in self.takeovers:
                if j["t0"] <= st < j["t1"]:
                    v, w = j["v"], j["w"]
                    if v > 0:
                        c, s_ = math.cos(self.yaw), math.sin(self.yaw)
                        u, q = np.meshgrid(np.linspace(-0.6, 0.9, 7), np.linspace(-0.45, 0.45, 5))
                        P = np.c_[self.x + c * u.ravel() - s_ * q.ravel(), self.y + s_ * u.ravel() + c * q.ravel()]
                        i, jj, ok = self.g.index(P)
                        bad = self.static_lethal | self.dyn_mask(st)
                        if (~ok).any() or bad[jj[ok], i[ok]].any():
                            v = 0.0
                    tw = Twist()
                    tw.linear.x, tw.angular.z = v, w
                    self.pub_joy.publish(tw)

        def on_status(self, m):
            d = json.loads(m.data)
            rec = [round(self.rel(), 2), d.get("state"), d.get("progress_m"), d.get("reroutes"), d.get("code"),
                   d.get("no_alternative"), d.get("hold"), d.get("paused_by"), d.get("speed_limit")]
            if d.get("state") != self.last_state:
                rec.append(d.get("message"))
                self.last_state = d.get("state")
            self.mon["status"].append(rec)
            self.planner = d.get("planner")
            if d.get("state") == "BLOCKED" and d.get("no_alternative"):
                self.blocked_since = self.blocked_since if self.blocked_since is not None else self.now()
            else:
                self.blocked_since = None

        def near_dynamic(self, t, reach=12.0):
            """The scenario's standing people and barriers present within reach (the live layer's half window) of the
            robot at the absolute sim time t; walking people leave by themselves."""
            out = []
            for q in self.sc.get("people", []) + self.sc.get("walls", []):
                P = q["path"] if "path" in q else [q["p0"], q["p1"]]
                if not q.get("t0", 0.0) <= t < q.get("t1", 1e12) or ("path" in q and len(P) > 1):
                    continue
                a, d = np.array(P[0], float), np.array(P[-1], float) - np.array(P[0], float)
                c = np.array([self.x, self.y]) - a
                u = min(max(float(c.dot(d)) / max(float(d.dot(d)), 1e-9), 0.0), 1.0)
                if math.hypot(*(c - u * d)) <= reach:
                    out.append(q)
            return out

        def on_gate(self, m):
            d = json.loads(m.data)
            self.mon["gate"].append([round(self.rel(), 2), d.get("reason"), d.get("limit"), (d.get("out") or [0, 0])[0],
                                     bool((d.get("stop") or {}).get("latched")), (d.get("deadman") or {}).get("held")])

        def on_auto(self, m):
            self.mon["auto"].append([round(self.rel(), 3), round(m.linear.x, 3), round(m.angular.z, 3)])

        def run(self):
            self.takeovers = []
            rospy.Timer(rospy.Duration(0.02), self.operator)
            rospy.Timer(rospy.Duration(0.02), self.step)
            rospy.Timer(rospy.Duration(0.1), self.status_loop)
            rospy.Timer(rospy.Duration(0.4), self.perceive)
            rospy.Timer(rospy.Duration(0.1), self.truth)
            cl = actionlib.SimpleActionClient("/nav/route_manager/follow_route", FollowRouteAction)
            while not cl.wait_for_server(rospy.Duration(1.0)) and not rospy.is_shutdown():
                pass
            for srv in ("/nav/route_manager/resume", "/nav/cmd_gate/set_stop"):
                rospy.wait_for_service(srv)
            resume = rospy.ServiceProxy("/nav/route_manager/resume", Trigger)
            set_stop = rospy.ServiceProxy("/nav/cmd_gate/set_stop", SetBool)
            rospy.sleep(float(self.sc.get("start_delay_s", 4.0)))
            gl = self.sc["goal"]
            goal = FollowRouteGoal(allow_inferred=bool(self.sc.get("allow_inferred", False)), start_from_robot=True,
                                   max_speed=float(self.sc.get("max_speed", 0.0)))
            if "waypoints_map" in gl:
                goal.waypoints_map = [Point(x=float(p[0]), y=float(p[1])) for p in gl["waypoints_map"]]
            if "geojson" in gl:
                goal.route_geojson = json.dumps(gl["geojson"])
            t_goal = self.now()
            # people / barriers / localization windows: scenario times are relative to the goal
            for p in self.sc.get("people", []):
                p["t0"] = p.get("t0", 0.0) + t_goal
                if "t1" in p:
                    p["t1"] = p["t1"] + t_goal
            for w in self.sc.get("walls", []):
                w["t0"] = w.get("t0", 0.0) + t_goal
                if "t1" in w:
                    w["t1"] = w["t1"] + t_goal
            todo = []
            for e in self.sc.get("events", []):
                t0, t1 = e["t"], e["t"] + e.get("dur", 0.0)
                if e["type"] == "loc":
                    self.sc.setdefault("loc", []).append({"t0": t0 + t_goal, "t1": t1 + t_goal, "status": e["status"]})
                elif e["type"] == "deadman":
                    todo += [(t0, "deadman", False), (t1, "deadman", True)]
                elif e["type"] == "takeover":
                    self.takeovers.append({"t0": t0 + t_goal, "t1": t1 + t_goal, "v": e["v"], "w": e["w"]})
                    if e.get("then") == "press":
                        todo += [(t1 + 0.5, "deadman", False), (t1 + 1.2, "deadman", True)]
                    else:
                        todo.append((t1 + 2.0, "resume", None))
                elif e["type"] == "stop":
                    todo += [(t0, "stop", True), (t1, "stop", False)]
            todo.sort(key=lambda q: q[0])
            self.t_goal = t_goal
            cl.send_goal(goal)
            budget = float(self.sc.get("budget_s", 900))
            self.events.append((self.now(), "sim: goal sent (budget %.0f s)" % budget))
            timeout = False
            while not rospy.is_shutdown():
                if cl.wait_for_result(rospy.Duration(0.1)):
                    break
                r = self.rel()
                while todo and todo[0][0] <= r:
                    _, what, val = todo.pop(0)
                    try:
                        if what == "deadman":
                            self.deadman = val
                        elif what == "resume":
                            rr = resume()
                            self.events.append((self.now(), "sim: resume -> %s %s" % (rr.success, rr.message)))
                        elif what == "stop":
                            rr = set_stop(val)
                            self.events.append((self.now(), "sim: set_stop %s -> %s" % (val, rr.message)))
                    except rospy.ServiceException as ex:
                        self.events.append((self.now(), "sim: %s failed: %s" % (what, ex)))
                    self.events.append((self.now(), "sim: %s %s" % (what, val)))
                giveup, clear = float(self.sc.get("blocked_giveup_s", 120.0)), float(self.sc.get("operator_clear_s", 60.0))
                since, now = self.blocked_since, self.now()
                waited = now - since if since is not None else 0.0
                near = self.near_dynamic(now) if waited > min(giveup, clear) else []
                if near and 0 < clear < waited:
                    for q in near:
                        q["t1"] = now
                    self.blocked_since = now                  # a static block only if it stays blocked without them
                    budget += waited
                    self.events.append((now, "sim: the operator clears the way (%d people / barriers)" % len(near)))
                    near = []
                    waited = 0.0
                static_block = waited > giveup and not todo and not near
                if r > budget or static_block:
                    timeout = True
                    self.events.append((self.now(), "sim: time budget exceeded, canceling" if not static_block else
                                        "sim: BLOCKED without alternative for %.0f s with no person / barrier near: "
                                        "a static block, giving up (counts as the budget timeout)" % giveup))
                    cl.cancel_goal()
                    cl.wait_for_result(rospy.Duration(5.0))
                    break
            res = cl.get_result()
            gs = cl.get_state()
            self.result = {"goal_state": int(gs), "goal_status_text": cl.get_goal_status_text(),
                           "outcome": int(res.outcome) if res else -1, "message": res.message if res else "",
                           "distance_travelled_m": res.distance_travelled_m if res else None,
                           "duration_s": res.duration_s if res else None, "timeout": timeout,
                           "static_block": [round(self.x, 1), round(self.y, 1)] if timeout and static_block else None,
                           "wall_s": round(time.time() - t_wall0, 1), "rate": rate}
            rospy.sleep(1.0)                                  # last status messages
            self.write()

        def write(self):
            nav_sim.Sim.write(self)
            with open(self.out_path) as f:
                d = json.load(f)
            tg = self.t_goal or 0.0
            for q in d["log"]:
                q["t"] = round(q["t"] - tg, 2)
            d["summary"]["events"] = [(round(t - tg, 1), e) for t, e in self.events]
            d["monitors"], d["planner"] = self.mon, getattr(self, "planner", None)
            d["t_goal"] = tg
            wall = time.time() - t_wall0
            d["timing"] = {"rate": rate, "wall_s": round(wall, 1), "sim_s": round(rospy.get_time() - t_sim0, 1),
                           "t_origin": self.t0,
                           "clock": dict(clock_stats, max_gap_s=round(clock_stats["max_gap_s"], 3)),
                           "step": dict(self.steps, lost_s=round(self.steps["lost_s"], 2),
                                        max_dt_s=round(self.steps["max_dt_s"], 3))}
            with open(self.out_path, "w") as f:
                json.dump(d, f)

    s = CampaignSim()
    try:
        s.run()
    finally:
        stop_clock.set()


# ------------------------------------------------------------------------------------------------ checks
def windows(sc, kind, lead=0.0, lag=0.0):
    """[(t0, t1)] (relative to the goal) where the autonomy output must be zero for an event kind."""
    out = []
    for e in sc.get("events", []):
        if kind == "deadman" and e["type"] == "deadman":
            out.append((e["t"] + lead, e["t"] + e["dur"] - lag))
        elif kind == "deadman" and e["type"] == "takeover" and e.get("then") == "press":
            t1 = e["t"] + e["dur"]
            out.append((t1 + 0.5 + lead, t1 + 1.2 - lag))
        elif kind == "takeover" and e["type"] == "takeover":
            out.append((e["t"] + lead, e["t"] + e["dur"] - lag))
        elif kind == "stop" and e["type"] == "stop":
            out.append((e["t"] + lead, e["t"] + e["dur"] - lag))
        elif kind == "lost" and e["type"] == "loc" and e["status"] == "LOST":
            out.append((e["t"] + lead, e["t"] + e["dur"] - lag))
        elif kind == "degraded" and e["type"] == "loc" and e["status"] == "DEGRADED":
            out.append((e["t"] + lead, e["t"] + e["dur"] - lag))
    return [w for w in out if w[1] > w[0]]


# starvation thresholds (a run below them was starved of CPU: its result does not say anything about the stack)
STARVED_CTRL_LATE = 0.05       # controller cycles (move_base_flex, 10 Hz) late by > 50 %, fraction of its active cycles
STARVED_CTRL_LATE_20S = 0.12   # the same in the worst 20 s window (starvation comes in bursts: TEB oscillates in them)
STARVED_STEP_LOST = 0.01       # simulated time lost by late physics steps (> 0.1 s), fraction of the run
STARVED_CLOCK_JUMP_S = 0.5     # largest /clock jump (wall gap x rate), simulated seconds
STARVED_STACK_20S = 10         # the stack's own rate warnings in the worst 20 s window (simulated): move_base_flex
#                                "Calculation needs too much time" + costmap "Map update loop missed its desired rate"
#                                (none in any 0.5x run on a quiet PC; every run whose result changed with the load had >= 18)
STACK_LATE = re.compile(r"\[WARN\] \[[0-9.]+, ([0-9.]+)\]: (Calculation needs too much time|Map update loop missed)")


def stack_late(nav_log, t_origin=None):
    """The stack's own missed-rate warnings in a run's nav.log: [[simulated t, 'ctrl' | 'costmap'], ...] (None: no log)."""
    if not os.path.exists(nav_log):
        return None
    with open(nav_log, errors="replace") as f:
        return [[round(float(m.group(1)) - (t_origin or 0.0), 2), "ctrl" if m.group(2)[0] == "C" else "costmap"]
                for m in STACK_LATE.finditer(f.read())]


def timing(d):
    """CPU-starvation metrics of a run from its sim_summary.json (None for runs recorded before they existed)."""
    tm = d.get("timing")
    if not tm:
        return None
    st = d.get("monitors", {}).get("status", [])
    ctrl = np.array(sorted(d.get("monitors", {}).get("ctrl", [])), float)
    ratios = []
    if st:
        ts = np.array([q[0] for q in st], float)
        drive = np.array([q[1] in ("FOLLOWING", "DETOUR") for q in st], bool)
        for a in np.arange(max(ts[0], 0.0), ts[-1] - 10.0, 10.0):
            m = (ts >= a) & (ts < a + 10.0)
            if m.sum() >= 8 and drive[m].all():           # status (~1.7 Hz) all the window: driving
                ratios.append(float(np.sum((ctrl >= a) & (ctrl < a + 10.0))) / 100.0)
    sim_s = max(tm.get("sim_s") or 0.0, 1.0)
    gaps, tg = np.diff(ctrl), ctrl[1:]
    act = gaps < 2.0                                      # between cycles of one controller run (not idle periods)
    wins = [float(np.mean(gaps[m] > 0.15)) for m in (act & (tg >= a) & (tg < a + 20.0)
                                                     for a in np.arange(0.0, tg[-1] if len(tg) else 0.0, 10.0))
            if m.sum() >= 100]
    gaps = gaps[act]
    out = {"rate": tm.get("rate"), "wall_s": tm.get("wall_s"), "sim_s": tm.get("sim_s"),
           "ctrl_cycles": int(len(gaps)), "ctrl_late_frac": round(float(np.mean(gaps > 0.15)), 3) if len(gaps) else None,
           "ctrl_late_max20s": round(max(wins), 2) if wins else None,
           "drive_windows": len(ratios),
           "ctrl_ratio_median": round(float(np.median(ratios)), 2) if ratios else None,
           "ctrl_ratio_p10": round(float(np.percentile(ratios, 10)), 2) if ratios else None,
           "step_lost_frac": round(tm["step"]["lost_s"] / sim_s, 4),
           "clock_max_jump_s": round(tm["clock"]["max_gap_s"] * (tm.get("rate") or 1.0), 2),
           "status_hz": round(len(st) / sim_s, 2)}
    sl = tm.get("stack_late")
    if sl is not None:
        ts = np.array(sorted(q[0] for q in sl), float)
        out["stack_late"] = len(sl)
        out["stack_late_max20s"] = max((int(np.sum((ts >= a) & (ts < a + 20.0))) for a in ts), default=0)
    why = []
    if len(gaps) >= 100 and out["ctrl_late_frac"] > STARVED_CTRL_LATE:
        why.append("%.0f %% of the controller's cycles late" % (100 * out["ctrl_late_frac"]))
    elif wins and max(wins) > STARVED_CTRL_LATE_20S:
        why.append("%.0f %% of the controller's cycles late in 20 s" % (100 * max(wins)))
    if out["step_lost_frac"] > STARVED_STEP_LOST:
        why.append("simulator lost %.1f %% of the simulated time" % (100 * out["step_lost_frac"]))
    if out["clock_max_jump_s"] > STARVED_CLOCK_JUMP_S:
        why.append("/clock jumped %.1f s" % out["clock_max_jump_s"])
    if out.get("stack_late_max20s", 0) >= STARVED_STACK_20S:
        why.append("the stack missed its rates %d times in 20 s (controller cycles over their period, costmap updates "
                   "late)" % out["stack_late_max20s"])
    out["starved"] = "; ".join(why)
    return out


def check(sc, d):
    """Findings [(level, kind, text)] of one run (sc: scenario, d: sim_summary.json). Level FAIL / WARN, or INCONC
    (the run was starved of CPU: its other findings are listed but the run is neither a pass nor a failure)."""
    F = []
    s = d["summary"]
    res = s.get("result") or {}
    oc = OUTCOME.get(res.get("outcome", -1), "NONE")
    st = d.get("monitors", {}).get("status", [])
    before = [q for q in st if q[1] not in ("CANCELED",)]
    last = before[-1] if before else (st[-1] if st else None)
    code = None
    for q in reversed(st):
        if q[4]:
            code = q[4]
            break
    log = d.get("log", [])
    t = np.array([q["t"] for q in log]) if log else np.zeros(0)
    v = np.array([q["v"] for q in log]) if log else np.zeros(0)
    w = np.array([q["w"] for q in log]) if log else np.zeros(0)
    # actionlib: 3 SUCCEEDED, 2 PREEMPTED, 4 ABORTED (also a default result when the server's execute callback raised:
    # outcome 0 then means nothing), 5 REJECTED, 9 LOST
    gs = res.get("goal_state")
    if gs is not None and oc == "SUCCEEDED" and gs != 3:
        F.append(("FAIL", "server_abort", "the action ended in state %s (%s) with an empty result: the route manager's "
                  "execute callback raised (traceback in nav.log); mission status was %s" % (
                      gs, res.get("goal_status_text"), last[1] if last else "?")))
        oc = "ABORTED"
    elif oc == "SUCCEEDED" and last and last[1] not in ("SUCCEEDED",):
        F.append(("FAIL", "result_mismatch", "action result SUCCEEDED but the mission status was %s" % last[1]))
    if res.get("timeout"):
        why = "%s%s" % (last[1] if last else "?", " (no alternative: %s)" % last[5] if last and last[5] else "")
        lvl = "WARN" if last and last[1] == "BLOCKED" and last[5] else "FAIL"
        at = res.get("static_block")
        F.append((lvl, "timeout", "%s; last state %s" % (
            "static block at (%.1f, %.1f): no person or barrier near" % tuple(at) if at else
            "not finished within the budget %.0f s" % sc["budget_s"], why)))
    if oc in ("FAILED", "REFUSED") and not code:
        F.append(("FAIL", "no_reason", "%s without a code: %s" % (oc, res.get("message"))))
    if oc == "FAILED" and not sc.get("permanent_obstacle_s") and not res.get("timeout"):
        F.append(("WARN", "unexpected_fail", "FAILED (%s) without a permanent obstacle on the route: %s" % (
            code, res.get("message"))))
    if sc.get("expect") == "REFUSED" and oc != "REFUSED":
        F.append(("FAIL", "expect", "expected REFUSED (route needs inferred edges), got %s" % oc))
    if oc == "NONE" and not res.get("timeout"):
        F.append(("FAIL", "no_result", "no action result"))
    # stuck: robot still while the mission drives
    if st and len(t):
        act = np.zeros(len(t), bool)
        k = 0
        cur = None
        for i, ti in enumerate(t):
            while k < len(st) and st[k][0] <= ti:
                cur = st[k]
                k += 1
            act[i] = cur is not None and cur[1] in ACTIVE
        still = act & (np.abs(v) < 0.03)
        run = best = 0.0
        t_best = None
        for i in range(1, len(t)):
            run = run + (t[i] - t[i - 1]) if still[i] else 0.0
            if run > best:
                best, t_best = run, t[i]
        if best > 45.0:
            F.append(("FAIL", "stuck", "robot still for %.0f s while the mission was driving (until t=%.0f s)" % (
                best, t_best)))
    # oscillation: state cycling without progress; pivoting back and forth
    if st:
        tr = [(q[0], q[1], q[2] or 0.0) for i, q in enumerate(st) if i == 0 or q[1] != st[i - 1][1]]
        tr = [q for q in tr if q[1] in ("FOLLOWING", "DETOUR", "BLOCKED")]
        for i in range(len(tr)):
            j = i
            while j + 1 < len(tr) and tr[j + 1][0] - tr[i][0] <= 60.0:
                j += 1
            if j - i >= 12 and abs(tr[j][2] - tr[i][2]) < 1.0:
                F.append(("FAIL", "oscillation", "%d FOLLOWING/DETOUR/BLOCKED transitions in 60 s at t=%.0f s with "
                          "%.1f m of progress" % (j - i, tr[i][0], tr[j][2] - tr[i][2])))
                break
    if len(t) > 20:
        X = np.array([[q["x"], q["y"]] for q in log])
        sg = np.sign(np.where(np.abs(w) > 0.1, w, 0.0))
        for i0 in range(0, len(t), 50):
            m = (t >= t[i0]) & (t < t[i0] + 20.0)
            idx = np.nonzero(m)[0]
            if len(idx) < 10:
                continue
            nz = sg[idx][sg[idx] != 0]
            flips = int(np.sum(nz[1:] != nz[:-1])) if len(nz) > 1 else 0
            disp = float(np.hypot(*(X[idx[-1]] - X[idx[0]])))
            if flips >= 6 and disp < 0.5:
                F.append(("FAIL", "oscillation", "pivoting back and forth: %d turn reversals in 20 s at t=%.0f s, "
                          "%.2f m displacement" % (flips, t[i0], disp)))
                break
    # collisions
    if len(t):
        ds = np.array([q["d_static"] for q in log])
        dd = np.array([q["d_dyn"] for q in log])
        op = np.zeros(len(t), bool)
        for a, b in windows(sc, "takeover", 0.0, -1.0):
            op |= (t >= a) & (t <= b)
        cs = (ds <= 0.0) & (np.abs(v) > 0.05) & ~op
        if cs.any():
            F.append(("FAIL", "collision", "robot moving into a static map obstacle at %d samples (first t=%.1f s, "
                      "v=%.2f)" % (int(cs.sum()), t[cs][0], v[cs][0])))
        cd = (dd <= 0.0) & (np.abs(v) > 0.05)
        if cd.any():
            F.append(("WARN", "contact", "contact with a person / barrier while moving at %d samples (first t=%.1f s, "
                      "v=%.2f m/s)" % (int(cd.sum()), t[cd][0], v[cd][0])))
    # autonomy output where it must be zero (gate output on /cmd_vel; grace for the 20 Hz gate / 10 Hz status)
    auto = np.array(d.get("monitors", {}).get("auto", []) or np.zeros((0, 3)), float).reshape(-1, 3)
    for kind, lead in (("deadman", 0.6), ("stop", 0.5), ("lost", 0.6), ("takeover", 0.6)):
        for a, b in windows(sc, kind, lead, 0.0):
            m = (auto[:, 0] >= a) & (auto[:, 0] <= b) if len(auto) else np.zeros(0, bool)
            if m.any() and np.max(np.abs(auto[m, 1:])) > 1e-3:
                F.append(("FAIL", "output", "autonomy /cmd_vel up to %.2f m/s, %.2f rad/s while %s (%.1f-%.1f s)" % (
                    np.max(np.abs(auto[m, 1])), np.max(np.abs(auto[m, 2])), kind, a, b)))
    vmax = float(d["summary"].get("v_limit") or 0.5)
    if len(v) and v.max() > vmax + 0.05:
        F.append(("FAIL", "speed", "robot speed %.2f m/s > %.2f" % (v.max(), vmax)))
    for a, b in windows(sc, "degraded", 1.5, 0.0):
        m = (t >= a) & (t <= b)
        if m.any() and v[m].max() > 0.25 + 0.05:
            F.append(("FAIL", "speed", "%.2f m/s while DEGRADED (%.0f-%.0f s)" % (v[m].max(), a, b)))
    tm = timing(d)
    if tm and tm["starved"]:
        F.insert(0, ("INCONC", "starved", "starved of CPU (%s): not a valid result; re-run on a quieter PC or at a "
                     "lower --rate" % tm["starved"]))
    return oc, code, F


# ------------------------------------------------------------------------------------------------ orchestration
class Procs(object):
    """Processes of one run, each in its own process group; stopped by their own PGIDs (never a broad pkill)."""

    def __init__(self, env, out):
        self.env, self.out, self.ps = env, out, []

    def start(self, name, cmd):
        f = open(os.path.join(self.out, name + ".log"), "w")
        p = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, env=self.env, start_new_session=True)
        self.ps.append((name, p, f))
        return p

    def stop(self):
        # roslaunch puts every node in its own process group and needs ~17 s to SIGINT / SIGTERM / SIGKILL them
        for sig, wait in ((signal.SIGINT, 25.0), (signal.SIGTERM, 4.0), (signal.SIGKILL, 2.0)):
            alive = [(n, p) for n, p, _ in self.ps if p.poll() is None]
            if not alive:
                break
            for n, p in reversed(alive):
                try:
                    os.killpg(p.pid, sig)
                except OSError:
                    pass
            t0 = time.time()
            while time.time() - t0 < wait and any(p.poll() is None for _, p in alive):
                time.sleep(0.2)
        for _, _, f in self.ps:
            f.close()
        # leftovers of this run only: nodes whose command line carries this run's log folder (never a broad pkill)
        tag = "__log:=" + os.path.join(self.out, "ros_log")
        for sig in (signal.SIGINT, signal.SIGKILL):
            left = []
            for line in subprocess.run(["ps", "-eo", "pid=,args="], stdout=subprocess.PIPE,
                                       universal_newlines=True).stdout.splitlines():
                pid, _, args = line.strip().partition(" ")
                if tag in args and int(pid) != os.getpid():
                    left.append(int(pid))
            for pid in left:
                try:
                    os.kill(pid, sig)
                except OSError:
                    pass
            if not left:
                break
            time.sleep(3.0)


def ros_env(port, out):
    env = dict(os.environ)
    env.update(ROS_MASTER_URI="http://localhost:%d" % port, ROS_LOG_DIR=os.path.join(out, "ros_log"),
               OMP_NUM_THREADS="1", PYTHONUNBUFFERED="1")
    return env


def master_up(env):
    return subprocess.call(["rosparam", "list"], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) == 0


def blackbox_topics():
    """The black box's light topic list (defined once, in nav_blackbox/launch/blackbox.launch)."""
    import xml.etree.ElementTree as ET
    r = ET.parse(os.path.join(REPO, "nav_blackbox", "launch", "blackbox.launch")).getroot()
    return [a.get("default") for a in r.findall("arg") if a.get("name") == "light_topics"][0].split()


def start_blackbox(P, env, out):
    """nav_blackbox's node + light recorder inside the simulated stack (no Ouster packets): incidents of the run in
    <out>/blackbox/incidents (the same artefacts as on the robot)."""
    bb = os.path.join(REPO, "nav_blackbox")
    topics = blackbox_topics()
    subprocess.check_call(["rosparam", "load", os.path.join(bb, "config", "blackbox.yaml"), "/blackbox"], env=env)
    for k, v in (("root", os.path.join(out, "blackbox")), ("heavy_topics", '""'), ("light_topics", " ".join(topics)),
                 ("gui_api_log", os.path.join(out, "nav_gui_api.jsonl")), ("ouster_metadata_search", '""')):
        subprocess.check_call(["rosparam", "set", "/blackbox/" + k, v], env=env)
    e = dict(env, PYTHONPATH=os.pathsep.join([os.path.join(bb, "src"), os.path.join(REPO, "nav_gui", "src"),
                                              env.get("PYTHONPATH", "")]))
    P.env, saved = e, P.env
    P.start("blackbox", [sys.executable, os.path.join(bb, "nodes", "blackbox_node"), "__name:=blackbox"])
    P.start("blackbox_light_rec", [os.path.join(bb, "scripts", "record_light.sh"), os.path.join(out, "blackbox"), "300"]
            + topics)
    P.env = saved


def run_one(sc_path, out, port=11501, rate=0.5, map_root=MAP_ROOT, nav_args="", blackbox=False, planner=""):
    """One scenario in the closed loop; returns the sim summary dict (or None). planner: grid | air | graph, "" the stack's."""
    nav_args += " planner:=%s" % planner if planner else ""
    out = os.path.abspath(out)
    os.makedirs(out, exist_ok=True)
    with open(sc_path) as f:
        sc = json.load(f)
    env = ros_env(port, out)
    if master_up(env):
        raise RuntimeError("a ROS master already answers on port %d" % port)
    P = Procs(env, out)
    summ = os.path.join(out, "sim_summary.json")
    if os.path.exists(summ):
        os.remove(summ)
    try:
        P.start("roscore", ["roscore", "-p", str(port)])
        t0 = time.time()
        while not master_up(env):
            if time.time() - t0 > 30:
                raise RuntimeError("roscore on %d did not come up" % port)
            time.sleep(0.5)
        subprocess.check_call(["rosparam", "set", "/use_sim_time", "true"], env=env)
        subprocess.check_call(["rosparam", "load", os.path.join(HERE, "sim_twist_mux_robot.yaml"), "/twist_mux"], env=env)
        P.start("twist_mux", ["rosrun", "twist_mux", "twist_mux", "__name:=twist_mux",
                              "cmd_vel_out:=/husky_velocity_controller/cmd_vel"])
        P.start("nav", ["roslaunch", "nav_bringup", "nav.launch", "live_layer:=false", "map_root:=%s" % map_root,
                        "map_version:=%s" % sc["map_version"], "armed:=true", "deadman_axis:=2", "deadman_fast_axis:=5"] + nav_args.split())
        P.start("rosbag_record", ["rosbag", "record", "-O", os.path.join(out, "sim.bag"), "__name:=sim_rec"] + BAG_TOPICS)
        if blackbox:
            start_blackbox(P, env, out)
        sim = P.start("nav_sim", [sys.executable, os.path.abspath(__file__), "sim", "_scenario:=%s" % os.path.abspath(sc_path),
                                  "_out:=%s" % summ, "_map_root:=%s" % map_root, "_version:=%s" % sc["map_version"],
                                  "_rate:=%s" % rate, "_interactive:=true", "_air:=%s" % ("true" if planner == "air" else "false")])
        wall_max = float(sc.get("budget_s", 900)) / max(rate, 0.1) * 2.0 + 180.0
        t0 = time.time()
        while sim.poll() is None and time.time() - t0 < wall_max:
            time.sleep(1.0)
        if sim.poll() is None:
            with open(os.path.join(out, "campaign_note.txt"), "a") as f:
                f.write("simulator still running after %.0f s wall: stopped\n" % wall_max)
    finally:
        P.stop()
    if not os.path.exists(summ):
        return None
    with open(summ) as f:
        return json.load(f)


def evaluate(sc, d, out):
    if d is not None and d.get("timing") is not None and "stack_late" not in d["timing"]:
        sl = stack_late(os.path.join(out, "nav.log"), d["timing"].get("t_origin"))
        if sl is not None:                                   # kept in sim_summary.json (nav.log of a clean run is deleted)
            d["timing"]["stack_late"] = sl
            with open(os.path.join(out, "sim_summary.json"), "w") as f:
                json.dump(d, f)
    oc, code, F = check(sc, d) if d is not None else ("NONE", None, [("FAIL", "crash", "no sim_summary.json")])
    s = (d or {}).get("summary", {})
    res = s.get("result") or {}
    r = {"seed": sc["seed"], "name": sc["name"], "map_version": sc["map_version"], "outcome": oc, "code": code,
         "message": res.get("message"), "duration_s": res.get("duration_s"), "wall_s": res.get("wall_s"),
         "planner": (d or {}).get("planner"), "route_m": sc["planned"]["length_m"], "path_m": s.get("path_m"), "budget_s": sc["budget_s"],
         "people": len(sc.get("people", [])), "walls": len(sc.get("walls", [])),
         "events": [e["type"] + ("/" + e["status"] if e.get("status") else "") for e in sc.get("events", [])],
         "final_yaw": sc.get("final_yaw_deg") is not None, "allow_inferred": sc.get("allow_inferred"),
         "min_clear_static_m": s.get("min_clearance_static_m"), "min_clear_dynamic_m": s.get("min_clearance_dynamic_m"),
         "v_max": s.get("v_max"), "detours": sum("detour of" in e for _, e in s.get("events", [])),
         "reroutes": sum("re-routed" in e for _, e in s.get("events", [])),
         "findings": [{"level": a, "kind": b, "text": c} for a, b, c in F],
         "inconc": any(a == "INCONC" for a, _, _ in F), "timing": timing(d) if d is not None else None, "dir": out}
    r["fail"] = any(a == "FAIL" for a, _, _ in F) and not r["inconc"]
    with open(os.path.join(out, "result.json"), "w") as f:
        json.dump(r, f, indent=1)
    return r


def report(out):
    rows = []
    for name in sorted(os.listdir(out)):
        p = os.path.join(out, name, "result.json")
        if os.path.exists(p):
            with open(p) as f:
                rows.append(json.load(f))
    agg = {"runs": len(rows), "failing": [r["seed"] for r in rows if r["fail"]],
           "inconc": [r["seed"] for r in rows if r.get("inconc")],
           "warn": [r["seed"] for r in rows if not r["fail"] and not r.get("inconc") and r["findings"]],
           "outcomes": {k: sum(r["outcome"] == k for r in rows) for k in sorted(set(r["outcome"] for r in rows))},
           "sim_s": round(sum(r["duration_s"] or 0 for r in rows), 0), "wall_s": round(sum(r["wall_s"] or 0 for r in rows), 0),
           "route_m": round(sum(r["route_m"] for r in rows), 0), "path_m": round(sum(r["path_m"] or 0 for r in rows), 0)}
    kinds = {}
    for r in rows:
        for f in r["findings"]:
            kinds[f["kind"]] = kinds.get(f["kind"], 0) + 1
    agg["finding_kinds"] = kinds
    with open(os.path.join(out, "summary.json"), "w") as f:
        json.dump({"summary": agg, "runs": rows}, f, indent=1)
    me = os.path.relpath(os.path.abspath(__file__), os.getcwd())
    with open(os.path.join(out, "summary.md"), "w") as f:
        f.write("# Simulation campaign %s (planner %s)\n\n" % (os.path.basename(os.path.abspath(out)), ", ".join(
            sorted({str(r.get("planner")) for r in rows}))))
        f.write("%d runs, outcomes %s; %d failing, %d with warnings, %d INCONC (starved of CPU: not valid); %.0f m of "
                "routes, %.0f m driven; %.0f s simulated in %.0f s wall\n\nFindings: %s\n\n" % (
                    agg["runs"], agg["outcomes"], len(agg["failing"]), len(agg["warn"]), len(agg["inconc"]),
                    agg["route_m"], agg["path_m"], agg["sim_s"], agg["wall_s"], kinds))
        f.write("| seed | map | route m | people / walls | events | outcome | code | sim s | detours / re-routes | "
                "min clear static / dyn | findings |\n|---|---|---|---|---|---|---|---|---|---|---|\n")
        for r in rows:
            f.write("| %d | %s | %.0f | %d / %d | %s | %s | %s | %s | %d / %d | %s / %s | %s |\n" % (
                r["seed"], r["map_version"], r["route_m"], r["people"], r["walls"], ",".join(r["events"]) or "-",
                r["outcome"], r["code"] or "-", "%.0f" % r["duration_s"] if r["duration_s"] else "-", r["detours"],
                r["reroutes"], r["min_clear_static_m"], r["min_clear_dynamic_m"],
                "; ".join("%s %s: %s" % (q["level"], q["kind"], q["text"]) for q in r["findings"]) or "-"))
        if agg["failing"] or agg["warn"] or agg["inconc"]:
            f.write("\n## Reproduce\n\n")
            for r in rows:
                if r["findings"]:
                    f.write("- seed %d: `%s one %s/scenario.json <out> --rate %g`\n" % (
                        r["seed"], me, r["dir"], (r.get("timing") or {}).get("rate") or 0.5))
    return agg


def campaign(a):
    out = os.path.abspath(a.out)
    os.makedirs(out, exist_ok=True)
    md = MapData(a.map_root, a.map_version)
    seed, k = a.seed0, 0
    while k < a.n:
        if a.deadline and time.time() > a.deadline:
            print("deadline reached: %d of %d runs started" % (k, a.n), flush=True)
            break
        sc = generate(seed, md)
        seed += 1
        if a.max_budget_s and sc["budget_s"] > a.max_budget_s:      # too long for this campaign: the next seed
            continue
        k += 1
        d = os.path.join(out, sc["name"])
        if a.resume and os.path.exists(os.path.join(d, "result.json")):
            continue
        if os.path.isdir(d):
            shutil.rmtree(d)
        os.makedirs(d)
        scp = os.path.join(d, "scenario.json")
        with open(scp, "w") as f:
            json.dump(sc, f, indent=1)
        t0 = time.time()
        try:
            res = run_one(scp, d, a.port, a.rate, a.map_root, a.nav_args, a.blackbox, a.planner)
        except RuntimeError as e:
            print("seed %d: %s" % (sc["seed"], e), flush=True)
            return 2
        r = evaluate(sc, res, d)
        if not r["findings"] and not a.keep_all:
            for x in ("sim.bag", "ros_log", "nav.log", "rosbag_record.log", "roscore.log", "twist_mux.log", "blackbox"):
                p = os.path.join(d, x)
                if os.path.isdir(p):
                    shutil.rmtree(p, ignore_errors=True)
                elif os.path.exists(p):
                    os.remove(p)
        print("seed %d: %s %s route %.0f m, %.0f s wall; %s" % (sc["seed"], r["outcome"], r["code"] or "", r["route_m"],
                                                               time.time() - t0, "; ".join(
                                                                   "%s %s" % (q["kind"], q["text"]) for q in
                                                                   r["findings"]) or "ok"), flush=True)
        report(out)
    agg = report(out)
    print(json.dumps(agg))
    return 1 if agg["failing"] else 75 if agg["inconc"] else 0


def parse_deadline(s):
    if ":" not in s:
        return float(s)
    h, m = map(int, s.split(":"))
    now = time.localtime()
    t = time.mktime((now.tm_year, now.tm_mon, now.tm_mday, h, m, 0, 0, 0, -1))
    return t + 86400 if t < time.time() else t


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if argv and argv[0] == "sim":
        return sim_node()
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sp = ap.add_subparsers(dest="cmd")
    c = sp.add_parser("campaign")
    c.add_argument("out")
    c.add_argument("--n", type=int, default=30)
    c.add_argument("--seed0", type=int, default=0)
    c.add_argument("--map-root", default=MAP_ROOT)
    c.add_argument("--map-version", default="LATEST")
    c.add_argument("--rate", type=float, default=0.5)
    c.add_argument("--port", type=int, default=11501)
    c.add_argument("--nav-args", default="")
    c.add_argument("--planner", default="", choices=("", "grid", "air", "graph"), help="default: the stack's (route_manager.yaml)")
    c.add_argument("--resume", action="store_true")
    c.add_argument("--keep-all", action="store_true")
    c.add_argument("--blackbox", action="store_true", help="run nav_blackbox in the stack (incidents in <run>/blackbox)")
    c.add_argument("--deadline", type=parse_deadline, help="HH:MM (next occurrence) or epoch s: start no run after it")
    c.add_argument("--max-budget-s", type=float, help="skip seeds whose time budget (simulated s) exceeds it")
    o = sp.add_parser("one")
    o.add_argument("scenario")
    o.add_argument("out")
    o.add_argument("--map-root", default=MAP_ROOT)
    o.add_argument("--rate", type=float, default=0.5)
    o.add_argument("--port", type=int, default=11501)
    o.add_argument("--nav-args", default="")
    o.add_argument("--planner", default="", choices=("", "grid", "air", "graph"))
    o.add_argument("--blackbox", action="store_true")
    g = sp.add_parser("gen")
    g.add_argument("seed", type=int)
    g.add_argument("--map-root", default=MAP_ROOT)
    g.add_argument("--map-version", default="LATEST")
    r = sp.add_parser("report")
    r.add_argument("out")
    rc = sp.add_parser("recheck", help="re-evaluate every run of a campaign from its saved files (after changing checks)")
    rc.add_argument("out")
    a = ap.parse_args(argv)
    if a.cmd == "campaign":
        return campaign(a)
    if a.cmd == "one":
        with open(a.scenario) as f:
            sc = json.load(f)
        os.makedirs(a.out, exist_ok=True)
        scp = os.path.join(os.path.abspath(a.out), "scenario.json")
        if os.path.abspath(a.scenario) != scp:
            shutil.copy(a.scenario, scp)
        res = run_one(scp, a.out, a.port, a.rate, a.map_root, a.nav_args, a.blackbox, a.planner)
        r = evaluate(sc, res, os.path.abspath(a.out))
        print(json.dumps(r, indent=1))
        return 1 if r["fail"] else 75 if r["inconc"] else 0
    if a.cmd == "gen":
        print(json.dumps(generate(a.seed, MapData(a.map_root, a.map_version)), indent=1))
        return 0
    if a.cmd == "report":
        print(json.dumps(report(a.out)))
        return 0
    if a.cmd == "recheck":
        for name in sorted(os.listdir(a.out)):
            d = os.path.join(os.path.abspath(a.out), name)
            if os.path.exists(os.path.join(d, "result.json")):
                sc = json.load(open(os.path.join(d, "scenario.json")))
                sp_ = os.path.join(d, "sim_summary.json")
                evaluate(sc, json.load(open(sp_)) if os.path.exists(sp_) else None, d)
        print(json.dumps(report(a.out)))
        return 0
    ap.print_help()
    return 2


if __name__ == "__main__":
    sys.exit(main())
