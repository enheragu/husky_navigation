#!/usr/bin/env python3
"""Randomized property tests of the ROS-free route manager core (mission.py + route_core.py + cmd_gate.py), Python 3.8+.

One seed = one synthetic campus graph (4 x 3 blocks of ~30 m, random widths, inferred edges, a dead-end spur) and the
navigation grid of its paths, planned on the grid or on the graph (--planner; the same seed has the same world, start
and request with both; from generator v3 the paths are paved bands of their width between walls: a static c-space for
the route shaping and the narrow-passage mode, walls in the live layer and for the robot; from v4 the narrow places
the autonomy keeps out of, min_free_width_m, which the operator crosses with the joystick)), one random route request
(via points / drawn line / edge sequence, multi-stop, inferred allowed or not, optional final heading) and a random
event stream played against the REAL Mission and CmdGate through a copy of route_manager_node's glue (obs dict,
command execution, STOP / pause / resume / cancel), with stand-ins for what the ROS graph provides: a kinematic
skid-steer robot, a path-following controller (move_base_flex + TEB: pure pursuit, stops in front of truth obstacles,
fails after a patience, random failures), a live layer (24 m window in a rotated "odom" frame rasterised from the
truth obstacles), twist_mux (joystick > autonomy, e_stop lock) and an operator (dead-man L2 on axis 2, takeovers, GUI
STOP / pause / resume / cancel / new goal).

Events: people / boxes / walls across the corridor appearing ahead of the robot and vanishing (or staying), crossing
people, dead-man release / press, controller silent, takeovers (the operator drives the robot, maybe off the route),
STOP latch / release, GUI pause / resume / cancel / new goal, localization DEGRADED / LOST / OUT_OF_MAP / stale, pose
missing, live layer stale, e_stop, random controller failures. After the event horizon a calm phase: the operator
clears every wait (STOP released, resume, dead-man held), transient obstacles go away, permanent walls stay.

Invariants checked at every step (violation kinds):
  livelock        no progress (>= 0.5 m), no re-route, no new route and no explicit operator wait for longer than
                  stuck_s + blocked_wait_s + margin while FOLLOWING / DETOUR / BLOCKED (a blockage must resolve: detour,
                  re-route, wait-with-card or fail)
  oscillation     more than OSC_MAX FOLLOWING / DETOUR / BLOCKED transitions inside one no-progress episode without any
                  change of the scene or of the inputs in between
  reason          every waiting state carries its explicit reason (PAUSED paused_by, HELD hold, BLOCKED reroute_in_s or
                  no_alternative, terminal code); WAIT_LOCALIZATION / STOPPED_LOCALIZATION not longer than
                  resume_ok_s + margin while localization, pose, gate and joystick are all fine; message never empty
  motion          gate output zero while the dead-man is released / STOP latched / localization not OK|DEGRADED or
                  stale / joystick in use / e_stop; controller idle whenever the mission is not ACTIVE; autonomy speed
                  <= max_speed, <= degraded_speed while DEGRADED
  reroutes        re-route counter and closed zones <= max_reroutes
  ground          (grid) every route stays on cells its request may use and off the closed zones, but for the approach of a
                  robot that stands off them; every detour on cells the robot may use at all
  progress        progress never goes back more than rejoin_back_m (+ tolerance) between ticks unless a new route was
                  issued (re-route / rejoin connector) or the operator drove the robot
  waypoint        a fold of the route (a waypoint it turns back at) is passed only after the robot was within
                  goal_stuck_tol_m (+ 0.5 m) of it, unless the operator drove the robot
  stuck           "no progress" is reported only when the progress on the current route really grew less than
                  stuck_min_progress_m (+ 1 m) in the last stuck_s
  reroute         (graph) no re-route of an edge already closed in the same mission (a wasted re-route); no "no
                  alternative" because the blocked point lies on a route segment without a graph edge (approach /
                  connector); no re-route longer than max(reroute_max_factor x the remaining length, the remaining +
                  reroute_max_extra_m) unless the operator accepted it (the operator stand-in accepts a waiting long
                  re-route after 1-20 s with p 0.7, always in the calm phase; its own random stream)
  rejoin          a route resumed from a wait (pause, takeover, gate hold, localization) during which the robot moved
                  > 1 m, with the robot more than rejoin_max_offset_m + 1 m from the route point at its progress (after
                  the tick: the rejoin's own choice), is resent only through a connector (mission._rejoin)
  goal            SUCCEEDED only with the robot within goal_tolerance_m (+ 0.5 m) of the route's end (stopped short,
                  code goal_reached_near: goal_stuck_tol_m + 0.5 m)
  terminate       in the calm phase the mission ends (terminal state) or waits for the operator with an explicit reason
                  (BLOCKED no_alternative, PAUSED offroute) within a time bound
  feedback        feedback() is JSON-serializable (the node's ~status publisher) without NaN / inf
  done            exactly one "done" command, only with a terminal state; nothing after it

  python nav_bringup/test/mission_fuzz.py --seeds 0:2000 --jobs 8 [--out report.json]   # campaign
  python nav_bringup/test/mission_fuzz.py --seed 123 -v [--version 2]                   # one seed with its trace
  python nav_bringup/test/mission_fuzz.py --seeds 0:200 --set reroute_max_factor=1.2 --set reroute_max_extra_m=10
                                                                       # exercise the long re-route confirmation
  NAV_BRINGUP_SRC=<copy>/nav_bringup/src python ...                                     # against another copy
Failing seeds: add them to mission_fuzz_regressions.json (test_mission_properties.py runs every one of them).
"""
import argparse
import json
import math
import os
import sys
import time

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")                # one thread per worker (numpy would oversubscribe the CPU)
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim_scan  # noqa: E402,F401  (sys.path for the repo's packages)
import grid_world  # noqa: E402
if os.environ.get("NAV_BRINGUP_SRC"):            # test another copy of the core (e.g. a scratch revert of a fix)
    sys.path.insert(0, os.environ["NAV_BRINGUP_SRC"])

from nav_bringup import cmd_gate as CG  # noqa: E402
from nav_bringup import mission as M  # noqa: E402
from nav_bringup import path_shape as PS  # noqa: E402
from nav_bringup import route_core as RC  # noqa: E402
from umh_map_builder.elevation import GridSpec  # noqa: E402

FUZZ_VERSION = 4            # bump when the generator changes: regression seeds are tied to a version (2, 3 kept)
DT = 0.1                    # simulation step (gate, controller, robot); the mission ticks every 2nd step (5 Hz)
GEOREF = {"lat0_deg": 38.2765, "lon0_deg": -0.6880, "alt0_m": 100.0}
HL, HW = 0.495, 0.335       # robot half length / width
OSC_MAX = 8
CONFIG = os.path.join(HERE, "..", "config")


def load_config():
    """route_manager.yaml (mission / route / routing sections) and cmd_gate.yaml: the robot's configuration."""
    import yaml
    with open(os.path.join(CONFIG, "route_manager.yaml")) as f:
        rm = yaml.safe_load(f) or {}
    with open(os.path.join(CONFIG, "cmd_gate.yaml")) as f:
        gate = yaml.safe_load(f) or {}
    gate = {k: v for k, v in gate.items() if k in CG.GATE_DEFAULTS}
    return rm.get("mission") or {}, rm.get("route") or {}, rm.get("routing") or {}, gate


# ------------------------------------------------------------------------------------------------ world
def polyline(pts, step=0.5):
    out = []
    for a, b in zip(pts[:-1], pts[1:]):
        a, b = np.asarray(a, float), np.asarray(b, float)
        n = max(2, int(np.ceil(np.hypot(*(b - a)) / step)) + 1)
        seg = a + np.linspace(0, 1, n)[:, None] * (b - a)
        out.append(seg if not out else seg[1:])
    P = np.vstack(out)
    return np.c_[P, np.zeros(len(P))]


def campus_graph(rng):
    """4 x 3 nodes ~30 m apart (jittered), neighbour edges (some bent), random p10 widths, ~15 % inferred, plus a
    dead-end spur. Map frame = this graph's frame."""
    nx_, ny_, sp = 4, 3, 30.0
    N = {}
    for j in range(ny_):
        for i in range(nx_):
            N[j * nx_ + i] = (i * sp + rng.uniform(-3, 3), j * sp + rng.uniform(-3, 3))
    N[99] = (N[0][0] - 25.0, N[0][1] + rng.uniform(-5, 5))         # spur (dead end)
    pairs = []
    for j in range(ny_):
        for i in range(nx_):
            k = j * nx_ + i
            if i + 1 < nx_:
                pairs.append((k, k + 1))
            if j + 1 < ny_:
                pairs.append((k, k + nx_))
    pairs.append((99, 0))
    nodes = [{"id": k, "x": float(v[0]), "y": float(v[1]), "z": 0.0, "degree": 2, "kind": "node"} for k, v in N.items()]
    edges = []
    for eid, (u, v) in enumerate(pairs):
        a, b = np.array(N[u]), np.array(N[v])
        pts = [a, b]
        if rng.random() < 0.4:                                     # a bend in the middle
            d = b - a
            nrm = np.array([-d[1], d[0]]) / max(np.hypot(*d), 1e-9)
            pts = [a, (a + b) / 2 + nrm * rng.uniform(-5, 5), b]
        P = polyline(pts)
        L = float(np.sum(np.hypot(*np.diff(P[:, :2], axis=0).T)))
        drv = not (rng.random() < 0.15 and u != 99)
        w = float(rng.uniform(0.9, 1.4)) if rng.random() < 0.12 else float(rng.uniform(1.4, 5.0))
        edges.append({"id": eid, "u": u, "v": v, "points": P, "length_m": L, "width_min_m": max(w - 0.4, 0.5),
                      "width_p10_m": w, "slope_p95_deg": float(rng.uniform(0, 6)), "driven": drv, "inferred": not drv,
                      "conflict_frac": 0.0, "indoor_frac": 0.0, "surface": "paved", "sessions": 1 if drv else 0})
    return {"nodes": nodes, "edges": edges, "georef": GEOREF, "version": "vFUZZ"}


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Obstacle(object):
    """kind 'disc' (person; may move along v), 'box' (rectangle), 'wall' (thick segment). t1 None = permanent."""

    def __init__(self, kind, c, t0, t1, r=0.3, half=(0.3, 0.3), yaw=0.0, p0=None, p1=None, vel=(0.0, 0.0)):
        self.kind, self.c, self.t0, self.t1 = kind, np.asarray(c, float), t0, t1
        self.r, self.half, self.yaw = r, half, yaw
        self.p0 = None if p0 is None else np.asarray(p0, float)
        self.p1 = None if p1 is None else np.asarray(p1, float)
        self.vel = np.asarray(vel, float)

    def alive(self, t):
        return self.t0 <= t and (self.t1 is None or t < self.t1)

    def dist(self, P, t):
        """Distance of points (N, 2) to the obstacle (<= 0: inside)."""
        if self.kind == "disc":
            c = self.c + self.vel * (t - self.t0)
            return np.hypot(P[:, 0] - c[0], P[:, 1] - c[1]) - self.r
        if self.kind == "box":
            q = P - self.c
            cs, sn = math.cos(self.yaw), math.sin(self.yaw)
            u, v = cs * q[:, 0] + sn * q[:, 1], -sn * q[:, 0] + cs * q[:, 1]
            du, dv = np.abs(u) - self.half[0], np.abs(v) - self.half[1]
            return np.hypot(np.maximum(du, 0), np.maximum(dv, 0)) + np.minimum(np.maximum(du, dv), 0)
        d = self.p1 - self.p0                                       # wall: segment, half thickness r
        tt = np.clip(((P - self.p0) @ d) / max(d @ d, 1e-9), 0, 1)
        X = self.p0 + tt[:, None] * d
        return np.hypot(*(P - X).T) - self.r

    def describe(self):
        if self.kind == "wall":
            return "wall %s-%s" % (np.round(self.p0, 1).tolist(), np.round(self.p1, 1).tolist())
        return "%s at %s%s" % (self.kind, np.round(self.c, 1).tolist(), " moving" if np.any(self.vel) else "")


_FU, _FV = [a.ravel() for a in np.meshgrid(np.linspace(-1, 1, 7), np.linspace(-1, 1, 5))]


def footprint_points(x, y, yaw, grow=0.0):
    u, v = _FU * (HL + grow), _FV * (HW + grow)
    c, s = math.cos(yaw), math.sin(yaw)
    return np.c_[x + c * u - s * v, y + s * u + c * v]


# ------------------------------------------------------------------------------------------------ stand-ins
class Controller(object):
    """move_base_flex exe_path + TEB stand-in: pure pursuit along the sent path, turn in place when the heading error
    is large, stops in front of truth obstacles and fails after `patience` s (BLOCKED_PATH 109), succeeds within
    dist_tol of the path end ("align" goals: within 0.12 rad of the final heading), random failures."""

    def __init__(self, rng, fail_rate, clear=0.0, clear_narrow=None):
        self.rng, self.fail_rate, self.clear = rng, fail_rate, clear     # clear: TEB min_obstacle_dist stand-in
        self.clear_narrow = clear if clear_narrow is None else clear_narrow   # TebNarrow ("narrow" goals)
        self.state, self.P, self.tag, self.k = "idle", None, None, 0
        self.blocked_t = 0.0
        self.result = None          # (state, outcome) to deliver to the node's done callback
        self.max_speed = 0.5

    def send(self, P, tag, robot):
        self.P = np.asarray(P, float)
        self.tag, self.state, self.blocked_t = tag, "active", 0.0
        d = np.hypot(self.P[:, 0] - robot.x, self.P[:, 1] - robot.y)
        self.k = int(np.argmin(d[:max(len(d) // 2, 1) + 1])) if len(d) else 0

    def stop(self):
        self.state, self.P, self.result = "idle", None, None

    def command(self, robot, scene, t):
        """(vx, wz) or None (no command published)."""
        if self.state != "active":
            return None
        if self.fail_rate > 0 and self.rng.random() < self.fail_rate * DT:
            return self._fail(int(self.rng.choice([102, 103, 105, 109, 111, 115])))
        P = self.P
        if self.tag == "align":
            e = wrap(P[-1, 2] - robot.yaw)
            if abs(e) < 0.12:
                return self._succeed()
            return 0.0, float(np.clip(1.5 * e, -0.6, 0.6))
        n = len(P)
        hi = min(self.k + 40, n)
        d = np.hypot(P[self.k:hi, 0] - robot.x, P[self.k:hi, 1] - robot.y)
        if len(d):
            self.k += int(np.argmin(d))
        if np.hypot(P[-1, 0] - robot.x, P[-1, 1] - robot.y) < 0.5 and self.k >= n - 4:
            return self._succeed()
        j = self.k
        while j < n - 1 and np.hypot(P[j, 0] - robot.x, P[j, 1] - robot.y) < 0.8:
            j += 1
        e = wrap(math.atan2(P[j, 1] - robot.y, P[j, 0] - robot.x) - robot.yaw)
        wz = float(np.clip(1.5 * e, -0.6, 0.6))
        vx = 0.0 if abs(e) > 0.8 else self.max_speed * math.cos(e) ** 2
        if vx == 0.0 and wz != 0.0 and not scene.hits(footprint_points(robot.x, robot.y, robot.yaw, -0.02), t) and \
                any(scene.hits(footprint_points(robot.x, robot.y, robot.yaw + math.copysign(0.04 * k, wz), -0.02), t)
                    for k in range(1, 6)):
            # no room to turn in place here: back up a little if there is room behind (TEB may reverse <= 0.2 m/s)
            self.blocked_t += DT
            if self.blocked_t > 4.0:
                return self._fail(109)
            back = not scene.hits(footprint_points(robot.x - 0.2 * math.cos(robot.yaw), robot.y - 0.2 * math.sin(robot.yaw),
                                                   robot.yaw, -0.02), t)
            return (-0.1 if back else 0.0), 0.0
        clr = self.clear_narrow if self.tag == "narrow" else self.clear
        yp = robot.yaw + 0.5 * wz                                   # where the command takes the robot in 0.5 s
        if vx > 0 and (scene.hits(footprint_points(robot.x + 0.3 * math.cos(robot.yaw),
                                                   robot.y + 0.3 * math.sin(robot.yaw), robot.yaw, clr), t) or
                       scene.hits(footprint_points(robot.x + 0.5 * vx * math.cos(yp), robot.y + 0.5 * vx * math.sin(yp),
                                                   yp, min(clr, 0.05)), t)):
            vx = 0.0
            self.blocked_t += DT
            if self.blocked_t > 4.0:
                return self._fail(109)
        else:
            self.blocked_t = 0.0
        return vx, wz

    def _succeed(self):
        self.state, self.result = "idle", ("succeeded", M.MBF_SUCCESS)
        return 0.0, 0.0

    def _fail(self, oc):
        self.state, self.result = "idle", ("failed", oc)
        return 0.0, 0.0


class Robot(object):
    def __init__(self, x, y, yaw):
        self.x, self.y, self.yaw, self.v, self.w = x, y, yaw, 0.0, 0.0
        self.contacts = 0

    def step(self, vc, wc, scene, t):
        tau, amax, wmax = 0.15, 1.0, 2.0
        self.v += float(np.clip((vc - self.v) * min(DT / tau, 1.0), -amax * DT, amax * DT))
        self.w += float(np.clip((wc - self.w) * min(DT / tau, 1.0), -wmax * DT, wmax * DT))
        wr = 0.92 * self.w
        nx = self.x + self.v * math.cos(self.yaw + 0.5 * wr * DT) * DT
        ny = self.y + self.v * math.sin(self.yaw + 0.5 * wr * DT) * DT
        nyaw = wrap(self.yaw + wr * DT)
        if (abs(self.v) > 1e-3 or abs(wr) > 1e-3) and scene.hits(footprint_points(nx, ny, nyaw, -0.02), t) and \
                not scene.hits(footprint_points(self.x, self.y, self.yaw, -0.02), t):
            self.contacts += 1                                      # bumper: never moves (or turns) into an obstacle;
            if not scene.hits(footprint_points(nx, ny, self.yaw, -0.02), t):     # slides: translation only ...
                nyaw, self.w = self.yaw, 0.0
            elif not scene.hits(footprint_points(self.x, self.y, nyaw, -0.02), t):   # ... or rotation only
                nx, ny, self.v = self.x, self.y, 0.0
            else:
                self.v = self.w = 0.0
                nx, ny, nyaw = self.x, self.y, self.yaw
        self.x, self.y, self.yaw = nx, ny, nyaw


class Scene(object):
    def __init__(self, T_odom_map, static=None):
        self.obs = []
        self.T = T_odom_map
        self.version = 0            # bumped whenever an obstacle appears / disappears
        self.static = static        # (GridSpec, bool mask) static walls in the map frame (generator v3), or None

    def static_at(self, P):
        g, m = self.static
        i, j, ok = g.index(P)
        out = np.ones(len(P), bool)            # outside the static grid: wall
        out[ok] = m[j[ok], i[ok]]
        return out

    def add(self, o):
        self.obs.append(o)
        self.version += 1

    def update(self, t):
        n = len(self.obs)
        alive = [o for o in self.obs if o.t1 is None or t < o.t1]
        if len(alive) != n:
            self.version += 1
        self.obs = alive
        if any(np.any(o.vel) and o.alive(t) for o in self.obs):
            self.version += 1        # a moving person changes the scene

    def hits(self, P, t):
        if self.static is not None and self.static_at(P).any():
            return True
        return any(o.alive(t) and (o.dist(P, t) <= 0).any() for o in self.obs)

    def live(self, robot, t):
        """The live layer: 24 m window around the robot in the odom frame (0.2 m), lethal where a truth obstacle is."""
        q = RC.transform_xy(self.T, np.array([[robot.x, robot.y]]))[0]
        g = GridSpec.covering(q - 12.0, q + 12.0, 0.2)
        lethal = np.zeros(g.shape, bool)
        act = [o for o in self.obs if o.alive(t)]
        if act or self.static is not None:
            X, Y = g.centers()
            Pm = RC.transform_xy(np.linalg.inv(self.T), np.c_[X.ravel(), Y.ravel()])
            near = np.hypot(Pm[:, 0] - robot.x, Pm[:, 1] - robot.y) <= 18.0
            if self.static is not None:
                lethal.ravel()[near] |= self.static_at(Pm[near])
            for o in act:
                lethal.ravel()[near] |= o.dist(Pm[near], t) <= 0.1
        return {"grid": g, "lethal": lethal, "unknown": np.zeros(g.shape, bool), "T_grid_map": self.T, "t": t}


# ------------------------------------------------------------------------------------------------ the run
class Run(object):
    def __init__(self, seed, verbose=False, horizon=None, mission_params=None, fault=None, stop_on_violation=False,
                 version=FUZZ_VERSION, planner="grid"):
        self.seed, self.planner = seed, planner
        self.version = int(version)
        self.t = 0.0
        self.rerouted_edges = set()
        self.stop_on_violation = stop_on_violation
        self.rng = rng = np.random.RandomState(seed)
        self.op_rng = np.random.RandomState(seed + 104729)     # the operator's answers (no shift of the seed's events)
        self.lr_wait = None         # the operator accepts the waiting long re-route at this time (inf: never)
        self.accept_t = -1e9        # ... and accepted it at this time
        self.cross = None           # crossing a narrow place: (place, from this time, until this time)
        self.verbose = verbose
        self.trace = []
        self.violations = []
        mp, rp, routing, gp = load_config()
        if rng.random() < 0.3:
            mp = dict(mp, blocked_no_alternative="fail")
        mp = dict(mp) if self.version >= 4 else dict(mp, min_free_width_m=0.0)
        mp.update(mission_params or {})
        self.graph = campus_graph(rng)
        self.gen_router = RC.GraphRouter(self.graph, rp, routing)      # makes the requests, whatever plans them
        self.router = self.gen_router if planner == "graph" else self.grid_router(rp, routing)
        self.mission = M.Mission(self.router, mp, rp, log=self._log)
        self.p = self.mission.p
        gp = dict(gp, deadman_axis=2, deadman_axis_threshold=-0.5)
        self.gate = CG.CmdGate(gp)
        a = rng.uniform(-math.pi, math.pi)
        T = np.eye(4)
        T[:2, :2] = [[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]]
        T[:2, 3] = rng.uniform(-50, 50, 2)
        static = self.static_world() if self.version >= 3 else None
        self.scene = Scene(T, static)
        self.ctrl = Controller(rng, float(rng.choice([0.0, 0.0, 0.002, 0.01, 0.05])), float(rng.uniform(0.0, 0.2)),
                               float(rng.uniform(0.0, 0.12)) if self.version >= 3 else None)
        self.horizon = float(horizon if horizon is not None else rng.uniform(60, 300))
        self.fault = fault or {}
        # robot on a random driven edge
        drv = [e for e in self.graph["edges"] if e["driven"]]
        e = drv[rng.randint(len(drv))]
        k = rng.randint(1, len(e["points"]) - 1)
        P = e["points"]
        yaw = math.atan2(P[k + 1, 1] - P[k - 1, 1], P[k + 1, 0] - P[k - 1, 0]) + (math.pi if rng.random() < 0.3 else 0)
        off = 0.5 if self.version < 3 else max(0.0, min(0.5, e["width_p10_m"] / 2 - 0.45))
        self.robot = Robot(P[k, 0] + rng.uniform(-off, off), P[k, 1] + rng.uniform(-off, off),
                           wrap(yaw + rng.uniform(-0.3, 0.3)))
        # inputs
        self.loc = "OK"
        self.loc_events = []        # (t0, t1, status) incl. "STALE" (no status messages) and "NOPOSE"
        self.deadman = True
        self.pad_silent_until = -1.0
        self.layer_stale_until = -1.0
        self.joy = None             # (t1, v, w) operator driving until t1
        self.joy_t = -1e9           # last /joy_teleop/cmd_vel
        self.estop_until = -1.0
        self.ctrl_new = False
        self.ctrl_obs = {"state": "idle"}
        self.done_cmds = 0
        self.speed = 0.0
        self.gate_state = (None, -1e9)
        self.last_auto = (-1e9, 0.0, 0.0)
        self.pending = []           # scheduled operator actions (t, fn, label)
        self.calm = False

    def bands(self, edges, half=None):
        """(GridSpec, mask): the paths of the edges as paved bands of their p10 width, or of this half width."""
        P = np.vstack([e["points"][:, :2] for e in self.graph["edges"]])
        g = GridSpec.covering(P.min(0) - 6.0, P.max(0) + 6.0, 0.2)
        walk = np.zeros(g.shape, bool)
        for e in edges:
            Q = e["points"][:, :2]
            walk |= RC.corridor_mask(g, Q, np.full(len(Q), half or max(float(e["width_p10_m"]) / 2.0, 0.45)))
        return g, walk

    def grid_router(self, rp, routing):
        """The navigation grid of the same paths: driven along the middle of the driven edges, known beside it, seen on
        the others."""
        drv = [e for e in self.graph["edges"] if e["driven"]]
        g, free = self.bands(self.graph["edges"])
        r = grid_world.router(free, g.x0, g.y0, g.res, rp, routing, GEOREF, "vFUZZ", seen=free & ~self.bands(drv)[1],
                              driven=self.bands(drv, 0.2)[1])
        r._graph = self.gen_router                                 # requests by edge ids
        return r

    def static_world(self):
        """Generator v3: the paths are paved bands of their p10 width (narrow edges 0.9-1.4 m) between walls; a static
        configuration space of it for the route shaping / narrow-passage mode (Mission.set_cspace) and the static
        obstacle masks (near cap, narrow checks); the walls are also in the live layer and stop the robot."""
        from scipy import ndimage
        g, walk = self.bands(self.graph["edges"])
        wall = ~walk
        if self.planner == "graph":
            cs = PS.CSpace(g, walk, wall)
        else:
            from nav_bringup import grid_router as GR
            body, trav, centre = GR.traversable_masks(self.router)
            cs = PS.CSpace(g, body, wall, traversable=trav)
            cs.centre = centre
        self.mission.set_cspace(cs, [])
        self.mission.set_static_obstacles(g, ndimage.binary_dilation(wall, iterations=2), wall)
        return (g, wall)

    # -------------------------------------------------------------- helpers
    def _log(self, s):
        self.trace.append((round(self.t, 1), s))
        if "re-routed round the blockage at edge" in s:
            e = s.split("round the blockage at edge", 1)[1].split()[0]
            if e in self.rerouted_edges:
                self.violate("reroute", "re-routed without edge %s again (a wasted re-route: it was closed already; robot "
                             "stuck on its back leg?)" % e)
            self.rerouted_edges.add(e)

    def note(self, s):
        self.trace.append((round(self.t, 1), "## " + s))

    def violate(self, kind, detail):
        if any(v["kind"] == kind for v in self.violations) and kind not in ("motion",):
            return
        if sum(v["kind"] == kind for v in self.violations) >= 3:
            return
        self.violations.append({"seed": self.seed, "kind": kind, "t": round(self.t, 1), "state": self.mission.state,
                                "detail": detail})

    def loc_status(self):
        for t0, t1, st in self.loc_events:
            if t0 <= self.t < t1:
                return st
        return "OK"

    def random_point_on_graph(self, allow_inferred):
        es = [e for e in self.graph["edges"] if allow_inferred or e["driven"]]
        e = es[self.rng.randint(len(es))]
        P = e["points"]
        q = P[self.rng.randint(len(P))][:2] + self.rng.uniform(-1.5, 1.5, 2)
        return q

    def make_spec(self):
        r = self.rng
        ai = bool(r.random() < 0.3)
        mode = r.choice(["via", "via", "via", "follow", "edges"])
        spec = {"allow_inferred": ai, "start_from_robot": True,
                "max_speed": float(r.choice([0.0, 0.0, 0.3, 0.5]))}
        if r.random() < 0.3:
            spec["final_yaw_deg"] = float(r.uniform(-180, 180))
        if mode == "via":
            spec.update(mode="via", points=np.array([self.random_point_on_graph(ai) for _ in range(r.randint(1, 4))]))
        else:
            a, b = self.random_point_on_graph(True), self.random_point_on_graph(True)
            try:
                rt = self.gen_router.plan_via([a, b], allow_inferred=True)
            except ValueError:
                return dict(spec, mode="via", points=np.array([b]))
            if mode == "follow":
                Q = np.c_[rt.x, rt.y][::8] + r.normal(0, 1.0, (len(rt.x[::8]), 2))
                spec.update(mode="follow", points=Q if len(Q) >= 2 else np.c_[rt.x, rt.y][[0, -1]])
            else:
                spec.update(mode="edges", edges=[int(x) for x in rt.edges()] or [int(self.graph["edges"][0]["id"])])
        return spec

    # -------------------------------------------------------------- node glue (route_manager_node)
    def execute(self, cmds):
        for c in cmds:
            if c[0] == "send_path":
                self.ctrl.send(c[1], c[2], self.robot)
                self.ctrl_obs = {"state": "active", "tag": c[2]}
            elif c[0] == "stop":
                self.ctrl.stop()
                self.ctrl_obs = {"state": "idle"}
            elif c[0] == "speed_limit":
                self.speed = float(c[1])
            elif c[0] == "route":
                self.new_route = True
            elif c[0] == "done":
                self.done_cmds += 1
                if c[1] not in M.TERMINAL:
                    self.violate("done", "done with %s" % c[1])

    def start_goal(self):
        self.paused_prog, self.prev_prog, self.prev_route = None, None, None      # a new mission: new progress
        self.rerouted_edges = set()             # ... and no edge closed yet (fuzz v3 seed 299: a false "again")
        self.prev_reroutes, self.prev_remaining = 0, None
        spec = self.make_spec()
        self.spec = spec
        ok, msg, _ = self.mission.start(self.t, spec, (self.robot.x, self.robot.y))
        self.ctrl.max_speed = min(spec.get("max_speed") or self.p["max_speed"], self.p["max_speed"])
        self.note("goal %s %s -> %s %s" % (spec["mode"], spec.get("edges", np.round(spec.get("points", []), 1).tolist()),
                                           ok, msg))
        self.done_cmds = 0

    def gui_pause(self):
        if self.mission.pause(self.t):
            self.ctrl.stop()
            self.ctrl_obs = {"state": "idle"}

    def gui_resume(self):
        if self.gate.stop["latched"]:
            return
        self.mission.resume(self.t)

    def set_stop(self, latched):
        ch, _ = self.gate.set_stop(self.t, latched, "gui")
        if not ch:
            return
        if latched:
            if self.mission.pause(self.t, "stop"):
                self.ctrl.stop()
                self.ctrl_obs = {"state": "idle"}
        elif self.mission.state == M.PAUSED and self.mission.paused_by == "stop":
            self.mission.resume(self.t)

    def node_tick(self):
        t = self.t
        st = self.loc_status()
        pose = None if st == "NOPOSE" else (self.robot.x, self.robot.y, self.robot.yaw)
        loc = None if st in ("STALE", "NOPOSE") else st
        if st in ("STALE",):
            loc_t = self.last_loc_t
        else:
            self.last_loc_t = t
            loc_t = t
        live = self.last_live                                       # the layer publishes at 2.5 Hz; the node keeps
        if t >= self.layer_stale_until and (live is None or t - live["t"] >= 0.399):   # the last grid (stale)
            live = self.last_live = self.scene.live(self.robot, t)
        hold = self.gate_state[0] if t - self.gate_state[1] <= 1.5 else None
        obs = {"pose": pose, "pose_t": t, "loc_status": loc if loc != "NOPOSE" else "OK", "loc_t": loc_t,
               "joy": t - self.joy_t <= 0.5, "ctrl": dict(self.ctrl_obs), "ctrl_new": self.ctrl_new, "live": live,
               "hold": hold, "deadman_presses": self.gate.deadman_presses, "stop_latched": self.gate.stop["latched"]}
        self.ctrl_new = False
        self.new_route = False
        before = self.mission.state
        cmds = self.mission.tick(t, obs)
        self.execute(cmds)
        if self.done_cmds and before in M.TERMINAL and cmds:
            self.violate("done", "commands after the end: %s" % [c[0] for c in cmds])
        return cmds

    # -------------------------------------------------------------- events
    def schedule_events(self):
        r = self.rng
        ev = []
        H = self.horizon
        rate = r.uniform(0.02, 0.12)                                 # events per second
        t = r.uniform(2, 10)
        kinds = ["obstacle"] * 6 + ["wall", "deadman", "deadman", "takeover", "stop", "pause", "degraded", "lost",
                                    "stale", "layer", "pad", "estop", "out_of_map", "nopose", "crossing", "pinch",
                                    "oncoming"]
        if r.random() < 0.05:
            kinds += ["cancel", "newgoal"]
        while t < H:
            ev.append((t, kinds[r.randint(len(kinds))]))
            t += r.exponential(1.0 / rate)
        return ev

    def apply(self, kind):
        r, t = self.rng, self.t
        if kind in ("obstacle", "wall", "crossing", "pinch", "oncoming"):
            self.place_obstacle(kind)
        elif kind == "deadman":
            self.deadman = False
            d = r.choice([r.uniform(0.2, 2), r.uniform(2, 25)])
            self.pending.append((t + d, self.press_deadman, "dead-man pressed"))
        elif kind == "pad":
            self.pad_silent_until = t + r.uniform(0.3, 4)
        elif kind == "takeover":
            d = r.uniform(1, 12)
            self.joy = (t + d, float(r.uniform(-0.3, 1.0)), float(r.uniform(-0.6, 0.6)))
            if r.random() < 0.5:
                self.deadman = False
            after = r.choice(["press", "resume", "nothing"])
            if after == "press":
                self.deadman = False
                self.pending.append((t + d + r.uniform(0.3, 3), self.press_deadman, "fresh dead-man press"))
            elif after == "resume":
                self.pending.append((t + d + r.uniform(0.5, 5), self.gui_resume, "GUI resume"))
        elif kind == "stop":
            self.set_stop(True)
            self.pending.append((t + r.uniform(0.5, 30), lambda: self.set_stop(False), "STOP released"))
        elif kind == "pause":
            self.gui_pause()
            self.pending.append((t + r.uniform(0.5, 30), self.gui_resume, "GUI resume"))
        elif kind in ("degraded", "lost", "stale", "out_of_map", "nopose"):
            st = {"degraded": "DEGRADED", "lost": "LOST", "stale": "STALE", "out_of_map": "OUT_OF_MAP",
                  "nopose": "NOPOSE"}[kind]
            d = r.uniform(0.3, 30 if st == "DEGRADED" else 15)
            self.loc_events.append((t, t + d, st))
        elif kind == "layer":
            self.layer_stale_until = t + r.uniform(0.5, 6)
        elif kind == "estop":
            self.estop_until = t + r.uniform(0.5, 10)
        elif kind == "cancel":
            self.execute(self.mission.cancel(t))
        elif kind == "newgoal":
            self.execute(self.mission.cancel(t))
            self.start_goal()
        self.note("event %s" % kind)

    def press_deadman(self):
        self.deadman = True

    def operator_long_reroute(self):
        """A re-route over the mission's length limit waits for the operator (GUI «Aceptar rodeo»): accepted after
        1-20 s with p 0.7 (always in the calm phase), else left waiting (BLOCKED no_alternative: an explicit wait)."""
        m = self.mission
        if not (m.state == M.BLOCKED and getattr(m, "no_alt", None) == "long_reroute"):
            self.lr_wait = None
            return
        if self.lr_wait is None:
            self.lr_wait = self.t + self.op_rng.uniform(1.0, 20.0) if self.op_rng.random_sample() < 0.7 else math.inf
        if (self.t >= self.lr_wait or self.calm) and m.accept_reroute(self.t, "fuzz operator"):
            self.accept_t = self.t
            self.lr_wait = math.inf
            self.note("operator accepts the long re-route")

    def operator_narrow_place(self):
        """The robot waits before a narrow place: the operator, who sees it, takes it across along the route at 0.5 m/s
        with the joystick (after 1-20 s with p 0.7, always in the calm phase; a person or a box in the way: waits, at
        most 90 s), then presses the dead-man again."""
        m, t = self.mission, self.t
        if self.cross is None or self.cross[0] not in (m.route.narrow_places if m.route is not None else ()):
            self.cross = None
            if m.state == M.BLOCKED and m.no_alt == "narrow_place":
                dt = self.op_rng.uniform(1.0, 20.0) if self.op_rng.random_sample() < 0.7 else math.inf
                self.cross = (m.narrow_wait, t + dt, t + dt + 90.0)
            return
        q, t0, t1 = self.cross
        if self.calm and math.isinf(t0) and t1 > 0:
            self.cross = (q, t, t + 90.0)
        elif t0 <= t and m.state in (M.BLOCKED, M.OVERRIDE, M.PAUSED) and not self.gate.stop["latched"]:
            r, s = m.route, m.tracker.s
            done = s >= min(q["s1"] + 0.3, r.length - 0.2)
            if done or t > t1:
                self.note("the operator %s the narrow place" % ("is past" if done else "gives up at"))
                self.cross, self.joy, self.deadman = None if done else (q, math.inf, 0.0), None, False
                self.pending.append((t + 1.0, self.press_deadman, "fresh dead-man press"))
                return
            self.joy = (t + 0.5, 0.0, 0.0)
            x, y = float(np.interp(s + 0.1, r.s, r.x)), float(np.interp(s + 0.1, r.s, r.y))
            P = footprint_points(x, y, r.yaw[r.index_at(s)], 0.0)
            if not any(o.alive(t) and (o.dist(P, t) <= 0).any() for o in self.scene.obs):
                self.robot.x, self.robot.y, self.robot.yaw = x, y, float(r.yaw[r.index_at(s)])

    def place_obstacle(self, kind):
        m, r, t = self.mission, self.rng, self.t
        if m.route is None or m.tracker is None:
            return
        rt = m.route
        s = m.tracker.s + r.uniform(1.5, 15.0)
        if s > rt.length - 0.5:
            return
        k = rt.index_at(s)
        c, yaw = np.array([rt.x[k], rt.y[k]]), rt.yaw[k]
        nrm = np.array([-math.sin(yaw), math.cos(yaw)])
        hw = float(rt.halfwidth(m.rp)[k])
        life = r.choice(["short", "medium", "long", "permanent"], p=[0.35, 0.35, 0.15, 0.15])
        t1 = None if life == "permanent" else t + {"short": r.uniform(0.5, 6), "medium": r.uniform(6, 40),
                                                     "long": r.uniform(40, 150)}[life]
        if kind == "wall":
            ext = hw + r.uniform(0.3, 1.5)
            if r.random() < 0.3:                                    # partial wall: leaves a gap on one side
                ext0, ext1 = -ext, r.uniform(-0.5, 0.8)
            else:
                ext0, ext1 = -ext, ext
            o = Obstacle("wall", c, t, t1, r=0.15, p0=c + ext0 * nrm, p1=c + ext1 * nrm)
        elif kind == "pinch":                                       # two boxes leaving a narrow gap on the route
            gap = r.uniform(0.7, 1.3)
            off = r.uniform(-0.3, 0.3)
            for sd in (-1, 1):
                self.scene.add(Obstacle("box", c + (off + sd * (gap / 2 + 1.0)) * nrm, t, t1, half=(0.4, 1.0),
                                        yaw=float(yaw)))
            self.note("pinch %.2f m wide %.1f m ahead, %s" % (gap, s - m.tracker.s, life))
            return
        elif kind == "oncoming":                                    # a person walking along the route towards the robot
            sp = r.uniform(0.6, 1.3)
            d = np.array([math.cos(yaw), math.sin(yaw)])
            o = Obstacle("disc", c + r.uniform(-0.8, 0.8) * nrm, t, t + 25.0 / sp, r=0.3, vel=-sp * d)
        elif kind == "crossing":
            side = 1 if r.random() < 0.5 else -1
            sp = r.uniform(0.5, 1.4)
            o = Obstacle("disc", c - side * (hw + 2.0) * nrm, t, t + 2 * (hw + 2.0) / sp, r=0.3, vel=side * sp * nrm)
        elif r.random() < 0.6:
            off = r.choice([r.uniform(-0.3, 0.3), r.uniform(-1.2, 1.2), r.uniform(-2.5, 2.5)])
            o = Obstacle("disc", c + off * nrm, t, t1, r=float(r.uniform(0.2, 0.4)))
        else:
            off = r.uniform(-1.5, 1.5)
            o = Obstacle("box", c + off * nrm, t, t1, half=(float(r.uniform(0.2, 0.8)), float(r.uniform(0.2, 0.8))),
                         yaw=float(r.uniform(-1, 1)))
        self.scene.add(o)
        self.note("obstacle %s %.1f m ahead, %s" % (o.describe(), s - m.tracker.s, life))

    def calm_down(self):
        """End of the event horizon: the operator clears every wait; transient obstacles vanish, permanent ones stay."""
        t = self.t
        self.calm = True
        self.note("calm phase")
        self.pending = []
        self.loc_events = [(a, min(b, t), s) for a, b, s in self.loc_events]
        self.deadman, self.pad_silent_until, self.layer_stale_until, self.estop_until = True, -1, -1, -1
        self.joy = None
        self.ctrl.fail_rate = 0.0
        for o in self.scene.obs:
            if o.t1 is not None:
                o.t1 = min(o.t1, t)
        self.scene.update(t)
        self.set_stop(False)
        self.t_calm = t

    # -------------------------------------------------------------- invariants
    def check(self, cmds):
        m, t, p = self.mission, self.t, self.p
        fb = m.feedback()
        try:
            json.dumps(fb)
        except (TypeError, ValueError) as e:
            self.violate("feedback", "feedback not JSON-serializable: %s" % e)
        try:
            json.dumps(fb, allow_nan=False)
        except ValueError as e:
            self.violate("feedback", "feedback with NaN / inf: %s" % e)
        st = m.state
        if st != M.IDLE and not m.message:
            self.violate("reason", "empty message in %s" % st)
        if st == M.PAUSED and fb.get("paused_by") not in ("request", "stop", "joystick", "offroute"):
            self.violate("reason", "PAUSED without paused_by (%r)" % fb.get("paused_by"))
        if st == M.HELD and not fb.get("hold"):
            self.violate("reason", "HELD without hold reason")
        if st == M.BLOCKED and fb.get("reroute_in_s") is None and not fb.get("no_alternative"):
            self.violate("reason", "BLOCKED without reroute_in_s or no_alternative: %s" % m.message)
        if st in (M.FAILED, M.REFUSED) and not m.code:
            self.violate("reason", "%s without code: %s" % (st, m.message))
        if (st == M.FAILED or (st == M.BLOCKED and m.no_alt)) and "(nothing to close" in (m.message or ""):
            self.violate("reroute", "gave up without a re-route: the blocked point is on a route segment without a "
                         "graph edge (%s)" % m.message)
        self.check_ground()
        # waiting for localization while everything is fine
        fine = self.loc_status() == "OK" and t - self.joy_t > 0.6 and not self.gate.stop["latched"] and \
            self.gate.limit(t)[1] not in CG.HOLD_REASONS
        if st in (M.WAIT_LOC, M.STOPPED_LOC) and fine:
            if self.wait_fine_t0 is None:
                self.wait_fine_t0 = t
            elif t - self.wait_fine_t0 > p["resume_ok_s"] + 1.5:
                self.violate("reason", "%s for %.1f s with localization OK and nothing holding" % (
                    st, t - self.wait_fine_t0))
        else:
            self.wait_fine_t0 = None
        # controller idle when not active
        if st not in M.ACTIVE and self.ctrl.state == "active":
            self.violate("motion", "controller still driving a path in %s" % st)
        # re-routes
        if m.reroutes > p["max_reroutes"] or len(m.closed) > p["max_reroutes"]:
            self.violate("reroutes", "%d re-routes, closed %s" % (m.reroutes, [RC.zone_name(z) for z in m.closed]))
        # progress
        prog = fb["progress_m"]
        operator = t - self.joy_t <= 1.0
        if self.prev_prog is not None and not self.new_route and not operator and st in M.ACTIVE + (M.BLOCKED,) \
                and self.prev_state in M.ACTIVE + (M.BLOCKED,) and m.route is self.prev_route:
            if prog < self.prev_prog - (p["rejoin_back_m"] + 0.3) and self.route_gap(self.prev_prog, prog) > 1.0:
                self.violate("progress", "progress %.1f -> %.1f m without a new route" % (self.prev_prog, prog))
        if self.paused_prog is not None and st in M.ACTIVE and m.route is self.prev_route and not operator and \
                prog < self.paused_prog - (p["rejoin_back_m"] + 0.3) and not self.drove_since_pause and \
                self.route_gap(self.paused_prog, prog) > 1.0:
            self.violate("progress", "resumed at %.1f m, paused at %.1f m" % (prog, self.paused_prog))
        if st in M.WAITS and self.prev_state not in M.WAITS:
            self.paused_prog, self.drove_since_pause = prog, False
            self.wait_xy = (self.robot.x, self.robot.y)
        elif st in M.ACTIVE:
            self.paused_prog = None
        # a route resumed from a wait (pause, takeover, hold, localization) with the robot far off it must rejoin
        # through a connector (mission._rejoin), not be resent from where the robot left it
        # (measured from the route point at the progress after the tick: the tick's cross_track_m is computed
        # before the rejoin moves the progress: fuzz v3 seed 558 measured 3.1 m for a rejoin 1.1 m away; only when
        # the robot moved during the wait (> 1 m: driven by the operator, pushed): an offset it had before the wait is
        # the controller's, e.g. v2 seed 217, the stand-in cutting an out-and-back route)
        moved = getattr(self, "wait_xy", None) is not None and \
            math.hypot(self.robot.x - self.wait_xy[0], self.robot.y - self.wait_xy[1]) > 1.0
        if st == M.FOLLOWING and self.prev_state in M.WAITS and not self.new_route and m.route is not None and \
                moved and any(c[0] == "send_path" for c in cmds):
            k = m.route.index_at(prog)
            dj = math.hypot(self.robot.x - m.route.x[k], self.robot.y - m.route.y[k])
            if dj > p["rejoin_max_offset_m"] + 1.0:
                self.violate("rejoin", "%s -> FOLLOWING with the robot %.1f m off the route and no connector (%s)" % (
                    self.prev_state, dj, m.message))
        self.check_folds(prog, operator)
        if m.route is not self.prev_route or st in M.WAITS:
            self.prog_hist = []
        if m.route is not None:
            self.prog_hist = [q for q in self.prog_hist if q[0] >= t - p["stuck_s"]] + [(t, prog)]
            if st == M.BLOCKED and self.prev_state in M.ACTIVE and (m.message or "").startswith("no progress"):
                gain = prog - min(q[1] for q in self.prog_hist)
                if gain > p["stuck_min_progress_m"] + 1.0:
                    self.violate("stuck", "%s, but the progress grew %.1f m in the last %.0f s" % (
                        m.message, gain, t - self.prog_hist[0][0]))
        self.prev_prog, self.prev_state, self.prev_route = prog, st, m.route
        # a re-route much longer than what was left only after the operator accepted it (sim 2026-12-03 seed 129:
        # 104 m -> 1074 m silently)
        f = float(p.get("reroute_max_factor", 0.0))
        if m.reroutes > self.prev_reroutes and self.new_route and self.prev_remaining is not None and f > 0:
            cap = max(f * self.prev_remaining, self.prev_remaining + p["reroute_max_extra_m"])
            if m.route.length > cap + 1.0 and t - self.accept_t > 0.5:
                self.violate("reroute", "re-route of %.0f m with %.0f m left (limit %.0f m) without the operator's "
                             "acceptance" % (m.route.length, self.prev_remaining, cap))
        self.prev_reroutes, self.prev_remaining = m.reroutes, fb["remaining_m"]
        # livelock / oscillation
        resolved_wait = st == M.BLOCKED and fb.get("no_alternative")
        if st in (M.FOLLOWING, M.DETOUR, M.BLOCKED) and not resolved_wait:
            ep = self.stall
            if ep is None or prog >= ep["best"] + 0.5 or m.reroutes != ep["rr"] or m.route is not ep["route"]:
                best = prog if ep is None or m.route is not ep["route"] or m.reroutes != ep["rr"] else \
                    max(prog, ep["best"])
                self.stall = {"t0": t, "best": best, "rr": m.reroutes, "route": m.route, "n": 0, "state": st,
                              "scene": self.inputs_version(), "flagged": False}
            else:
                if st != ep["state"]:
                    if self.inputs_version() == ep["scene"]:
                        ep["n"] += 1
                    ep["state"], ep["scene"] = st, self.inputs_version()
                    if ep["n"] > OSC_MAX and not ep["flagged"]:
                        self.violate("oscillation", "%d FOLLOWING/DETOUR/BLOCKED transitions in %.0f s without "
                                     "progress or input change (last: %s)" % (ep["n"], t - ep["t0"], m.message))
                        ep["flagged"] = True
                bound = p["stuck_s"] + p["blocked_wait_s"] + 10.0
                if t - ep["t0"] > bound and not ep.get("late"):
                    ep["late"] = True
                    self.violate("livelock", "%.0f s in FOLLOWING/DETOUR/BLOCKED without progress, re-route or an "
                                 "explicit wait (bound %.0f s; last: %s)" % (t - ep["t0"], bound, m.message))
            self.max_stall = max(self.max_stall, t - self.stall["t0"])
        else:
            self.stall = None

    def check_ground(self):
        """On the grid, where the routes and the detours of the mission go."""
        m = self.mission
        if self.planner == "graph" or m.route is None:
            return
        if m.route is not self.ground_route:
            self.ground_route = r = m.route
            lim = self.router.limit(m.spec.get("allow_inferred"))
            # (a pose within one step of an approach may still be on the cell where the approach ends)
            on = np.array([all((r.segment_at(s + d) or {}).get("kind") != "approach" for d in (-0.25, 0.25)) for s in r.s])
            # (path_shape.validate lets a route cut 0.1 m of a cell's corner)
            c = PS.Ground(*m._ground().ground()).at(np.c_[r.x, r.y], 0.15)
            # (a connector's route ahead was planned before the last zones were closed)
            bad = np.flatnonzero(on & (c < lim))
            if len(bad):
                k = bad[0]
                self.violate("ground", "route pose (%.2f, %.2f) at %.1f m on confidence %d (needs %d), %d poses" % (
                    r.x[k], r.y[k], r.s[k], c[k], lim, len(bad)))
        # (without the static c-space, generator 2, the detours know only the corridor's width)
        if m.cs is not None and m.detour_path is not None and m.detour_path is not self.ground_detour:
            self.ground_detour = D = m.detour_path
            c = PS.Ground(*self.router.ground()).at(D, 0.15)
            d = np.hypot(D[:, None, 0] - m.route.x, D[:, None, 1] - m.route.y).min(1)
            if ((c < self.router.use_min) & (d > 0.45) & (np.hypot(*(D - D[0]).T) > 1.2)).any():
                self.violate("ground", "detour off the usable ground")

    def check_folds(self, prog, operator):
        """Waypoints (route anchors) where the route turns back by > 120 deg: not skipped."""
        r = self.mission.route
        if r is not self.fold_route:
            self.fold_route, self.fold_min = r, {}
            for a in (r.anchors if r is not None else ()):
                i, j = r.index_at(r.s[a] - 1.0), r.index_at(r.s[a] + 1.0)
                u, v = (r.x[a] - r.x[i], r.y[a] - r.y[i]), (r.x[j] - r.x[a], r.y[j] - r.y[a])
                c = (u[0] * v[0] + u[1] * v[1]) / max(math.hypot(*u) * math.hypot(*v), 1e-9)
                if 1.0 < r.s[a] < r.length - 1.0 and c < -0.5:
                    self.fold_min[a] = 1e9
        for a in list(self.fold_min):
            d = self.fold_min[a] = min(self.fold_min[a], math.hypot(self.robot.x - r.x[a], self.robot.y - r.y[a]))
            if operator:
                del self.fold_min[a]
            elif prog > r.s[a] + 1.0:
                del self.fold_min[a]
                if d > self.p["goal_stuck_tol_m"] + 0.5:
                    self.violate("waypoint", "progress %.1f m, past the waypoint at %.1f m, with the robot never closer "
                                 "than %.1f m to it" % (prog, r.s[a], d))

    def route_gap(self, s0, s1):
        """Distance between the route points at arc lengths s0 and s1 (small where the route folds back on itself:
        the tracker may then project onto the other branch, which is not a mission decision)."""
        r = self.mission.route
        a, b = r.index_at(s0), r.index_at(s1)
        return float(np.hypot(r.x[a] - r.x[b], r.y[a] - r.y[b]))

    def inputs_version(self):
        return (self.scene.version, self.deadman, self.loc_status(), self.gate.stop["latched"],
                self.t < self.layer_stale_until, self.t < self.estop_until, self.t < self.pad_silent_until,
                self.joy is not None)

    def check_gate(self, pub, vx, wz):
        t, g = self.t, self.gate
        st = self.loc_status()
        why = None
        if g.stop["latched"]:
            why = "STOP latched"
        elif g.deadman_configured() and not g.deadman_state(t):
            why = "dead-man released"
        elif st in ("LOST", "OUT_OF_MAP") and t - self.status_sent_t < 0.05:
            why = "localization %s" % st
        elif t - self.status_sent_t > g.p["status_timeout_s"]:
            why = "localization stale"
        elif t - self.joy_t <= g.p["joy_hold_s"]:
            why = "joystick in use"
        elif g.estop:
            why = "e_stop"
        if pub and why and (abs(vx) > 1e-9 or abs(wz) > 1e-9):
            self.violate("motion", "gate output (%.2f, %.2f) while %s" % (vx, wz, why))
        if pub and vx > self.p["max_speed"] + 1e-6:
            self.violate("motion", "gate output %.2f > max_speed" % vx)
        if pub and st == "DEGRADED" and vx > self.p["degraded_speed"] + 1e-6 and t - self.status_sent_t < 0.05:
            self.violate("motion", "gate output %.2f while DEGRADED" % vx)

    # -------------------------------------------------------------- main loop
    def run(self):
        self.t = 0.0
        self.last_loc_t = 0.0
        self.last_live = None
        self.status_sent_t = -1e9
        self.wait_fine_t0 = None
        self.prev_prog = self.prev_state = self.prev_route = None
        self.fold_route, self.fold_min, self.prog_hist = None, {}, []
        self.ground_route = self.ground_detour = None
        self.paused_prog, self.drove_since_pause = None, False
        self.wait_xy = None
        self.stall = None
        self.max_stall = 0.0
        self.new_route = False
        self.t_calm = None
        events = self.schedule_events()
        self.start_goal()
        steps = 0
        calm_max = None
        stable = (None, None)
        while True:
            t = self.t = round(steps * DT, 6)
            self.scene.update(t)
            while events and events[0][0] <= t:
                self.apply(events.pop(0)[1])
            for a in [a for a in self.pending if a[0] <= t]:
                self.pending.remove(a)
                a[1]()
                self.note(a[2])
            if not self.calm and t >= self.horizon:
                self.calm_down()
                L = self.mission.route.length if self.mission.route is not None else 0.0
                calm_max = t + L / 0.12 + 240.0
            if self.calm and self.mission.state in (M.PAUSED,) and self.mission.paused_by in ("request", "joystick"):
                self.gui_resume()
            # gate inputs
            st = self.loc_status()
            if st not in ("STALE",):
                self.gate.on_status(t, "OK" if st == "NOPOSE" else st)
                self.status_sent_t = t
            if t >= self.layer_stale_until and steps % 4 == 0:
                self.gate.on_layer(t)
            if t >= self.pad_silent_until:
                ax = [0.0, 0.0, -1.0 if self.deadman else 1.0, 0.0, 0.0, 1.0]
                self.gate.on_joy(t, [0] * 15, ax, stamp=t)
            self.gate.on_estop(t, t < self.estop_until)
            if self.joy is not None:
                if t < self.joy[0]:
                    self.joy_t = t
                    self.gate.on_joy_cmd(t, self.joy[1], self.joy[2])
                    self.drove_since_pause = True
                else:
                    self.joy = None
            # mission tick (5 Hz) + heartbeat
            cmds = []
            if steps % 2 == 0:
                if self.ctrl.result is not None:
                    self.ctrl_obs = {"state": self.ctrl.result[0], "outcome": self.ctrl.result[1], "message": ""}
                    self.ctrl_new = True
                    self.ctrl.result = None
                cmds = self.node_tick()
                if self.calm and self.new_route and self.mission.route is not None:   # a re-route / connector: its
                    calm_max = max(calm_max, t + self.mission.route.length / 0.12 + 240.0)  # own time to finish
                active = self.mission.state in M.ACTIVE
                self.gate.on_heartbeat(t, active, self.speed if active else 0.0)
                self.check(cmds)
                self.operator_long_reroute()
                self.operator_narrow_place()
            # controller -> gate -> twist_mux -> robot
            c = self.ctrl.command(self.robot, self.scene, t)
            if c is not None:
                self.gate.on_cmd(t, c[0], c[1])
            pub, vx, wz, _ = self.gate.step(t)
            gs = self.gate.state(t)
            reason = gs["reason"]
            self.gate_state = (reason if reason in CG.HOLD_REASONS and reason != "stop_latched" else None, t)
            self.check_gate(pub, vx, wz)
            if pub:
                self.last_auto = (t, vx, wz)
            if t < self.estop_until:
                vc, wc = 0.0, 0.0
            elif self.joy is not None and t - self.joy_t <= 0.5:
                vc, wc = self.joy[1], self.joy[2]
            elif t - self.last_auto[0] <= 0.5:
                vc, wc = self.last_auto[1], self.last_auto[2]
            else:
                vc, wc = 0.0, 0.0
            self.robot.step(vc, wc, self.scene, t)
            steps += 1
            # end conditions
            if self.stop_on_violation and self.violations:
                break
            mst = self.mission.state
            if mst == M.SUCCEEDED and self.mission.route is not None:
                rt = self.mission.route
                dg = math.hypot(self.robot.x - rt.x[-1], self.robot.y - rt.y[-1])
                tol = self.p["goal_stuck_tol_m" if self.mission.code == "goal_reached_near" else "goal_tolerance_m"]
                if dg > tol + 0.5:
                    self.violate("goal", "SUCCEEDED with the robot %.1f m from the route's end (goal tolerance %.1f m): "
                                 "%s" % (dg, tol, self.mission.message))
            if mst in M.TERMINAL:
                if self.done_cmds != 1 and mst != M.REFUSED:
                    self.violate("done", "%d done commands for %s" % (self.done_cmds, mst))
                break
            if self.calm:
                explicit = (mst == M.BLOCKED and self.mission.no_alt) or \
                    (mst == M.PAUSED and self.mission.paused_by == "offroute")
                if explicit:
                    if stable[0] != mst:
                        stable = (mst, t)
                    elif t - stable[1] > 30.0:
                        break
                else:
                    stable = (None, None)
                if t > calm_max:
                    self.violate("terminate", "not finished %.0f s into the calm phase (state %s: %s)" % (
                        t - self.t_calm, mst, self.mission.message))
                    break
        return self.summary()

    def summary(self):
        m = self.mission
        return {"seed": self.seed, "version": self.version, "planner": self.planner, "result": m.state, "code": m.code,
                "message": m.message, "t_end": round(self.t, 1), "horizon": round(self.horizon, 1),
                "reroutes": m.reroutes,
                "travelled_m": round(m.travelled, 1), "max_stall_s": round(self.max_stall, 1),
                "contacts": self.robot.contacts, "violations": self.violations,
                "transitions": sum(1 for _, s in self.trace if s.startswith("mission:"))}


def run_seed(seed, verbose=False, **kw):
    r = Run(seed, verbose=verbose, **kw)
    try:
        s = r.run()
    except Exception as e:                                          # a crash of the core is a violation too
        import traceback
        s = r.summary()
        s["violations"].append({"seed": seed, "kind": "crash", "t": round(getattr(r, "t", 0.0), 1),
                                "state": r.mission.state, "detail": "%s: %s" % (type(e).__name__, e),
                                "traceback": traceback.format_exc()[-1500:]})
    if verbose:
        s["trace"] = r.trace
    return s


def _worker(args):
    seed, kw = args
    return run_seed(seed, **kw)


def campaign(seeds, jobs=1, **kw):
    if jobs > 1:
        import multiprocessing as mp
        with mp.Pool(jobs) as pool:
            return pool.map(_worker, [(s, kw) for s in seeds], chunksize=4)
    return [run_seed(s, **kw) for s in seeds]


def parse_seeds(s):
    out = []
    for part in s.split(","):
        if ":" in part:
            a, b = part.split(":")
            out += list(range(int(a), int(b)))
        elif part:
            out.append(int(part))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--seeds", default="0:200", help="a:b,c,... (default 0:200)")
    ap.add_argument("--seed", type=int, help="one seed (with -v: its event / transition trace)")
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--planner", default="grid", choices=("grid", "graph"))
    ap.add_argument("--version", type=int, default=FUZZ_VERSION, help="generator version (2: no static "
                    "walls, 3: no narrow places)")
    ap.add_argument("--known", help="regression JSON: violations of its open known_issues are reported as known and do "
                    "not count as failing (exit code 0 if only known ones)")
    ap.add_argument("--out", help="JSON report")
    ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE",
                    help="mission parameter override for every seed (JSON value), e.g. reroute_max_extra_m=0")
    ap.add_argument("-v", "--verbose", action="store_true")
    a = ap.parse_args(argv)
    seeds = [a.seed] if a.seed is not None else parse_seeds(a.seeds)
    t0 = time.time()
    mp = {}
    for kv in a.set:
        k, v = kv.split("=", 1)
        try:
            mp[k] = json.loads(v)
        except ValueError:
            mp[k] = v
    res = campaign(seeds, a.jobs, verbose=a.verbose, version=a.version, mission_params=mp or None, planner=a.planner)
    known = []
    if a.known:
        with open(a.known) as f:
            known = [k for k in json.load(f).get("known_issues", []) if k.get("status") == "open"]
    for r in res:
        for v in r["violations"]:
            v["known"] = any(v["kind"] == k["kind"] and k.get("match", "") in v["detail"] for k in known)
    bad = [r for r in res if any(not v["known"] for v in r["violations"])]
    for r in res:
        if a.verbose and "trace" in r:
            for t, s in r["trace"]:
                print("%7.1f  %s" % (t, s))
    out = {"seeds": len(res), "failing": [r["seed"] for r in bad], "wall_s": round(time.time() - t0, 1),
           "known_only": [r["seed"] for r in res if r["violations"] and r not in bad],
           "fuzz_version": a.version, "planner": a.planner,
           "results": {k: sum(r["result"] == k for r in res) for k in sorted(set(r["result"] for r in res))},
           "violations": [v for r in bad for v in r["violations"]],
           "max_stall_s": max((r["max_stall_s"] for r in res), default=0.0), "runs": res}
    for v in out["violations"]:
        print("seed %d  %-11s t=%6.1f  %-20s %s%s" % (v["seed"], v["kind"], v["t"], v["state"],
                                                     "(known) " if v.get("known") else "", v["detail"]))
        if v.get("traceback"):
            print(v["traceback"])
    print("%d seeds in %.0f s: %d failing %s; %d with known open issues only; outcomes %s; longest stall %.1f s" % (
        len(res), out["wall_s"], len(bad), out["failing"][:30], len(out["known_only"]), out["results"],
        out["max_stall_s"]))
    if bad:
        print("repro: python %s --seed <N> --version %d --planner %s -v" % (os.path.relpath(__file__), a.version,
                                                                           a.planner))
    if a.out:
        with open(a.out, "w") as f:
            json.dump(out, f, indent=1, default=str)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
