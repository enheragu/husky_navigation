"""Route shaping (path_shape), the corridor from the static c-space, narrow-passage mode and doors (mission) on a
synthetic scene (stdlib unittest; Python 3.8 and 3.12).

  python -m unittest discover -s nav_bringup/test

Scene (map frame, 0.2 m grid): a 6 m wide walkable corridor along x = 0 .. 60 (|y| <= 3) with
- a pinch at x = 28 .. 32 only 1.1 m wide (|y| <= 0.55): a narrow passage;
- an island (not walkable, r = 0.6 m) at (45, 1.4);
- a wall across the corridor at x = 15 with a 1.1 m doorway (|y| <= 0.55) - the door scene only;
- a parallel walkable strip 4 .. 7 m north, separated by non-walkable ground (corridor connectivity).
The graph route zig-zags (+-1.2 m) like an operator's track, passes the pinch 0.25 m off its centre and the island on
its south side."""
import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim_scan  # noqa: E402,F401  (sys.path for the repo's packages)

from nav_bringup import mission as M  # noqa: E402
from nav_bringup import path_shape as PS  # noqa: E402
from nav_bringup import route_core as RC  # noqa: E402
from umh_map_builder import traversability as T  # noqa: E402
from umh_map_builder.elevation import GridSpec  # noqa: E402

GEOREF = {"lat0_deg": 38.2765, "lon0_deg": -0.6880, "alt0_m": 100.0}
GRID = GridSpec.covering((-6, -10), (66, 12), 0.2)


def scene(door=False):
    X, Y = GRID.centers()
    W = (np.abs(Y) <= 3.0) & (X >= -5) & (X <= 65)
    W[(X >= 28) & (X <= 32) & (np.abs(Y) > 0.55)] = False
    W[np.hypot(X - 45, Y - 1.4) <= 0.6] = False
    W |= (Y >= 4.0) & (Y <= 7.0) & (X >= 0) & (X <= 60)
    wall = np.zeros(GRID.shape, bool)
    if door:
        wall = (np.abs(X - 15) <= 0.15) & (np.abs(Y) > 0.55) & (np.abs(Y) <= 3.2)
        W &= ~wall
    geo = ~W                                   # everything not walkable is an obstacle here
    return W, geo, wall


def track():
    """The operator's zig-zag track from (0, 0) to (60, 0): +-1.2 m, 0.25 m off centre through the pinch."""
    x = np.arange(0.0, 60.0001, 0.2)
    y = 1.2 * np.sin(x / 2.0)
    y[(x > 25) & (x < 35)] = 0.25
    blend = (x >= 23) & (x <= 25)
    y[blend] = np.interp(x[blend], [23, 25], [1.2 * math.sin(23 / 2.0), 0.25])
    blend = (x >= 35) & (x <= 37)
    y[blend] = np.interp(x[blend], [35, 37], [0.25, 1.2 * math.sin(37 / 2.0)])
    y[(x > 42) & (x < 48)] = np.minimum(y[(x > 42) & (x < 48)], -0.6)          # south of the island
    return np.c_[x, y, np.zeros(len(x))]


def graph():
    P = track()
    nodes = [{"id": 0, "x": 0.0, "y": 0.0, "z": 0.0, "degree": 1, "kind": "end"},
             {"id": 1, "x": 60.0, "y": float(P[-1, 1]), "z": 0.0, "degree": 1, "kind": "end"}]
    L = float(np.sum(np.hypot(*np.diff(P[:, :2], axis=0).T)))
    edges = [{"id": 0, "u": 0, "v": 1, "points": P, "length_m": L, "width_min_m": 1.1, "width_p10_m": 2.0,
              "slope_p95_deg": 1.0, "driven": True, "inferred": False, "conflict_frac": 0.0, "indoor_frac": 0.0,
              "surface": "paved", "sessions": 1}]
    return {"nodes": nodes, "edges": edges, "georef": GEOREF, "version": "vTEST"}


class TestShape(unittest.TestCase):
    def setUp(self):
        W, geo, _ = scene()
        self.cs = PS.CSpace(GRID, W, geo)
        self.router = RC.GraphRouter(graph())

    def test_shaping_invariants(self):
        r = self.router.plan_via([(0.0, 0.0), (60.0, 0.0)])
        r2 = PS.shape_route(r, self.cs)
        self.assertTrue(r2.shape_info["shaped"], r2.shape_info)
        # ends kept
        self.assertAlmostEqual(r2.x[0], r.x[0], delta=1e-6)
        self.assertAlmostEqual(r2.x[-1], r.x[-1], delta=1e-6)
        # shorter and smoother
        m0, m1 = PS.path_metrics(r.x, r.y, self.cs), PS.path_metrics(r2.x, r2.y, self.cs)
        self.assertLess(m1["length_m"], m0["length_m"] - 2.0)
        self.assertLess(m1["turn_deg_per_10m"], 0.5 * m0["turn_deg_per_10m"])
        # stays in the c-space: every point keeps min(clear_min, the graph route's clearance nearby) - tolerance
        p = PS.merged({})
        Q, _ = PS.resample(np.c_[r2.x, r2.y], 0.05)
        d = self.cs.clear(Q)
        d0 = self.cs.clear(np.c_[r.x, r.y])
        tree_idx = np.argmin(np.hypot(Q[:, None, 0] - r.x[None], Q[:, None, 1] - r.y[None]), axis=1)
        lim = np.array([min(p["clear_min_m"], d0[max(k - 8, 0):k + 9].min()) for k in tree_idx]) - 0.06
        self.assertTrue(np.all(d >= lim), (d - lim).min())
        self.assertGreaterEqual(d.min(), 0.4)                     # never closer than the pinch allows
        # within the band of the graph route
        dev = np.min(np.hypot(Q[:, None, 0] - r.x[None], Q[:, None, 1] - r.y[None]), axis=1)
        self.assertLessEqual(dev.max(), p["band_m"] + 0.2)
        # the pinch: on the free-space centreline (the track was 0.25 m off it)
        pin = (r2.x > 29) & (r2.x < 31)
        self.assertLess(np.abs(r2.y[pin]).max(), 0.12)
        # topology kept: still south of the island
        isl = np.abs(r2.x - 45) < 0.3
        self.assertTrue(np.all(r2.y[isl] < 1.4 - 0.6 - 0.3), r2.y[isl])
        # away from the walls where there is room (preferred clearance), e.g. x = 10 .. 20: |y| <= 3 - 0.7
        wide = (r2.x > 8) & (r2.x < 20)
        self.assertTrue(np.all(np.abs(r2.y[wide]) <= 3.0 - 0.7 + 0.05))

    def test_waypoint_anchor_and_off(self):
        r = self.router.plan_via([(0.0, 0.0), (10.0, 1.2 * math.sin(5.0)), (60.0, 0.0)])
        self.assertEqual(len(r.anchors), 1)
        k = r.anchors[0]
        r2 = PS.shape_route(r, self.cs)
        self.assertTrue(r2.shape_info["shaped"])
        self.assertLess(np.min(np.hypot(r2.x - r.x[k], r2.y - r.y[k])), 0.15)
        off = PS.shape_route(r, self.cs, {"enable": False})
        np.testing.assert_allclose(off.x, r.x)
        self.assertFalse(off.shape_info["shaped"])
        none = PS.shape_route(r, None)
        np.testing.assert_allclose(none.y, r.y)

    def test_narrow_flags_and_corridor(self):
        r2 = PS.shape_route(self.router.plan_via([(0.0, 0.0), (60.0, 0.0)]), self.cs)
        iv = r2.narrow_intervals()
        self.assertTrue(any(a < 28.0 - 1.0 and b > 32.0 + 1.0 for a, b in
                            [(r2.x[r2.index_at(a)], r2.x[r2.index_at(b)]) for a, b in iv]), iv)
        self.assertFalse(r2.narrow[(r2.x > 8) & (r2.x < 20)].any())
        self.assertTrue(r2.narrow_at(r2.s[np.argmin(np.abs(r2.x - 30))]))
        # corridor = walkable connected to the path within max_half + min_half around it; not the strip behind the wall
        g = GridSpec.covering((0, -8), (40, 10), 0.2)
        inner = PS.corridor_interior_grid(self.cs, r2, g, np.eye(4), 0.0, r2.length, 0.75, 4.0)
        X, Y = g.centers()
        self.assertTrue(inner[(np.abs(X - 10) < 0.1) & (np.abs(Y - 2.5) < 0.1)].all())     # walkable, 2-3 m away
        self.assertFalse(inner[(np.abs(X - 10) < 0.1) & (np.abs(Y - 5.5) < 0.1)].any())    # parallel strip: not
        self.assertFalse(inner[(np.abs(X - 30) < 0.1) & (np.abs(Y - 2.0) < 0.1)].any())    # beside the pinch: wall
        gw, data = RC.corridor_wall_grid(r2, (20, 0), 40.0, 0.2, RC.merged({}), 0.0, cs=self.cs)
        Xw, Yw = gw.centers()
        self.assertEqual(int(data[(np.abs(Xw - 10) < 0.1) & (np.abs(Yw - 3.3) < 0.1)].max()), 100)
        self.assertEqual(int(data[(np.abs(Xw - 10) < 0.1) & (np.abs(Yw) < 0.1)].max()), 0)

    def test_door_perpendicular(self):
        W, geo, _ = scene(door=True)
        cs = PS.CSpace(GRID, W, geo)
        door = {"id": "d1", "name": "Puerta", "x": 15.0, "y": 0.0, "heading_deg": 90.0, "width_m": 1.1, "door": "auto",
                "glass": False}
        r = self.router.plan_via([(0.0, 0.0), (60.0, 0.0)])
        r2 = PS.shape_route(r, cs, {}, doors=[door])
        self.assertTrue(r2.shape_info["shaped"], r2.shape_info)
        self.assertEqual(len(r2.doors), 1)
        sd = r2.doors[0]["s"]
        m = np.abs(r2.s - sd) <= 1.2
        self.assertLess(np.abs(r2.y[m]).max(), 0.05)                     # through the doorway centre ...
        self.assertLess(np.abs(np.degrees(r2.yaw[np.abs(r2.s - sd) <= 0.8])).max(), 6.0)   # ... perpendicular
        self.assertTrue(r2.narrow_at(sd))
        # out through the door and back: two passes, both straight through the doorway, however near the turn is
        for x_turn in (22.0, 17.2, 16.4):
            rb = RC.GraphRouter(graph()).plan_via([(5.0, 1.2 * math.sin(2.5)), (x_turn, 0.0), (5.0, 1.2 * math.sin(2.5))])
            r4 = PS.shape_route(rb, cs, {}, doors=[door])
            self.assertEqual([d["pass"] for d in r4.doors], [0, 1], x_turn)
            (fold,) = r4.folds(RC.merged({}))
            self.assertTrue(r4.doors[0]["s"] < fold < r4.doors[1]["s"])
            for d in r4.doors:
                self.assertLess(math.hypot(r4.x[d["index"]] - 15.0, r4.y[d["index"]]), 0.2)
                self.assertTrue(r4.narrow_at(d["s"]))
            # ... also without the doorway's direction
            self.assertEqual(len(PS.shape_route(rb, cs, {}, doors=[dict(door, heading_deg=None)]).doors), 2)
        # turning back in front of the door is one entry, as is a single crossing
        rb = RC.GraphRouter(graph()).plan_via([(5.0, 0.0), (13.8, 0.0), (5.0, 0.0)])
        self.assertEqual(len(PS.shape_route(rb, cs, {}, doors=[door]).doors), 1)
        # a door marked off the walkable ground is not forced
        bad = dict(door, x=15.0, y=2.0)
        r3 = PS.shape_route(r, cs, {}, doors=[bad])
        self.assertFalse(r3.shape_info["doors"][0]["anchored"])

    def test_plan_time_warnings_and_route_geojson(self):
        """UX review 2026-12-03: a door on the route narrower than the robot + 2 x door_width_margin_m is reported when
        the route is planned (message, feedback "warnings", route GeoJSON "warnings" / doors[].too_narrow), with its
        name and width; the narrow stretches carry their smallest free width; driven <= route length once shaped
        (before: the graph edges' length_m, "route 355 m (driven 391)")."""
        W, geo, _ = scene(door=True)
        enu = self.router.enu
        for width, bad in ((1.1, False), (0.72, True)):
            door = {"id": "d1", "name": "Entrada", "x": 15.0, "y": 0.0, "heading_deg": 90.0, "width_m": width,
                    "door": "auto", "glass": False}
            m = M.Mission(RC.GraphRouter(graph()), {}, log=lambda s: None)
            m.set_cspace(PS.CSpace(GRID, W, geo), [door])
            ok, msg, r = m.start(0.0, {"mode": "via", "points": [(60.0, 0.0)]}, robot_xy=(0.0, 0.0))
            self.assertTrue(ok, msg)
            need = m.rp["robot_width_m"] + 2 * m.p["door_width_margin_m"]
            pr = r.geojson(enu)["features"][0]["properties"]
            d = pr["doors"][0]
            self.assertEqual((d["name"], d["width_m"], d["too_narrow"]), ("Entrada", width, bad))
            self.assertAlmostEqual(d["need_m"], need, places=2)
            self.assertEqual(len(d["latlon"]), 2)
            self.assertEqual(bool(pr["warnings"]), bad)
            self.assertEqual(m.feedback()["warnings"], pr["warnings"])
            self.assertEqual("warning: door «Entrada» is 0.72 m wide" in msg, bad, msg)
            if bad:
                self.assertEqual(pr["warnings"][0]["kind"], "door_narrow")
            # the pinch (1.1 m wide at x 28 .. 32) and the doorway are narrow stretches with their free width
            ns = pr["narrow_stretches"]
            self.assertEqual(len(ns), len(pr["narrow_m"]))
            pinch = [q for q in ns if q["s0_m"] < r.s[np.argmin(np.abs(r.x - 30))] < q["s1_m"]]
            self.assertEqual(len(pinch), 1, ns)
            self.assertAlmostEqual(pinch[0]["free_width_min_m"], 1.1, delta=0.25)
            self.assertTrue(all(len(q["latlon0"]) == 2 and len(q["latlon1"]) == 2 for q in ns))
            # shaped: shorter than the zig-zag edge, driven measured along it
            self.assertTrue(r.shape_info["shaped"])
            self.assertLess(r.length, self.router.edges[0]["length_m"] - 2.0)
            self.assertLessEqual(r.driven_length(), r.length + 1e-6)
            self.assertLessEqual(pr["driven_length_m"], pr["length_m"])


class TestIntrusions(unittest.TestCase):
    def test_box_against_the_wall(self):
        """Narrow passage 1.2 m wide (side extents 0.6 m): its walls do not block it, a box standing against a wall
        and protruding 0.3 m into the free space does (the static-explanation rule with +0.2 m tolerance missed such a
        box: sim lab corridor L3, 2026-12-03); a live wall shifted by less than narrow_intrude_m (localization, the odom
        lattice) does not."""
        x = np.arange(0.0, 12.0, 0.25)
        r = RC.Route(x, np.zeros_like(x), np.zeros_like(x), np.zeros_like(x), np.full(len(x), 1.2), [])
        r.side_l = np.full(len(x), 0.6)
        r.side_r = np.full(len(x), 0.6)
        live = Live()
        X, Y = live.grid.centers()
        p = RC.merged({})
        walls = (np.abs(Y) > 0.65) & (np.abs(Y) < 1.0) & (X > 0) & (X < 12)
        live.lethal[:] = walls
        b, n = RC.intrusions_in_sweep(r, 1.0, 10.0, live.obs(0.0), p, -0.08, M.MISSION_DEFAULTS["narrow_intrude_m"])
        self.assertIsNone(b)
        live.lethal[(np.abs(X - 6.0) < 0.15) & (Y > 0.25) & (Y < 0.65)] = True          # box against the left wall
        b, n = RC.intrusions_in_sweep(r, 1.0, 10.0, live.obs(0.0), p, -0.08, M.MISSION_DEFAULTS["narrow_intrude_m"])
        self.assertIsNotNone(b)
        self.assertAlmostEqual(b, 6.0 - 0.495, delta=0.4)
        live.lethal[:] = walls | ((np.abs(Y) > 0.55) & (np.abs(Y) < 0.7) & (X > 0) & (X < 12))   # walls 0.1 m in
        b, n = RC.intrusions_in_sweep(r, 1.0, 10.0, live.obs(0.0), p, -0.08, M.MISSION_DEFAULTS["narrow_intrude_m"])
        self.assertIsNone(b)


    def test_narrow_edge_no_crash_and_internal_error(self):
        """A narrow pose within narrow_at's 0.13 m tolerance just past the look-ahead must not raise (zero-size .min():
        the action callback died, 2026-12-03, testing agent's report / sim R2 / R3); a tick exception ends the route
        FAILED with code internal_error (route_manager_node catches it)."""
        m = M.Mission(RC.GraphRouter(graph()), {}, log=lambda s_: None)
        x = np.arange(0.0, 12.0, 0.25)
        r = RC.Route(x, np.zeros_like(x), np.zeros_like(x), np.zeros_like(x), np.full(len(x), 1.2), [])
        r.narrow[np.argmin(np.abs(r.s - 6.1))] = True                  # 0.1 m past s + block_check_m (6 m)
        m.route, m.tracker = r, RC.RouteTracker(r)
        live = Live()
        self.assertIsNone(m._narrow_blocked(0.0, live.obs(0.0), None))
        ok, msg, _ = m.start(0.0, {"mode": "via", "points": [(60.0, 0.0)]}, robot_xy=(0.0, 0.0))
        cmds = m.fail_internal(1.0, "ValueError: test")
        self.assertEqual((m.state, m.code), (M.FAILED, "internal_error"))
        self.assertIn(("stop",), cmds)
        self.assertTrue(any(c[0] == "done" for c in cmds))
        self.assertEqual(m.fail_internal(2.0, "again"), [])


class Robot(object):
    """Kinematic stand-in: moves along the mission's route at its speed limit while the mission is active."""

    def __init__(self, m):
        self.m = m
        self.s = 0.0
        self.moving = False

    def pose(self):
        r = self.m.route
        k = r.index_at(self.s)
        return (float(r.x[k]), float(r.y[k]), float(r.yaw[k]))

    def step(self, cmds, dt):
        for c in cmds:
            if c[0] == "stop":
                self.moving = False
            elif c[0] == "send_path":
                self.moving = True
        if self.moving and self.m.state in M.ACTIVE:
            self.s = min(self.s + self.m.speed * dt, self.m.route.length)


class Live(object):
    def __init__(self):
        self.grid = GridSpec.covering((-5, -6), (65, 8), 0.2)
        self.lethal = np.zeros(self.grid.shape, bool)
        self.unknown = np.zeros(self.grid.shape, bool)

    def obs(self, t):
        return {"grid": self.grid, "lethal": self.lethal, "unknown": self.unknown, "T_grid_map": np.eye(4), "t": t}


class TestNarrowDoors(unittest.TestCase):
    def mission(self, door=None, params=None):
        W, geo, wall = scene(door=door is not None)
        cs = PS.CSpace(GRID, W, geo)
        m = M.Mission(RC.GraphRouter(graph()), dict({"blocked_wait_s": 3.0, "near_speed": 0.0}, **(params or {})),
                      log=self.logs.append)
        m.set_cspace(cs, door if isinstance(door, list) else [door] if door else [])
        m.set_static_obstacles(GRID, geo, geo)            # the walls are the static map's obstacles
        self.live = Live()
        Xl, Yl = self.live.grid.centers()
        i, j, ok = GRID.index(np.c_[Xl.ravel(), Yl.ravel()])
        st = np.zeros(len(ok), bool)
        st[ok] = (wall | ((~W) & (np.abs(GRID.centers()[1]) <= 3.4)))[j[ok], i[ok]]
        self.live.lethal[:] = st.reshape(self.live.grid.shape)
        return m

    def setUp(self):
        self.logs = []

    def drive(self, m, rob, t0, t1, dt=0.2, presses=0, until=None):
        cmds_all, t = [], t0
        while t < t1 - 1e-9:
            obs = {"pose": rob.pose(), "pose_t": t, "loc_status": "OK", "loc_t": t, "joy": False,
                   "ctrl": {"state": "active"}, "ctrl_new": False, "live": self.live.obs(t),
                   "deadman_presses": presses}
            cmds = m.tick(t, obs)
            rob.step(cmds, dt)
            cmds_all += cmds
            t += dt
            if until is not None and until(m):
                break
        return cmds_all, t

    def test_narrow_speed_and_controller(self):
        m = self.mission()
        ok, msg, route = m.start(0.0, {"mode": "via", "points": [(60.0, 0.0)]}, robot_xy=(0.0, 0.0))
        self.assertTrue(ok, msg)
        rob = Robot(m)
        speeds, tags = [], []
        t = 0.0
        while t < 400 and m.state not in M.TERMINAL:
            cmds, t = self.drive(m, rob, t, t + 0.2)
            x = rob.pose()[0]
            speeds.append((x, m.speed, m.state, m.feedback()["narrow"]))
            tags += [(x, c[2]) for c in cmds if c[0] == "send_path"]
        self.assertEqual(m.state, M.SUCCEEDED, self.logs[-5:])
        inside = [v for x, v, st, nar in speeds if 29.0 < x < 31.0 and st in M.ACTIVE]
        outside = [v for x, v, st, nar in speeds if 10.0 < x < 20.0 and st in M.ACTIVE]
        self.assertTrue(inside and all(0.15 <= v <= 0.25 for v in inside), inside)
        self.assertTrue(outside and max(outside) >= 0.45, outside)
        self.assertTrue(any(tag == "narrow" and 20 < x < 30 for x, tag in tags), tags)
        self.assertTrue(any(tag == "route" and x > 32 for x, tag in tags), tags)
        # the speed scales with the side gap: the pinch (1.1 m wide: 0.215 m) is slower than a 1.3 m passage
        p = m.p
        self.assertAlmostEqual(min(inside), p["narrow_speed_min"] + (min(0.55 - 0.335, 0.3) - 0.05) / 0.25 * 0.1,
                               delta=0.04)

    def test_narrow_blocked_no_detour(self):
        m = self.mission()
        m.start(0.0, {"mode": "via", "points": [(60.0, 0.0)]}, robot_xy=(22.0, 0.0))
        rob = Robot(m)
        rob.s = route_s(m.route, 22.0)
        X, Y = self.live.grid.centers()
        box = (np.abs(X - 30.0) < 0.15) & (np.abs(Y - 0.42) < 0.12)        # a box in the pinch, against a wall
        self.live.lethal[box] = True
        cmds, t = self.drive(m, rob, 0.0, 30.0, until=lambda mm: mm.state == M.BLOCKED)
        self.assertEqual(m.state, M.BLOCKED, self.logs[-4:])
        self.assertTrue(m.feedback()["block_narrow"])
        self.assertFalse(any("detour of" in s and "narrow" not in s for s in self.logs), self.logs)
        self.assertLess(rob.pose()[0], 30.0 - 0.6)
        # cleared: goes on
        self.live.lethal[box] = False
        cmds, t = self.drive(m, rob, t, t + 2.0)
        self.assertIn(m.state, M.ACTIVE)
        # outside narrow passages a box beside the path is detoured as before
        m2 = self.mission()
        m2.start(0.0, {"mode": "via", "points": [(60.0, 0.0)]}, robot_xy=(5.0, 1.2 * math.sin(2.5)))
        rob2 = Robot(m2)
        rob2.s = route_s(m2.route, 5.0)
        k = m2.route.index_at(rob2.s + 4.0)
        bx, by = m2.route.x[k], m2.route.y[k]
        self.live.lethal[np.hypot(X - bx, Y - by) < 0.3] = True
        self.drive(m2, rob2, 0.0, 3.0)
        self.assertTrue(any("detour of" in s for s in self.logs), self.logs[-5:])

    def test_object_under_the_route_is_no_passage(self):
        """The route over a known 0.8 m object in the open (a path graph edge across it, day route 2026-12-05 on v0006): not a
        narrow passage, so the detour uses the whole corridor; the same object inside the pinch stays one."""
        X, Y = GRID.centers()
        for x0, narrow in ((12.0, False), (30.0, True)):
            W, geo, _ = scene()
            obj = (np.hypot(X - x0, Y) <= 0.45) | ((X >= 28) & (X <= 32) & (np.abs(Y) > 0.45))       # (pinch: 1.1 m)
            cs = PS.CSpace(GRID, W & ~obj, geo | obj)
            m = M.Mission(RC.GraphRouter(graph()), {"near_speed": 0.0}, log=self.logs.append, shape_params={"enable": False})
            m.set_cspace(cs, [])
            m.set_static_obstacles(GRID, cs.lethal, cs.lethal)
            x = np.arange(x0 - 8.0, x0 + 8.0, 0.25)
            r = PS.annotate(RC.Route(x, 0 * x, 0 * x, 0 * x, np.full(len(x), 4.0), []), cs, m.shp)
            self.assertEqual(r.narrow_at(7.0, 9.0), narrow)
            m.route, m.tracker, m.state = r, RC.RouteTracker(r), M.FOLLOWING
            live = {"grid": GRID, "lethal": cs.lethal, "unknown": np.zeros(GRID.shape, bool), "T_grid_map": np.eye(4), "t": 0.0}
            blk, _ = RC.first_blocked(r, 2.5, GRID, cs.lethal, np.eye(4), m.rp)
            self.assertIsNotNone(blk)
            res = m._try_detour(0.0, 2.5, (x0 - 5.5, 0.0, 0.0), blk, live, r.narrow_at(2.5, blk))
            self.assertEqual(res[0] is None, narrow, res[1])

    def door_run(self, door, open_at=None, confirm_at=None, press_at=None, t_end=250.0, stop_when=None, blur=0.0):
        m = self.mission(door=door)
        ok, msg, _ = m.start(0.0, {"mode": "via", "points": [(40.0, 0.0)]}, robot_xy=(5.0, 1.2 * math.sin(2.5)))
        self.assertTrue(ok, msg)
        rob = Robot(m)
        rob.s = route_s(m.route, 5.0)
        X, Y = self.live.grid.centers()
        leaf = (X >= 15.0 - 0.15 - blur) & (X <= 15.15) & (np.abs(Y) <= 0.55)     # blur: live cells before the line
        if not door.get("glass"):
            self.live.lethal[leaf] = True                               # closed, seen by the LiDAR
        hist, t = [], 0.0
        while t < t_end and m.state not in M.TERMINAL:
            if open_at is not None and t >= open_at:
                self.live.lethal[leaf] = False
            if confirm_at is not None and t >= confirm_at and m.state == M.DOOR_WAIT:
                self.assertTrue(m.door_confirm(t))
                confirm_at = None
            pr = 1 if press_at is not None and t >= press_at else 0
            cmds, t = self.drive(m, rob, t, t + 0.2, presses=pr)
            hist.append((round(t, 1), m.state, rob.pose()[0], m.speed, m.feedback()["door"]))
            if stop_when and stop_when(m):
                break
        return m, rob, hist

    def test_door_auto_opens(self):
        door = {"id": "d1", "name": "Puerta A", "x": 15.0, "y": 0.0, "heading_deg": 90.0, "width_m": 1.1,
                "door": "auto", "glass": False}
        m, rob, hist = self.door_run(door, open_at=40.0)
        states = [h[1] for h in hist]
        self.assertIn(M.DOOR_WAIT, states)
        self.assertIn(M.DOOR_CROSS, states)
        self.assertEqual(m.state, M.SUCCEEDED, self.logs[-6:])
        self.assertNotIn(M.DETOUR, states)
        self.assertNotIn(M.BLOCKED, states)
        wait = [h for h in hist if h[1] == M.DOOR_WAIT]
        x_stop = wait[0][2]
        self.assertTrue(15.0 - 0.495 - 1.2 - 0.35 <= x_stop <= 15.0 - 0.495 - 1.2 + 0.15, x_stop)
        self.assertTrue(all(abs(h[2] - x_stop) < 0.05 for h in wait))          # stays stopped while closed
        t_cross = [h[0] for h in hist if h[1] == M.DOOR_CROSS][0]
        self.assertTrue(40.0 + 1.0 <= t_cross <= 40.0 + 1.6, t_cross)
        self.assertTrue(all(h[3] <= 0.25 + 1e-6 for h in hist if h[1] == M.DOOR_CROSS))
        fb = [h[4] for h in hist if h[1] == M.DOOR_WAIT][-1]
        self.assertEqual(fb["name"], "Puerta A")
        self.assertEqual(fb["phase"], "wait")
        self.assertFalse(fb["timeout"])
        # the closed leaf's live cells blurred 0.45 m towards the robot (live layer cells, odom lattice): still the door
        # (before 2026-12-03 13:30 the narrow-passage check stopped the robot metres before it: sim c7 D1)
        self.logs = []
        m, rob, hist = self.door_run(door, open_at=40.0, blur=0.45)
        states = [h[1] for h in hist]
        self.assertNotIn(M.BLOCKED, states, self.logs[-6:])
        self.assertIn(M.DOOR_WAIT, states)
        self.assertEqual(m.state, M.SUCCEEDED, self.logs[-6:])
        t_cross = [h[0] for h in hist if h[1] == M.DOOR_CROSS][0]
        self.assertTrue(40.0 + 1.0 <= t_cross <= 40.0 + 1.6, t_cross)                # not before it opened
        # never opens: timeout flag for the GUI, the robot keeps waiting
        self.logs = []
        m, rob, hist = self.door_run(door, open_at=None, t_end=70.0)
        self.assertEqual(m.state, M.DOOR_WAIT)
        self.assertTrue(m.feedback()["door"]["timeout"])
        self.assertTrue(any("not open after" in s for s in self.logs) or "not open after" in m.message)

    def automatic_doors(self, doors, points, t_end=900.0):
        """A run with automatic doors that open 2 s after the robot comes within 3 m and close 2 s after it leaves; glass
        ones are never seen. Returns (mission, states, waits per door line, lines crossed while closed)."""
        m = self.mission(door=doors)
        ok, msg, _ = m.start(0.0, {"mode": "via", "points": points}, robot_xy=(5.0, 1.2 * math.sin(2.5)))
        self.assertTrue(ok, msg)
        rob, (X, Y) = Robot(m), self.live.grid.centers()
        base = self.live.lethal.copy()
        st = [{"open": False, "t": None} for _ in doors]
        states, waits, broken, t = [], [], [], 0.0
        while t < t_end and m.state not in M.TERMINAL:
            x = rob.pose()[0]
            self.live.lethal[:] = base
            for d, q in zip(doors, st):
                if (abs(x - d["x"]) <= 3.0) == q["open"]:
                    q["t"] = None
                else:
                    q["t"] = t if q["t"] is None else q["t"]
                    if t - q["t"] >= 2.0:
                        q["open"], q["t"] = not q["open"], None
                if not q["open"]:
                    if abs(x - d["x"]) < 0.495:
                        broken.append((round(t, 1), d["name"]))
                    if not d["glass"]:
                        self.live.lethal[(np.abs(X - d["x"]) <= 0.15) & (np.abs(Y) <= 3.0)] = True
            _, t = self.drive(m, rob, t, t + 0.2)
            if m.state == M.DOOR_WAIT and (not states or states[-1] != M.DOOR_WAIT):
                waits.append((m.feedback()["door"] or {}).get("name"))
            states.append(m.state)
        return m, states, waits, broken

    def test_door_out_and_back(self):
        """Out through an automatic door and back: the robot stops and waits on both passes (before 2026-12-07 only on
        one: on the other it relied on the door opening in time, and closed glass is never seen)."""
        for glass in (True, False):
            door = {"id": "d1", "name": "A", "x": 15.0, "y": 0.0, "heading_deg": 90.0, "width_m": 1.1, "door": "auto",
                    "glass": glass}
            for x_turn in (22.0, 16.6):
                m, states, waits, broken = self.automatic_doors([door], [(x_turn, 0.0), (6.0, 0.0)])
                self.assertEqual((m.state, broken), (M.SUCCEEDED, []), self.logs[-6:])
                self.assertEqual(waits, ["A", "A"])
                self.assertNotIn(M.BLOCKED, states)

    def test_two_doors_in_a_row(self):
        """A vestibule: the second door, seen closed 5 m ahead while crossing the first, is not a blockage."""
        doors = [{"id": "d%d" % k, "name": n, "x": x, "y": 0.0, "heading_deg": 90.0, "width_m": 1.1, "door": "auto",
                  "glass": False} for k, (n, x) in enumerate((("A", 15.0), ("B", 20.4)))]
        m, states, waits, broken = self.automatic_doors(doors, [(26.0, 0.0), (6.0, 0.0)])
        self.assertEqual((m.state, broken), (M.SUCCEEDED, []), self.logs[-6:])
        self.assertEqual(waits, ["A", "B", "B", "A"])
        self.assertFalse({M.BLOCKED, M.DETOUR} & set(states), self.logs[-8:])

    def test_door_glass(self):
        # automatic glass door (invisible when closed): crosses only after door_glass_wait_s
        door = {"id": "g1", "name": "Cristal", "x": 15.0, "y": 0.0, "heading_deg": 90.0, "width_m": 1.1,
                "door": "auto", "glass": True}
        m, rob, hist = self.door_run(door, stop_when=lambda mm: mm.state == M.DOOR_CROSS)
        wait = [h for h in hist if h[1] == M.DOOR_WAIT]
        self.assertTrue(wait)
        self.assertEqual(m.state, M.DOOR_CROSS)
        self.assertGreaterEqual(hist[-1][0] - wait[0][0], m.p["door_glass_wait_s"] - 0.3)
        # manual glass door: needs the operator (GUI confirm), else waits for ever
        door2 = dict(door, id="g2", door="manual")
        m, rob, hist = self.door_run(door2, t_end=40.0)
        self.assertEqual(m.state, M.DOOR_WAIT)
        self.assertTrue(m.feedback()["door"]["needs_confirm"])
        m, rob, hist = self.door_run(door2, confirm_at=20.0, stop_when=lambda mm: mm.state == M.DOOR_CROSS)
        self.assertEqual(m.state, M.DOOR_CROSS)
        self.assertEqual(m._door_state(door2)["confirmed"], "gui")
        # ... or a fresh dead-man press
        m, rob, hist = self.door_run(dict(door2, id="g3"), press_at=35.0, stop_when=lambda mm: mm.state == M.DOOR_CROSS)
        self.assertEqual(m.state, M.DOOR_CROSS)
        self.assertEqual(m._door_state(dict(door2, id="g3"))["confirmed"], "joystick")
        self.assertFalse(M.Mission(RC.GraphRouter(graph())).door_confirm(0.0))


class TestEscapeAndNarrowWindow(unittest.TestCase):
    """Predeploy sim on v0005 (2026-12-03): the path graph's skeleton across a small step cluster in an open plaza
    (seed 106: the band kept the path on it, the robot never left the start) and two obstacles staggered on either side
    of the track (seed 105: no narrow-passage mode, TEB oscillated between them). An open walkable plaza |y| <= 4 m and
    a straight graph route along y = 0."""

    def plaza(self, obstacle=None, lethal_extra=None):
        X, Y = GRID.centers()
        W = (np.abs(Y) <= 4.0) & (X >= -5) & (X <= 65)
        if obstacle is not None:
            W &= ~obstacle(X, Y)
        geo = ~W
        leth = geo if lethal_extra is None else (geo | lethal_extra(X, Y))
        return PS.CSpace(GRID, W, geo, lethal=leth)

    def straight(self):
        g = graph()
        x = np.arange(0.0, 60.0001, 0.2)
        g["edges"][0].update(points=np.c_[x, np.zeros(len(x)), np.zeros(len(x))], length_m=60.0)
        g["nodes"][1].update(y=0.0)
        return RC.GraphRouter(g).plan_via([(0.0, 0.0), (60.0, 0.0)])

    def test_escape_off_a_small_obstacle(self):
        def cluster(X, Y):
            return (np.abs(X - 20.0) <= 0.4) & (np.abs(Y) <= 0.2)
        r2 = PS.shape_route(self.straight(), self.plaza(cluster))
        self.assertTrue(r2.shape_info["shaped"], r2.shape_info)
        self.assertEqual(r2.shape_info["escaped"], 1)
        X, Y = GRID.centers()
        C = np.c_[X[cluster(X, Y)], Y[cluster(X, Y)]]
        d = np.min(np.hypot(r2.x[:, None] - C[None, :, 0], r2.y[:, None] - C[None, :, 1]), axis=1)
        self.assertGreaterEqual(d.min(), PS.SHAPE_DEFAULTS["lethal_keep_m"] - 0.06)    # the footprint clears it
        self.assertLess(np.abs(r2.y).max(), 1.5)                                       # a small side step only
        blk, n = RC.first_blocked(r2, 0.0, GRID, cluster(X, Y), np.eye(4), RC.merged({"block_check_m": 60.0}))
        self.assertIsNone(blk, n)                  # (before: blocked 19.5 m ahead, the route ran over the cluster)
        self.assertFalse(r2.narrow[np.abs(r2.x - 20.0) < 3.0].any())

    def test_no_escape_through_a_doorway_threshold(self):
        # a wall across the plaza at x = 20 with a 1.0 m doorway and a lethal threshold (driven: walkable) in it: no
        # side step clears it, so the route keeps crossing the doorway
        def wall(X, Y):
            return (np.abs(X - 20.0) <= 0.15) & (np.abs(Y) > 0.5)

        def threshold(X, Y):
            return (np.abs(X - 20.0) <= 0.1) & (np.abs(Y) <= 0.5)
        r2 = PS.shape_route(self.straight(), self.plaza(wall, threshold))
        self.assertTrue(r2.shape_info["shaped"], r2.shape_info)
        self.assertEqual(r2.shape_info["escaped"], 0)
        self.assertLess(abs(r2.y[np.argmin(np.abs(r2.x - 20.0))]), 0.2)

    def test_staggered_obstacles_are_a_narrow_passage(self):
        # a post (0.4 x 0.2 m) 0.7 m left at x = 29.8 .. 30.2, another 0.5 m right at x = 30.8 .. 31.2: never both at
        # one pose (per pose the free width is >= 2.4 m), but the robot body (0.99 m) is flanked by both at once: free
        # width ~1.0 m
        def cells(X, Y):
            return (((np.abs(X - 30.0) < 0.2) & (np.abs(Y - 0.7) < 0.05)) |
                    ((np.abs(X - 31.0) < 0.2) & (np.abs(Y + 0.5) < 0.05)))
        cs = self.plaza(cells)
        r = PS.annotate(self.straight(), cs)
        k = np.flatnonzero(np.abs(r.x - 30.5) < 1.0)
        self.assertGreater(float(np.min(r.side_l[k] + r.side_r[k])), 2.0)        # per pose: wide
        self.assertTrue(r.narrow_core[np.abs(r.x - 30.5) < 0.2].all())           # windowed: a passage
        self.assertFalse(r.narrow_core[np.abs(r.x - 30.5) > 2.0].any())
        r = PS.annotate(self.straight(), cs, {"narrow_window_m": 0.0})          # the per-pose rule (before)
        self.assertFalse(r.narrow_core.any())

    def test_band_keeps_off_static_obstacles(self):
        """Single-cell posts near a zig-zag graph route in the open plaza: wherever the shaped path goes, every point
        (dense, 5 cm) keeps lethal_keep_m from them, or the graph route's own distance nearby if less (- 6 cm), and the
        route is still smoothed. (The v0005 case this guards, a coarse 1 m chord interpolated to every pose 0.31 m from a
        lethal cell after the escape (predeploy sim seed 106 re-run, TEB "trajectory is not feasible"), needs that map's
        geometry.)"""
        rng = np.random.RandomState(3)
        posts = [(x + rng.uniform(-0.5, 0.5), rng.choice([-1.0, 1.0]) * rng.uniform(0.6, 1.4))
                 for x in np.arange(4.0, 57.0, 4.0)]

        def cells(X, Y):
            m = np.zeros(X.shape, bool)
            for px, py in posts:
                m |= (np.abs(X - px) < 0.1) & (np.abs(Y - py) < 0.1)
            return m
        cs = self.plaza(cells)
        r = RC.GraphRouter(graph()).plan_via([(0.0, 0.0), (60.0, 0.0)])
        r2 = PS.shape_route(r, cs)
        self.assertTrue(r2.shape_info["shaped"], r2.shape_info)
        lk = PS.SHAPE_DEFAULTS["lethal_keep_m"]
        G, _ = PS.resample(np.c_[r.x, r.y], 0.05)
        ref = PS._running_min(np.minimum(lk, cs._bilinear(cs.Dl, G)), 20)
        Q, _ = PS.resample(np.c_[r2.x, r2.y], 0.05)
        k = np.argmin(np.hypot(Q[:, None, 0] - G[None, :, 0], Q[:, None, 1] - G[None, :, 1]), axis=1)
        gap = cs._bilinear(cs.Dl, Q) - (ref[k] - 0.06)
        self.assertGreaterEqual(gap.min(), 0.0, Q[np.argmin(gap)])
        m0 = PS.path_metrics(r.x, r.y, cs)
        m1 = PS.path_metrics(r2.x, r2.y, cs)
        self.assertLess(m1["turn_deg_per_10m"], 0.4 * m0["turn_deg_per_10m"])      # still smoothed


class TestNarrowPlaces(unittest.TestCase):
    """The autonomy keeps out of places with less free width than min_free_width_m (0.95 m). Paths 3 m wide between walls:
    the direct one along y = 0 (nodes at x = 0, 20, 40, 60) and, from x = 20 to x = 40, others at the given y."""
    DOOR = {"id": "d1", "name": "Puerta", "x": 30.0, "y": 0.0, "heading_deg": 90.0, "width_m": 0.8, "door": "auto",
            "glass": False}

    def setUp(self):
        self.logs = []

    def mission(self, pinches=((30.0, 0.0, 0.8),), others=(14.0,), marked=(), driven=False, unknown=False, **params):
        """pinches: (x, y, free width), walls 0.6 m long that leave only that width; unknown: of unknown ground."""
        N = {0: (0.0, 0.0), 1: (20.0, 0.0), 2: (40.0, 0.0), 3: (60.0, 0.0)}
        E = [(0, 1, [N[0], N[1]]), (1, 2, [N[1], N[2]]), (2, 3, [N[2], N[3]])] + \
            [(1, 2, [N[1], (20.0, y), (40.0, y), N[2]]) for y in others]
        grid = GridSpec.covering((-6, -6), (66, max(others or (0.0,)) + 6), 0.1)
        X, Y = grid.centers()
        walk, track, edges = np.zeros(grid.shape, bool), np.zeros(grid.shape, bool), []
        for k, (u, v, Q) in enumerate(E):
            P = PS.resample(np.array(Q), 0.5)[0]
            for (x0, y0), (x1, y1) in zip(Q[:-1], Q[1:]):
                for mask, h in ((walk, 1.5), (track, 0.2)):
                    mask |= (X > min(x0, x1) - h) & (X < max(x0, x1) + h) & (Y > min(y0, y1) - h) & (Y < max(y0, y1) + h)
            L = float(PS.arclen(P)[-1])
            edges.append({"id": k, "u": u, "v": v, "points": np.c_[P, np.zeros(len(P))], "length_m": L,
                          "width_min_m": 2.0, "width_p10_m": 3.0, "slope_p95_deg": 0.0, "driven": True,
                          "inferred": False, "conflict_frac": 0.0, "indoor_frac": 0.0, "surface": "paved", "sessions": 1})
        pinch = np.zeros(grid.shape, bool)
        for x, y, w in pinches:
            pinch |= (np.abs(X - x) < 0.3) & (np.abs(Y - y) > w / 2) & (np.abs(Y - y) < 1.6)
        # the layers of a map version; `driven`: the robot drove over the walls of the pinches
        L = {"cls": np.where(walk, T.FREE, T.LETHAL).astype(np.uint8),
             "surface": np.where(walk, T.SURF_PAVED, 0).astype(np.uint8),
             "reasons": np.where(walk, 0, T.R_OBSTACLE).astype(np.uint16),
             "driven": (track | (pinch & driven)).astype(np.uint8)}
        L["cls"][pinch] = T.UNKNOWN if unknown else T.LETHAL
        L["reasons"][pinch] = 0 if unknown else T.R_OBSTACLE
        nodes = [{"id": k, "x": q[0], "y": q[1], "z": 0.0, "degree": 2, "kind": "node"} for k, q in N.items()]
        m = M.Mission(RC.GraphRouter({"nodes": nodes, "edges": edges, "georef": GEOREF, "version": "vTEST"}),
                      dict({"blocked_wait_s": 2.0, "near_speed": 0.0, "resume_ok_s": 0.4}, **params), log=self.logs.append)
        m.set_cspace(PS.CSpace.from_layers(grid, L, m.shp), list(marked))
        leth = (L["cls"] == T.LETHAL) & ~(L["driven"] > 0)
        m.set_static_obstacles(grid, leth, leth)
        self.live = Live()                                             # 0.2 m cells
        self.live.grid = GridSpec(grid.x0, grid.y0, 0.2, grid.nx // 2, grid.ny // 2)
        self.live.lethal = leth[:grid.ny // 2 * 2, :grid.nx // 2 * 2].reshape(grid.ny // 2, 2, -1, 2).any((1, 3))
        self.live.unknown = np.zeros(self.live.grid.shape, bool)
        return m

    def plan(self, m, goal=(60.0, 0.0), start=(0.0, 0.0)):
        ok, msg, r = m.start(0.0, {"mode": "via", "points": [goal]}, robot_xy=start)
        self.assertTrue(ok, msg)
        self.assertEqual(m.feedback()["warnings"], r.geojson(m.router.enu)["features"][0]["properties"]["warnings"])
        self.rob, self.t, self.presses = Robot(m), 0.0, 0
        return r, msg

    def drive(self, m, secs, until=None, joy=0.0):
        """Ticks for secs or until until(m); joy: the operator drives the robot along the route at that speed."""
        t1 = self.t + secs
        while self.t < t1 and not (until is not None and until(m)):
            if joy:
                self.rob.s = min(self.rob.s + joy * 0.2, m.route.length)
            obs = {"pose": self.rob.pose(), "pose_t": self.t, "loc_status": "OK", "loc_t": self.t, "joy": bool(joy),
                   "ctrl": {"state": "active"}, "ctrl_new": False, "live": self.live.obs(self.t),
                   "deadman_presses": self.presses}
            self.rob.step(m.tick(self.t, obs), 0.2)
            self.t += 0.2

    def cross(self, m, to_s):
        """A joystick takeover up to arc length to_s, then a fresh dead-man press."""
        self.drive(m, 200.0, until=lambda m_: self.rob.s >= to_s, joy=0.5)
        self.assertEqual(m.state, M.OVERRIDE)
        self.drive(m, 0.6)
        self.assertEqual((m.state, m.paused_by), (M.PAUSED, "joystick"))
        self.presses += 1
        self.drive(m, 1.0)

    def assert_waits(self, m, width, text):
        """The robot comes to the place ahead and waits before it, with the words of the plan."""
        q = m._narrow_next(self.rob.s)
        self.drive(m, 400.0, until=lambda m_: m_.state in (M.BLOCKED,) + M.TERMINAL)
        fb = m.feedback()
        self.assertEqual((m.state, fb["no_alternative"], fb["message"]), (M.BLOCKED, "narrow_place", text), self.logs[-4:])
        self.assertAlmostEqual(fb["narrow_place"]["width_m"], width, delta=0.11)
        gap = q["s"] - m.tracker.s - m.rp["robot_length_m"] / 2.0
        self.assertTrue(m.p["door_stop_m"] - 0.2 <= gap <= m.p["door_stop_m"] + 0.15, gap)      # as at a door
        n = len(self.logs)
        self.drive(m, 30.0)                                  # no re-route, no detour, no end: it waits
        self.assertEqual((m.state, m.reroutes, self.logs[n:]), (M.BLOCKED, 0, []))

    def test_goes_round_without_asking(self):
        m = self.mission()
        r, msg = self.plan(m)
        self.assertEqual(r.edges(), [0, 3, 2])
        (w,) = m.warnings
        self.assertEqual((w["kind"], w["need_m"]), ("narrow_round", 0.95))
        self.assertAlmostEqual(w["width_m"], 0.8, delta=0.11)
        self.assertAlmostEqual(w["direct_m"], 60.0, delta=0.5)
        self.assertAlmostEqual(w["length_m"], r.length, delta=0.1)
        self.assertIn("; warning: goes round a narrow place %.2f m wide: %.0f m instead of 60 m" % (
            w["width_m"], r.length), msg)
        self.drive(m, 600.0, until=lambda m_: m_.state in (M.BLOCKED,) + M.TERMINAL)
        self.assertEqual(m.state, M.SUCCEEDED, self.logs[-4:])
        # 0: off; a passage over the limit; walls of unknown ground; walls on cells the robot drove: the direct route
        for kw in ({"min_free_width_m": 0.0}, {"pinches": ((30.0, 0.0, 1.2),)}, {"unknown": True}, {"driven": True}):
            m = self.mission(**kw)
            r, msg = self.plan(m)
            self.assertEqual((r.edges(), m.warnings), ([0, 1, 2], []), kw)

    def test_stops_before_it_when_there_is_no_way_round(self):
        # no other path, or one longer than a re-route taken without the operator
        for kw in ({"others": ()}, {"reroute_max_factor": 1.1, "reroute_max_extra_m": 10.0}):
            m = self.mission(**kw)
            r, msg = self.plan(m)
            self.assertEqual(r.edges(), [0, 1, 2], kw)
            (w,) = m.warnings
            self.assertEqual((w["kind"], w["at"]), ("narrow_place", None))
            self.assertAlmostEqual(w["s_m"], 29.7, delta=0.4)
            text = "narrow place %.2f m wide at 30 m: cross it with the joystick" % w["width_m"]
            self.assertIn("; warning: " + text, msg)
            self.assert_waits(m, 0.8, text)
            # the joystick released before the end of the passage: it goes on waiting; past it: the mission goes on
            self.cross(m, r.narrow_places[0]["s"] + 0.1)
            self.assertEqual(m.feedback()["no_alternative"], "narrow_place", self.logs[-3:])
            self.cross(m, r.narrow_places[0]["s1"] + 1.0)
            self.assertEqual(m.state, M.FOLLOWING, self.logs[-4:])
            self.assertIsNone(m.feedback()["narrow_place"])
            self.drive(m, 400.0, until=lambda m_: m_.state in (M.BLOCKED,) + M.TERMINAL)
            self.assertEqual((m.state, m.code), (M.SUCCEEDED, "goal_reached"), self.logs[-4:])
        # the robot starts right before it: waits at once, and goes on once past it
        m = self.mission(others=())
        r, _ = self.plan(m, start=(28.8, 0.0))
        self.drive(m, 2.0)
        self.assertEqual((m.feedback()["no_alternative"], m.sent_once), ("narrow_place", False), self.logs[-3:])
        self.rob.moving = False
        self.cross(m, r.narrow_places[0]["s1"] + 1.0)
        self.assertEqual(m.state, M.FOLLOWING, self.logs[-4:])

    def test_one_place_round_and_stop_before_another(self):
        """Two narrow places, only the first one with a way round: round it, stop before the second. The way round of a
        place must be free of other ones: with a narrow place on it too, the route stays direct."""
        m = self.mission(pinches=((30.0, 0.0, 0.8), (50.0, 0.0, 0.7)))
        r, _ = self.plan(m)
        self.assertEqual(r.edges(), [0, 3, 2])
        self.assertEqual([w["kind"] for w in m.warnings], ["narrow_round", "narrow_place"])
        self.assert_waits(m, 0.7, RC.warning_text(m.warnings[1]))
        m = self.mission(pinches=((30.0, 0.0, 0.8), (30.0, 14.0, 0.9)))
        r, _ = self.plan(m)
        self.assertEqual((r.edges(), [w["kind"] for w in m.warnings]), ([0, 1, 2], ["narrow_place"]))
        m = self.mission(pinches=((30.0, 0.0, 0.8), (30.0, 14.0, 0.9)), others=(14.0, 24.0))      # a third path
        r, _ = self.plan(m)
        self.assertEqual((r.edges(), [w["kind"] for w in m.warnings]), ([0, 4, 2], ["narrow_round"]))

    def test_start_and_goal_on_the_edge_of_the_narrow_place(self):
        """The robot or the destination on the same edge as the narrow place, outside it: round it from its own side."""
        m = self.mission()
        r, _ = self.plan(m, goal=(35.0, 0.0))                          # 5 m past it: reached from the other end
        self.assertEqual((r.edges(), m.warnings[0]["kind"]), ([0, 3, 1], "narrow_round"))
        self.assertAlmostEqual(r.x[-1], 35.0, delta=0.1)
        self.assertFalse(r.narrow_places)
        r, _ = self.plan(m, start=(25.0, 0.0))                         # 5 m before it: turns back
        self.assertEqual((r.edges(), m.warnings[0]["kind"]), ([1, 3, 2], "narrow_round"))
        self.assertAlmostEqual(r.x[0], 25.0, delta=0.1)
        # 5 m past it and no other way there: the route to the destination asked for, not to another path near it
        m = self.mission(others=())
        r, _ = self.plan(m, goal=(35.0, 0.0))
        self.assertEqual((r.edges(), m.warnings[0]["kind"]), ([0, 1], "narrow_place"))

    def test_start_or_goal_inside(self):
        m = self.mission()
        r, msg = self.plan(m, goal=(30.0, 0.0))
        self.assertEqual((r.edges(), m.warnings[0]["at"]), ([0, 1], "goal"))
        self.assertIn("at 30 m, at the destination: cross it with the joystick", msg)
        self.assert_waits(m, 0.8, RC.warning_text(m.warnings[0]))
        self.cross(m, r.length - 1.2)                                  # close enough: arrived
        self.assertEqual((m.state, m.code), (M.SUCCEEDED, "goal_reached_near"), self.logs[-4:])
        r, msg = self.plan(m, start=(30.0, 0.0))                       # the robot inside: drives out
        self.assertEqual((r.edges(), m.warnings[0]["at"]), ([1, 2], "start"))
        self.assertIn("starts inside a narrow place", msg)
        self.drive(m, 400.0, until=lambda m_: m_.state in (M.BLOCKED,) + M.TERMINAL)
        self.assertEqual(m.state, M.SUCCEEDED, self.logs[-4:])

    def test_marked_door_keeps_its_own_rule(self):
        for doors in (True, False):                                    # (doors: false = no waiting at them)
            m = self.mission(marked=[self.DOOR], doors=doors)
            r, _ = self.plan(m)
            self.assertEqual((r.edges(), r.narrow_places), ([0, 1, 2], []))
            self.assertEqual([w["kind"] for w in m.warnings], ["door_narrow"] if doors else [])

    def test_reroute_goes_round_it_too(self):
        """The direct way blocked: the shortest other one has a narrow place, the re-route takes the third by itself."""
        m = self.mission(pinches=((30.0, 8.0, 0.8),), others=(8.0, 14.0))
        r, _ = self.plan(m)
        self.assertEqual((r.edges(), m.warnings), ([0, 1, 2], []))
        X, Y = self.live.grid.centers()
        self.live.lethal[(np.abs(X - 27.0) < 0.3) & (np.abs(Y) < 2.0)] = True
        self.drive(m, 200.0, until=lambda m_: m_.reroutes or m_.state in M.TERMINAL)
        self.assertEqual((m.state, m.route.edges()), (M.FOLLOWING, [1, 4, 2]), self.logs[-4:])
        self.assertEqual([w["kind"] for w in m.feedback()["warnings"]], ["narrow_round"])
        self.assertIn("goes round a narrow place", m.message)

    def test_places_close_together_are_one(self):
        q = [{"s": a, "s1": b, "width_m": w, "at": at, "edge": 1} for a, b, w, at in
             ((0.0, 0.5, 0.9, "start"), (3.0, 3.0, 0.8, None), (8.0, 9.0, 0.7, None), (30.0, 31.0, 0.9, "goal"))]
        j = PS.join_places(q, 10.0)
        self.assertEqual([(k["s"], k["s1"], k["width_m"], k["at"]) for k in j],
                         [(0.0, 0.5, 0.9, "start"), (3.0, 9.0, 0.7, None), (30.0, 31.0, 0.9, "goal")])


class TestMeasuredNarrowPlaces(unittest.TestCase):
    """Narrow places that the live layer's 5 cm near zone measures at least fine_min_width_m wide are crossed (slowly,
    controller "tight"); the static map (0.1 m here) says 0.80 m, the 0.2 m live cells say 0.40 m. The scene and the
    helpers of TestNarrowPlaces."""
    setUp, plan, drive, base_mission = (TestNarrowPlaces.setUp, TestNarrowPlaces.plan, TestNarrowPlaces.drive,
                                        TestNarrowPlaces.mission)

    def near_walls(self, width, x0=29.7, x1=30.3, extra=()):
        """Near-zone points of the pinch walls with the true free width `width` (5 cm, three heights) + extra points."""
        x = np.arange(x0, x1 + 1e-6, 0.05)
        P = [np.c_[x, np.full(len(x), sg * width / 2.0), np.full(len(x), h)] for sg in (1, -1) for h in (0.2, 0.7, 1.1)]
        return np.concatenate(P + [np.asarray(extra, float).reshape(-1, 3)])

    def mission(self, near_width=None, cover=2, **kw):
        """cover: the static map's cover class everywhere (2 interior; None: a version without the layer)."""
        m = self.base_mission(**dict({"others": ()}, **kw))
        if cover is not None:
            m.set_cover(m.cs.grid, np.full(m.cs.grid.shape, cover, np.uint8))
        # the 0.2 m cells blur the pinch: 0.40 m between them (they would block the footprint)
        X, Y = self.live.grid.centers()
        self.live.lethal |= (np.abs(X - 30.0) < 0.3) & (np.abs(Y) > 0.2) & (np.abs(Y) < 1.0)
        self.near = None if near_width is None else self.near_walls(near_width)
        obs = self.live.obs
        self.live.obs = lambda t: dict(obs(t), **({} if self.near is None else {"near": self.near, "near_t": t}))
        return m

    def run_to_end(self, m, secs=600.0):
        tags, speeds = [], []
        t1 = self.t + secs
        while self.t < t1 and m.state not in M.TERMINAL + (M.BLOCKED,):
            obs = {"pose": self.rob.pose(), "pose_t": self.t, "loc_status": "OK", "loc_t": self.t, "joy": False,
                   "ctrl": {"state": "active"}, "ctrl_new": False, "live": self.live.obs(self.t),
                   "deadman_presses": self.presses}
            cmds = m.tick(self.t, obs)
            tags += [(round(self.rob.s, 1), c[2]) for c in cmds if c[0] == "send_path"]
            self.rob.step(cmds, 0.2)
            speeds.append((self.rob.s, m.speed))
            self.t += 0.2
        return tags, speeds

    def test_measured_wide_enough_crossed(self):
        m = self.mission(near_width=0.86, fine_min_width_m=0.80)
        r, msg = self.plan(m)
        (w,) = m.warnings
        self.assertEqual((w["kind"], w["measure_m"], w["fine_map_m"]), ("narrow_place", 0.8, None))
        self.assertIn("the robot measures it before entering (it needs 0.80 m), else cross it with the joystick", msg)
        tags, speeds = self.run_to_end(m)
        self.assertEqual((m.state, m.code), (M.SUCCEEDED, "goal_reached"), self.logs[-5:])
        q = r.narrow_places[0]
        self.assertTrue(any("measured 0.86 m wide (needs 0.80): crossing it at 0.15 m/s" in x for x in self.logs))
        self.assertIn("tight", [g for _, g in tags])
        inside = [v for s_, v in speeds if q["s"] - 0.5 <= s_ <= q["s1"] + 0.2]     # (the stand-in snaps to 0.25 m poses)
        self.assertTrue(inside and max(inside) <= 0.15, inside)
        self.assertEqual(m.reroutes, 0)

    def test_too_narrow_unseen_or_outdoors_waits_as_before(self):
        for kw in ({"near_width": 0.76}, {"near_width": None}, {"near_width": 0.9, "fine_min_width_m": 0.0},
                   {"near_width": 0.9, "cover": 1}, {"near_width": 0.9, "cover": None}, {"near_width": 0.9, "open": 1}):
            m = self.mission(**dict({"fine_min_width_m": 0.80}, **{k: v for k, v in kw.items() if k != "open"}))
            if kw.get("open"):
                # one wall seen, nothing within 1 m on the other side: what narrows the place is not in the body band
                self.near = self.near_walls(0.9)
                self.near = self.near[self.near[:, 1] > 0]
            r, msg = self.plan(m)
            self.assertEqual(r.narrow_places[0]["measure_m"], None if "cover" in kw or not
                             m.p["fine_min_width_m"] else 0.8, kw)
            self.run_to_end(m)
            fb = m.feedback()
            self.assertEqual((m.state, fb["no_alternative"]), (M.BLOCKED, "narrow_place"), (kw, self.logs[-4:]))
            gap = r.narrow_places[0]["s"] - m.tracker.s - m.rp["robot_length_m"] / 2.0
            self.assertTrue(m.p["door_stop_m"] - 0.2 <= gap <= m.p["door_stop_m"] + 0.15, gap)
            if kw.get("open"):
                self.assertEqual(fb["narrow_measured"]["why"], "open on a side: not an obstacle it measures")
            elif "cover" in kw:
                self.assertIsNone(fb["narrow_measured"])
            if kw["near_width"] == 0.76:
                self.assertAlmostEqual(fb["narrow_measured"]["width_m"], 0.76, delta=0.01)
                # it widens (a box taken away): the robot goes on by itself
                self.near = self.near_walls(0.9)
                self.drive(m, 400.0, until=lambda m_: m_.state in M.TERMINAL)
                self.assertEqual(m.state, M.SUCCEEDED, self.logs[-4:])
            elif kw["near_width"] is None:
                self.assertEqual(fb["narrow_measured"]["why"], "no fine near zone")

    def test_someone_steps_in_while_crossing(self):
        m = self.mission(near_width=0.9, fine_min_width_m=0.80)
        r, _ = self.plan(m)
        q = r.narrow_places[0]
        self.drive(m, 400.0, until=lambda m_: self.rob.s >= q["s"] - 0.3)
        self.assertEqual(m.state, M.FOLLOWING, self.logs[-3:])
        self.live.unknown[:] = True                    # inside, the floor around the robot is out of the sensor's view
        self.drive(m, 1.0)
        self.assertEqual((m.state, m.feedback()["tight"]), (M.FOLLOWING, True), self.logs[-3:])
        self.live.unknown[:] = False
        self.near = self.near_walls(0.9, extra=[[30.2, 0.05, 0.5], [30.2, -0.05, 0.5]])      # a leg in the gap ahead
        self.drive(m, 2.0)
        self.assertEqual((m.state, m.feedback()["no_alternative"]), (M.BLOCKED, "narrow_place"), self.logs[-3:])
        self.near = self.near_walls(0.9)                                                     # gone
        self.drive(m, 400.0, until=lambda m_: m_.state in M.TERMINAL)
        self.assertEqual(m.state, M.SUCCEEDED, self.logs[-4:])

    def test_fine_map_keeps_it_on_the_route(self):
        # a way round exists: without a fine map (or one that says too narrow) the route goes round as before
        for fine, edges in ((None, [0, 3, 2]), (0.76, [0, 3, 2]), (0.86, [0, 1, 2])):
            m = self.mission(others=(14.0,), fine_min_width_m=0.80)
            if fine is not None:
                m.set_fine_map(self.near_walls(fine))
            r, msg = self.plan(m)
            self.assertEqual(r.edges(), edges, fine)
            if fine == 0.86:
                (w,) = m.warnings
                self.assertEqual((w["kind"], w["fine_map_m"]), ("narrow_place", 0.86))
                self.assertIn("the fine map says 0.86 m", msg)


def route_s(r, x):
    return float(r.s[int(np.argmin(np.abs(r.x - x) + 10 * (r.s < 0)))])


if __name__ == "__main__":
    unittest.main()
