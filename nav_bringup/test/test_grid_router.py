"""Planner on the navigation grid (grid_router.py) and the mission on it (stdlib unittest; Python 3.8 and 3.12).

  python -m unittest discover -s nav_bringup/test -p test_grid_router.py
"""
import json
import math
import os
import shutil
import sys
import tempfile
import unittest

import numpy as np
from scipy import ndimage

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim_scan  # noqa: E402,F401  (sys.path)

import grid_world as W  # noqa: E402
from nav_bringup import grid_router as GR  # noqa: E402
from nav_bringup import mission as M  # noqa: E402
from nav_bringup import path_shape as PS  # noqa: E402
from nav_bringup import route_core as RC  # noqa: E402
from umh_map_builder import routing as R  # noqa: E402
from umh_map_builder.elevation import GridSpec  # noqa: E402

GEOREF = {"lat0_deg": 38.2765, "lon0_deg": -0.6880, "alt0_m": 100.0}
EIGHT = np.ones((3, 3), bool)


def maze(rng, n=96):
    """Confidence of a random world (n x n cells): thin walls (1 cell) with gaps of one cell, loose cells, a few closed
    rooms."""
    c = rng.randint(60, 101, (n, n))
    for _ in range(14):
        k, a, b = rng.randint(n), *sorted(rng.randint(0, n, 2))
        line = np.s_[k, a:b + 1] if rng.random_sample() < 0.5 else np.s_[a:b + 1, k]
        c[line] = 0
        for _ in range(rng.randint(0, 3)):                       # gaps of one cell
            g = rng.randint(a, b + 1)
            c[(k, g) if isinstance(line[0], (int, np.integer)) else (g, k)] = 80
    c[rng.random_sample((n, n)) < rng.choice([0.0, 0.1, 0.35])] = 0
    return c


def corners(c):
    """A wall of cells joined only by their corners does not stop an 8-connected path: fine search and components use the
    same rule."""
    return ndimage.label(c, EIGHT)


def full_field(r, ai):
    """The whole grid as the cost array of cell_path, and its offset (cells)."""
    C = np.full((r.grid.ny + 4, r.grid.nx + 4), np.inf, np.float32)
    u = r.conf >= r.limit(ai)
    C[2:-2, 2:-2][u] = r.cost[u]
    return C


def turning(x, y):
    """Total heading change (degrees) of a path, poses 0.25 m apart, heading over +-1 m."""
    return math.degrees(np.abs(np.diff(np.unwrap(PS.heading(np.asarray(x), np.asarray(y))))).sum())


class TestTwoScales(unittest.TestCase):
    def partition(self, r, coarse):
        """The parts of the map the coarse graph joins, per usable cell, against those of the cells."""
        _, part = GR.connected_components(coarse.csr, directed=False)
        j, i = np.nonzero(r.conf >= coarse.limit)
        coarse_part = np.array([part[coarse.node_at(a, b)] for a, b in zip(j, i)])
        fine_part = corners(r.conf >= coarse.limit)[0][j, i]
        pairs = set(zip(coarse_part.tolist(), fine_part.tolist()))
        self.assertEqual(len(pairs), len(set(coarse_part)))
        self.assertEqual(len(pairs), len(set(fine_part)))
        return len(pairs)

    def test_no_passage_lost_nor_invented(self):
        """Two cells are joined through the coarse nodes exactly when they are joined cell by cell, in random worlds with
        one-cell gaps and thin walls; also after closing zones, when only the blocks touched are made again."""
        rng = np.random.RandomState(3)
        parts = 0
        for _ in range(25):
            r = W.raw(maze(rng))
            parts += self.partition(r, r.coarse(False))
            z = [{"points": rng.uniform(0, 19, (rng.randint(1, 4), 2)), "keep": rng.uniform(0.2, 1.5)} for _ in range(3)]
            c = r.close(z[:2]).close(z[2:])
            self.partition(c, c.coarse(False))
            again = GR.Coarse(c, c.known_min)                    # the same graph as the one made from scratch
            q = c.coarse(False)
            alive = np.flatnonzero(np.bincount(np.r_[q.ea, q.eb], minlength=q.n) > 0)
            self.assertEqual(len(q.ea), len(again.ea))
            self.assertAlmostEqual(float(q.ew.sum()), float(again.ew.sum()), delta=1e-3 * max(1.0, float(q.ew.sum())))
            self.assertLessEqual(len(alive), again.n)
        self.assertGreater(parts, 25 * 3)                        # the worlds do have separate rooms

    def test_the_band_finds_the_best_path(self):
        """The route is found wherever the cells join the two points, and costs within a few % of the best one over all the
        cells (the search in the band, and the final smooth route)."""
        rng = np.random.RandomState(5)
        ratio = []
        for _ in range(12):
            n = 160
            c = np.clip(ndimage.gaussian_filter(rng.uniform(-400, 600, (n, n)), 6) + 10, 60, 100)
            c[ndimage.gaussian_filter(rng.uniform(0, 1, (n, n)), 3) > 0.53] = 0
            r = W.raw(c)
            lab, m = corners(c > 0)
            main = lab == 1 + np.argmax(np.bincount(lab.ravel())[1:])
            J, I = np.nonzero(main)
            C = full_field(r, False)
            field = GR.CostField(C, -0.4, -0.4, 0.2)
            for _ in range(4):
                a, b = rng.randint(len(J), size=2)
                A, B = [((I[k] + 0.5) * 0.2, (J[k] + 0.5) * 0.2) for k in (a, b)]
                if math.hypot(A[0] - B[0], A[1] - B[1]) < 3.0:
                    continue
                route = r.plan_via([A, B])
                _, best = GR.cell_path(C, 0.2, (J[a] + 2, I[a] + 2), (J[b] + 2, I[b] + 2))
                P = np.c_[route.x, route.y]
                w = field.lines(P[:-1], P[1:])
                graze = ~np.isfinite(w)                          # the corner of a cell between two poses
                self.assertLess(graze.mean(), 0.1)
                w[graze] = w[~graze].max()
                ratio.append(w.sum() / best)
                self.assertTrue(np.all(PS.Ground(*r.ground()).at(P, 0.05) > 0))
        self.assertGreater(len(ratio), 30)
        self.assertLess(max(ratio), 1.05)
        self.assertLess(np.median(ratio), 1.005)


class TestRoutes(unittest.TestCase):
    def test_smooth(self):
        """Over open ground the route is the straight line; round a building, two gentle bends."""
        r = W.router(np.ones((200, 300), bool))
        a, b = (4.0, 4.0), (55.0, 27.0)
        q = r.plan_via([a, b])
        self.assertLess(q.length, 1.002 * math.hypot(51, 23))
        self.assertLess(turning(q.x, q.y), 5.0)
        free = np.ones((200, 300), bool)
        free[60:140, 100:200] = False                            # 20 x 16 m in the middle
        r = W.router(free)
        q = r.plan_via([(10.0, 20.0), (50.0, 20.0)])
        self.assertLess(turning(q.x, q.y), 200.0)
        self.assertGreater(r.clear[r.cell((30.0, np.interp(30.0, q.x, q.y)))], 8)       # with margin to the walls
        self.assertLess(np.abs(np.diff(np.unwrap(q.yaw))).max(), 0.35)

    def test_leaves_the_known_ground_only_when_it_pays(self):
        """Seen ground needs permission, and is taken when it saves much; a passage tighter than the robot's width + 2 x
        0.12 m only without a reasonable way round."""
        free = W.boxes((60, 40), [(2, 2, 58, 6), (2, 2, 6, 38), (54, 2, 58, 38), (2, 34, 58, 38)])
        X, Y = np.meshgrid((np.arange(300) + 0.5) * 0.2, (np.arange(200) + 0.5) * 0.2)
        seen = (Y > 32) & (X > 8) & (X < 52)
        r = W.router(free, seen=seen)
        a, b = (4.0, 36.0), (56.0, 36.0)
        q = r.plan_via([a, b], allow_inferred=False)
        self.assertEqual(q.inferred_length(), 0.0)
        self.assertLess(q.y.min(), 6.0)                          # all the way round, 100 m
        s = r.plan_via([a, b], allow_inferred=True)
        self.assertGreater(s.y.min(), 25.0)
        self.assertAlmostEqual(s.inferred_length(), 44.0, delta=2.0)
        self.assertAlmostEqual(s.driven_length() + s.inferred_length(), s.length, delta=0.1)
        self.assertEqual(sorted(s.ground_lengths()), ["known", "seen"])
        r = W.router(free, doubtful=seen)                        # below use_min: never
        self.assertLess(r.plan_via([a, b], allow_inferred=True).y.min(), 6.0)

    def test_snap(self):
        free = W.boxes((60, 20), [(2, 8, 30, 12), (32, 8, 58, 12), (29, 9, 33, 11)])
        X = (np.arange(300) + 0.5) * 0.2
        seen = np.broadcast_to(X > 40, free.shape)
        r = W.router(free, seen=seen)
        s = r.snap((10.03, 10.07))
        self.assertEqual((s["dist_m"], tuple(s["xy"]), s["driven"], s["ground"]), (0.0, (10.03, 10.07), True, "known"))
        s = r.snap((10.0, 18.0))                                 # off it: the nearest cell the robot fits in
        self.assertAlmostEqual(s["dist_m"], 18.0 - 11.3, delta=0.15)
        self.assertGreaterEqual(int(r.conf_at(s["xy"])[0]), r.known_min)
        self.assertAlmostEqual(r.snap((50.0, 10.0))["xy"][0], 39.9, delta=0.2)           # seen ground needs permission
        s = r.snap((50.0, 10.0), True)
        self.assertEqual((s["dist_m"], s["driven"], s["ground"]), (0.0, False, "seen"))
        # a refusal names the point
        for pts, names, k in (([(10, 10), (45, 10)], ["the robot", "waypoint 1"], None),
                              ([(10, 10), (20, 10), (20, 28)], ["the robot", "waypoint 1", "waypoint 2"], 2)):
            if k is None:
                q = r.plan_via(pts, names=names)                 # within max_snap_m: the route ends on known ground
                self.assertAlmostEqual(q.x[-1], 39.9, delta=0.2)
                continue
            with self.assertRaises(R.RouteError) as e:
                r.plan_via(pts, names=names)
            self.assertEqual((e.exception.code, e.exception.point, e.exception.name), ("snap", k, "waypoint 2"))
            self.assertIn("waypoint 2 is 16.7 m from the usable ground (max 15.0)", str(e.exception))

    def test_a_destination_with_room(self):
        """A place to arrive at has room for the robot with any heading, on the same side of what is beside it."""
        free = W.boxes((60, 20), [(2, 8, 30, 12), (2, 8, 5, 18), (2, 12.4, 30, 18), (30, 9.4, 58, 10.6)])   # a hedge at y = 12.2, a narrow path
        free[46:48, 120:122] = False                             # a post at (24.2, 9.4)
        r = W.router(free)
        for p in ((10.0, 11.9), (10.0, 11.7), (10.0, 12.1), (24.2, 9.4), (24.2, 9.9)):
            q = r.snap(p)["xy"]
            self.assertGreaterEqual(r.clear[r.cell(q)], 7, p)
            self.assertLess(np.hypot(*(q - p)), 1.5)
            self.assertLess(q[1], 11.5)                          # not beyond the hedge
            np.testing.assert_allclose(r.snap(q)["xy"], q)       # the GUI and the route manager get the same place
            e = r.plan_via([(5.0, 10.0), p])
            np.testing.assert_allclose((e.x[-1], e.y[-1]), q, atol=1e-6)
        self.assertEqual(tuple(r.snap((50.0, 9.7))["xy"]), (50.0, 9.7))          # no room in the narrow path: where it was
        q = r.plan_via([(10.0, 11.9), (20.0, 10.0)])             # the robot itself is not moved
        self.assertEqual((q.x[0], q.y[0]), (10.0, 11.9))

    def test_follow_a_line(self):
        """A drawn line decides between two ways; the route keeps to the usable ground beside it."""
        free = W.boxes((60, 40), [(2, 2, 58, 6), (2, 2, 6, 38), (54, 2, 58, 38), (2, 34, 58, 38)])
        r = W.router(free)
        line = np.array([(4, 22), (5, 37), (30, 35), (56, 37), (55, 18)], float)
        q = r.plan_follow(line, start=(4.0, 18.0))
        self.assertEqual(q.mode, "follow")
        self.assertGreater(q.y.max(), 34.0)
        self.assertLess(r.plan_via([(4.0, 18.0), (55.0, 18.0)]).y.max(), 20.0)
        q = r.plan_follow(line, start=(30.0, 4.0))               # far from the line: first to its start
        self.assertGreater(q.length, 100.0)
        self.assertLess(np.hypot(q.x - 4, q.y - 22).min(), 0.6)

    def test_a_drawn_line(self):
        """It keeps the order of the drawing (there and back, crossing itself), goes round what is not usable, and says which
        pieces are not."""
        free = np.ones((200, 300), bool)
        free[90:110, 140:160] = False                            # 4 x 4 m in the middle, (28..32, 18..22)
        r = W.router(free)
        loop = np.array([(5, 20), (55, 20), (55, 35), (30, 35), (30, 5), (5, 5)], float)
        P, guides = r.line_points(loop)
        self.assertEqual(len(P), len(guides))
        q = r.plan_line((5.0, 20.0), P, guides)
        self.assertEqual(q.mode, "via")
        order = [int(np.argmin(np.hypot(q.x - x, q.y - y))) for x, y in ((15, 20), (45, 20), (55, 28), (42, 35), (30, 28))]
        self.assertEqual(order, sorted(order))                   # the whole loop, in its order
        self.assertAlmostEqual(q.length, 145.0, delta=10.0)
        self.assertEqual(float(np.hypot(q.x[-1] - 5, q.y[-1] - 5)), 0.0)
        self.assertGreater(np.abs(q.y[(q.x > 28) & (q.x < 32) & (q.y < 30)] - 20).max(), 2.3)
        off = r.off_ground(loop)
        self.assertEqual(len(off), 2)                            # twice through the hole
        self.assertTrue(all(28 < P[:, 0].mean() < 32 and 17 < P[:, 1].mean() < 23 for P in off), off)
        back = np.array([(5, 8), (50, 8), (5, 8.5)], float)      # there and back: not cut short
        self.assertGreater(r.plan_line((5.0, 8.0), *r.line_points(back)).length, 80.0)
        wall = np.ones((200, 300), bool)                         # the line crosses a hedge at x = 43; the way round is at y = 2
        wall[20:, 215:218] = False
        r2 = W.router(wall)
        q = r2.plan_line((5.0, 10.0), *r2.line_points(np.array([(5, 10), (55, 10), (55, 34)], float)))
        self.assertLess(q.length, 90.0)                          # not into the corner and out again
        q = r.plan_line((20.0, 12.0), *r.line_points(np.array([(5, 8), (50, 8)], float)), join=True)
        self.assertLess(q.length, 33.0)                          # on its way already: diagonally to it, not to its start
        self.assertGreater(np.interp(8.4, q.y[::-1][-20:], q.x[::-1][-20:]), 21.0)

    def test_aerial_ground(self):
        """Ground known only from above is named so, needs permission, and load_router serves it from its own files."""
        free = W.boxes((60, 20), [(2, 8, 58, 12)])
        conf, kind, clear, width = W.layers(free, 0.2)
        X = (np.arange(300) + 0.5) * 0.2
        far = (X > 30) & (conf > 0)
        d = tempfile.mkdtemp()
        try:
            import yaml
            for name, up in (("navgrid", False), ("navgrid_air", True)):
                c, k = conf.copy(), kind.copy()
                c[far], k[far] = (40, 5) if up else (0, 0)
                os.makedirs(os.path.join(d, "products", name))
                np.savez_compressed(os.path.join(d, "products", name, "navgrid.npz"), conf=c, kind=k, clear=clear,
                                    width=width, x0=np.float64(0), y0=np.float64(0), res=np.float64(0.2))
                with open(os.path.join(d, "products", name, "navgrid.yaml"), "w") as f:
                    yaml.safe_dump({"format": "umh_navgrid/1", "georef": GEOREF, "known_min": 60, "use_min": 36}, f)
            grid, air = GR.load_router(d, "grid"), GR.load_router(d, "air")
            a, b = (5.0, 10.0), (50.0, 10.0)
            for r, ai in ((grid, True), (air, False)):
                with self.assertRaises(R.RouteError):
                    r.plan_via([a, b], ai)
            q = air.plan_via([a, b], True)
            self.assertEqual(sorted(q.ground_lengths()), ["air", "known"])
            self.assertAlmostEqual(q.inferred_length(), 20.0, delta=0.5)
        finally:
            shutil.rmtree(d)

    def test_files_of_a_version(self):
        """load_router: the grid of the version, and the graph for a version without one."""
        free = W.boxes((60, 20), [(2, 8, 58, 12)])
        conf, kind, clear, width = W.layers(free, 0.2)
        d = tempfile.mkdtemp()
        try:
            os.makedirs(os.path.join(d, "products", "navgrid"))
            os.makedirs(os.path.join(d, "products", "path_graph"))
            np.savez_compressed(os.path.join(d, "products", "navgrid", "navgrid.npz"), conf=conf, kind=kind, clear=clear,
                                width=width, x0=np.float64(-5.0), y0=np.float64(3.0), res=np.float64(0.2))
            import yaml
            meta = {"format": "umh_navgrid/1", "georef": GEOREF, "known_min": 60, "use_min": 20}
            path = os.path.join(d, "products", "navgrid", "navgrid.yaml")
            with open(path, "w") as f:
                yaml.safe_dump(meta, f)
            r = GR.load_router(d)
            self.assertIsInstance(r, GR.GridRouter)
            self.assertEqual((r.known_min, r.use_min, r.version), (60, 20, os.path.basename(d)))
            self.assertAlmostEqual(r.plan_via([(0.0, 13.0), (50.0, 13.0)]).length, 50.0, delta=0.2)
            with open(path, "w") as f:
                yaml.safe_dump(dict(meta, format="umh_navgrid/2"), f)
            with self.assertRaises(ValueError):
                GR.load_router(d)
            os.remove(path)
            from test_route_mission import graph
            g = dict(graph())
            for e in g["edges"]:
                e["points"] = e["points"].tolist()
            with open(os.path.join(d, "products", "path_graph", "path_graph.yaml"), "w") as f:
                json.dump(g, f)                                  # JSON is YAML
            logs = []
            self.assertIsInstance(GR.load_router(d, log=logs.append), RC.GraphRouter)
            self.assertIn("no navigation grid", logs[0])
        finally:
            shutil.rmtree(d)


def mission(r, free, params=None, log=None, **kw):
    """A mission on the router, with the c-space and the static obstacles of the world (what is not free is a wall)."""
    g, wall = r.grid, ~free
    L = {"cls": np.where(wall, 3, 1).astype(np.uint8), "reasons": np.where(wall, 1, 0).astype(np.uint16),
         "surface": np.ones(free.shape, np.uint8), "driven": np.zeros(free.shape, np.uint8)}
    m = M.Mission(r, dict({"blocked_wait_s": 2.0, "resume_ok_s": 1.0, "blocked_no_alternative": "wait"}, **(params or {})),
                  log=log or (lambda s: None), **kw)
    m.set_cspace(PS.CSpace.from_layers(g, L, m.shp, None, GR.traversable_masks(r)), [])
    m.set_static_obstacles(g, ndimage.binary_dilation(wall, iterations=2), wall)
    return m


class Live(object):
    """Live layer over the whole world, with its walls."""

    def __init__(self, r, free):
        self.grid, self.walls = r.grid, ~free
        self.lethal = self.walls.copy()
        self.X, self.Y = r.grid.centers()

    def put(self, x0, y0, x1, y1):
        self.lethal |= (self.X > x0) & (self.X < x1) & (self.Y > y0) & (self.Y < y1)

    def obs(self, t):
        return {"grid": self.grid, "lethal": self.lethal, "unknown": np.zeros(self.grid.shape, bool),
                "T_grid_map": np.eye(4), "t": t}


def tick(m, live, t0, t1, pose, joy=False, ctrl=None, ctrl_new=False, **kw):
    cmds, t = [], t0
    while t < t1 - 1e-9:
        cmds += m.tick(t, dict({"pose": pose, "pose_t": t, "loc_status": "OK", "loc_t": t, "joy": joy,
                                "ctrl": ctrl or {"state": "active"}, "ctrl_new": ctrl_new, "live": live.obs(t)}, **kw))
        t += 0.2
    return cmds


class TestMissionOnTheGrid(unittest.TestCase):
    """A 12 m wide square in the south, closed into a ring by paths 4 m wide."""
    FREE = W.boxes((60, 40), [(2, 2, 58, 14), (2, 2, 6, 38), (54, 2, 58, 38), (2, 34, 58, 38)])

    def setUp(self):
        self.r = W.router(self.FREE, georef=GEOREF)
        self.live = Live(self.r, self.FREE)
        self.logs = []

    def start(self, goal, robot, params=None, **spec):
        m = mission(self.r, self.FREE, params, self.logs.append)
        ok, msg, _ = m.start(0.0, dict({"mode": "via", "points": [goal]}, **spec), robot[:2])
        self.assertTrue(ok, msg)
        tick(m, self.live, 0.0, 1.0, robot)
        self.assertEqual(m.state, M.FOLLOWING)
        return m

    def test_blockage_in_a_wide_place_is_passed_beside(self):
        """A fence over most of the square, wider than the corridor of the detours: the route passes through the gap left,
        with room to turn; the zone closed is the obstacle's."""
        m = self.start((50.0, 8.0), (25.0, 8.0, 0.0))
        self.live.put(30.0, 2.0, 30.4, 11.8)
        tick(m, self.live, 1.0, 5.0, (25.0, 8.0, 0.0))
        self.assertEqual((m.state, m.reroutes), (M.FOLLOWING, 1), self.logs[-3:])
        self.assertIn("re-routed round the blockage at (3", self.logs[-1])
        self.assertLess(m.route.length, 32.0)
        self.assertGreater(np.interp(30.2, m.route.x, m.route.y), 12.3)
        z = m.feedback()["closed_zones"]
        self.assertEqual([(q["kind"], q["keep_m"], q["edge"]) for q in z], [("obstacle", 0.6, None)])
        json.dumps(m.feedback(), allow_nan=False)

    def test_blockage_in_a_corridor_takes_another_way(self):
        """A barrier across the whole path: back and round the ring. Too long for the mission to decide: the operator."""
        for cap, state in ((10.0, M.FOLLOWING), (1.1, M.BLOCKED)):
            self.live.lethal = self.live.walls.copy()
            m = self.start((30.0, 36.0), (4.0, 20.0, math.pi / 2), {"reroute_max_factor": cap, "reroute_max_extra_m": 5.0})
            self.assertLess(m.route.length, 50.0)
            self.live.put(2.0, 25.0, 6.0, 25.4)
            tick(m, self.live, 1.0, 5.0, (4.0, 20.0, math.pi / 2))
            self.assertEqual(m.state, state, self.logs[-3:])
            if state == M.BLOCKED:
                lr = m.feedback()["long_reroute"]
                self.assertEqual((m.no_alt, m.closed, lr["zone"]["kind"]), ("long_reroute", [], "obstacle"))
                self.assertTrue(m.accept_reroute(5.0))
                tick(m, self.live, 5.0, 5.4, (4.0, 20.0, math.pi / 2))
            self.assertGreater(m.route.length, 100.0)
            self.assertGreater(m.route.x.max(), 54.0)
            self.assertLess(m.route.y.min(), 14.0)

    def test_the_only_way_is_blocked(self):
        """The ring cut elsewhere: the destination is beyond the blockage (dest_blocked, with its distance); the robot
        between two blockages is boxed in (blocked)."""
        free = self.FREE & ~W.boxes((60, 40), [(40, 34, 40.4, 38)])
        self.r = W.router(free, georef=GEOREF)
        self.live = Live(self.r, free)
        self.FREE = free
        m = self.start((30.0, 36.0), (4.0, 20.0, math.pi / 2))
        self.live.put(2.0, 25.0, 6.0, 25.4)
        tick(m, self.live, 1.0, 5.0, (4.0, 20.0, math.pi / 2))
        self.assertEqual((m.state, m.no_alt, m.error["name"]), (M.BLOCKED, "dest_blocked", "waypoint 1"), self.logs[-3:])
        self.assertAlmostEqual(m.error["dist_m"], 10.7, delta=0.4)         # the path beyond the cut, 10 m to the east
        self.live.lethal = self.live.walls.copy()
        m = self.start((30.0, 36.0), (4.0, 20.0, math.pi / 2))
        self.live.put(2.0, 25.0, 6.0, 25.4)
        self.live.put(2.0, 17.0, 6.0, 17.4)
        m.closed.append(self.r.blockage(m.route, 0.0, np.c_[np.arange(2.0, 6.0, 0.2), np.full(20, 17.2)]))
        tick(m, self.live, 1.0, 5.0, (4.0, 20.0, math.pi / 2))
        self.assertEqual((m.state, m.no_alt), (M.BLOCKED, "blocked"), self.logs[-3:])

    def test_driven_somewhere_else_with_the_joystick(self):
        """Released again, the robot goes on to the destination from where it is, the direct way: not back to where it left
        the route; through the stops left, not through those already passed."""
        m = self.start((50.0, 8.0), (5.0, 4.0, 0.0))
        m.tracker.update((10.0, 4.5))
        here = (30.0, 12.5, 0.0)
        tick(m, self.live, 1.0, 2.0, here, joy=True)
        self.assertEqual(m.state, M.OVERRIDE)
        tick(m, self.live, 2.0, 3.0, here, deadman_presses=1)
        self.assertEqual(m.state, M.PAUSED)
        tick(m, self.live, 3.0, 5.0, here, deadman_presses=2)
        self.assertEqual(m.state, M.FOLLOWING, self.logs[-3:])
        self.assertLess(m.route.length, 1.05 * math.hypot(20.0, 4.5), self.logs[-3:])
        stops = [(20.0, 4.0), (30.0, 12.0), (50.0, 4.0)]
        m = self.start(stops[0], (5.0, 4.0, 0.0), points=stops)
        for x in np.arange(5.0, 24.0, 0.5):                      # past the first stop
            m.tracker.update((x, 4.0 if x < 20 else 4.0 + 0.8 * (x - 20)))
        here = (22.0, 13.0, 0.0)
        tick(m, self.live, 1.0, 2.0, here, joy=True)
        tick(m, self.live, 2.0, 3.0, here, deadman_presses=1)
        tick(m, self.live, 3.0, 5.0, here, deadman_presses=2)
        self.assertEqual(m.state, M.FOLLOWING, self.logs[-3:])
        d = [float(np.hypot(m.route.x - x, m.route.y - y).min()) for x, y in stops]
        self.assertGreater(d[0], 4.0)
        self.assertLess(max(d[1:]), 0.5)

    def test_drawn_route(self):
        """The mission drives a drawn line; an obstacle on one of its points: round it, and on along the line."""
        line = np.array([(5, 5), (25, 5), (25, 11), (54, 11), (56, 30)], float)
        P, guides = self.r.line_points(line)
        m = mission(self.r, self.FREE, log=self.logs.append)
        ok, msg, _ = m.start(0.0, {"mode": "via", "points": P, "guides": guides}, (5.0, 5.0))
        self.assertTrue(ok, msg)
        tick(m, self.live, 0.0, 1.0, (20.0, 5.0, 0.0))
        self.assertLess(np.hypot(m.route.x - 25, m.route.y - 8).min(), 2.0)
        x, y = P[0]
        self.live.put(x - 1.0, 2.0, x + 1.0, y + 2.4)
        tick(m, self.live, 1.0, 9.0, (x - 5.0, y, 0.0))
        self.assertIn(m.state, (M.FOLLOWING, M.DETOUR), self.logs[-3:])
        self.assertEqual(len(P), 2)
        self.assertLess(np.hypot(m.route.x[-1] - 56, m.route.y[-1] - 30), 0.5)

    def test_slow_on_seen_ground(self):
        """Ground seen but never driven: seen_speed; the robot's length before it already."""
        X, _ = self.r.grid.centers()
        self.r = W.router(self.FREE, georef=GEOREF, seen=X > 30.0)
        m = mission(self.r, self.FREE, {"max_speed": 0.5})
        self.assertTrue(m.start(0.0, {"mode": "via", "points": [(50.0, 8.0)], "allow_inferred": True}, (20.0, 8.0))[0])
        for x, v in ((20.0, 0.5), (27.0, 0.5), (29.5, 0.3), (40.0, 0.3)):
            tick(m, self.live, x, x + 1.0, (x, 8.0, 0.0))
            m.tracker.started = False
            self.assertEqual((m.state, m.speed), (M.FOLLOWING, v), x)

    def test_route_from_a_waypoint(self):
        """A route that does not start at the robot: its first waypoint is moved to the usable ground like the others, and
        the robot has to be there."""
        spec = {"mode": "via", "points": [(10.0, 0.0), (50.0, 10.0)], "start_from_robot": False, "allow_inferred": False}
        ok, msg, route = mission(self.r, self.FREE).start(0.0, spec, None)
        self.assertTrue(ok, msg)
        self.assertGreaterEqual(int(self.r.conf_at([(route.x[0], route.y[0])])[0]), self.r.known_min)
        ok, msg, _ = mission(self.r, self.FREE).start(0.0, spec, (30.0, 10.0))
        self.assertEqual((ok, "from the route start" in msg), (False, True), msg)

    def test_stuck(self):
        """Where the controller does not pass and the live layer shows nothing, the route leaves the place 1.5 m aside; in a
        path that closes it. Stuck again at the same place: no re-route is spent."""
        m = self.start((50.0, 8.0), (25.0, 8.0, 0.0), {"stuck_s": 3.0})
        tick(m, self.live, 1.0, 5.0, (25.0, 8.0, 0.0))
        self.assertEqual((m.state, m.reroutes, m.closed[0]["kind"]), (M.FOLLOWING, 1, "stuck"), self.logs[-3:])
        d = np.hypot(m.route.x - 25.5, m.route.y - 8.0)[m.route.s > 2.5]
        self.assertGreater(d.min(), 1.3)
        self.assertLess(m.route.length, 30.0)
        self.assertFalse(m._ground().adds(dict(m.closed[0])))
        self.FREE = W.boxes((60, 40), [(2, 2, 58, 14), (2, 2, 5, 38), (54, 2, 58, 38), (2, 34, 58, 38)])
        self.r = W.router(self.FREE, georef=GEOREF)
        self.live = Live(self.r, self.FREE)
        m = self.start((30.0, 36.0), (3.5, 20.0, math.pi / 2), {"stuck_s": 3.0})
        tick(m, self.live, 1.0, 5.0, (3.5, 20.0, math.pi / 2))
        self.assertGreater(m.route.length, 100.0, self.logs[-3:])

    def test_narrow_place(self):
        """A gap narrower than min_free_width_m between two posts: the route goes round by itself through a wider one, or,
        without one, stops before it."""
        for gap2 in (2.0, 0.0):
            free = self.FREE.copy()
            # a line of barriers across the square at x = 30: a gap of 0.8 m at y = 8, another at y = 4; no way by the ring
            free &= ~W.boxes((60, 40), [(30, 2, 30.6, 14)]) | W.boxes((60, 40), [(30, 7.6, 30.6, 8.4),
                                                                                 (30, 3, 30.6, 3 + gap2)])
            free &= ~W.boxes((60, 40), [(2, 24, 6, 24.4)])
            r = W.router(free, georef=GEOREF, route_params={"w_tight": 0.0, "w_clear": 0.0})     # cost alone goes through it
            m = mission(r, free, {"reroute_max_factor": 3.0}, self.logs.append)
            ok, msg, route = m.start(0.0, {"mode": "via", "points": [(40.0, 8.0)]}, (20.0, 8.0))
            self.assertTrue(ok, msg)
            y = np.interp(30.3, route.x, route.y)
            if gap2:
                self.assertLess(y, 5.0)
                self.assertEqual(route.narrow_places, [])
                self.assertIn("goes round a narrow place 0.", msg)
            else:
                self.assertAlmostEqual(y, 8.0, delta=0.3)
                self.assertEqual([q["at"] for q in route.narrow_places], [None])
                self.assertIn("cross it with the joystick", msg)


class TestPerimeter(unittest.TestCase):
    """Open ground on both sides of a limit at y = 10 (the grid holds conf 0 from 1.5 m inside it)."""

    def setUp(self):
        self.free = np.ones((100, 300), bool)
        self.Y = np.broadcast_to(((np.arange(100) + 0.5) * 0.2)[:, None], self.free.shape)
        self.r = W.router(self.free, georef=GEOREF, allowed=self.Y < 8.5)

    def refused(self, pts, k, code="snap", **kw):
        names = ["the robot", "waypoint 1", "waypoint 2"]
        with self.assertRaises(R.RouteError) as e:
            self.r.plan_via(pts, names=names[:len(pts)], **kw)
        self.assertEqual((e.exception.code, e.exception.point, e.exception.name), (code, k, names[k]))
        return str(e.exception)

    def test_robot_outside(self):
        """Driven out with the joystick, it is refused also a few metres from the usable ground (max_snap_m 15 m); on the
        margin, still inside, it comes back."""
        for y in (10.1, 12.0, 18.0):
            self.assertIn("the robot is %.1f m from the usable ground (max 1.2)" % (y - 8.3),
                          self.refused([(10.0, y), (40.0, 5.0)], 0).replace("%.1f" % (y - 8.2), "%.1f" % (y - 8.3)))
        q = self.r.plan_via([(10.0, 9.2), (40.0, 5.0)])
        self.assertEqual(q.segments[0]["kind"], "approach")
        self.assertLess(q.y.max(), 9.21)
        m = mission(self.r, self.free)
        ok, msg, _ = m.start(0.0, {"mode": "via", "points": [(40.0, 5.0)]}, (10.0, 12.0))
        self.assertEqual((ok, m.code, m.error["point"], m.error["name"]), (False, "no_route", 0, "the robot"))

    def test_waypoint_outside(self):
        """Refused with the perimeter of the version; without it, the route ends on the ground inside."""
        q = self.r.plan_via([(10.0, 5.0), (20.0, 12.0), (40.0, 5.0)])
        self.assertTrue((self.r.conf_at(np.c_[q.x, q.y]) > 0).all())
        self.r.perimeter = [np.array([(0, 0), (60, 0), (60, 10), (0, 10)], float)]
        self.assertIn("waypoint 1 is outside the campus", self.refused([(10.0, 5.0), (20.0, 12.0), (40.0, 5.0)], 1, "outside"))
        self.assertIn("waypoint 2 is outside", self.refused([(10.0, 5.0), (20.0, 5.0), (40.0, 10.1)], 2, "outside"))
        self.r.plan_via([(10.0, 5.0), (20.0, 9.5), (40.0, 5.0)])                     # on the margin: moved 1.2 m
        hole = [np.array([(0, 0), (60, 0), (60, 10), (0, 10)], float), np.array([(5, 2), (9, 2), (9, 6), (5, 6)], float)]
        self.assertEqual([GR.inside(p, hole) for p in ((1, 1), (7, 4), (7, 8), (7, 11))], [True, False, True, False])

    def test_nothing_else_leaves(self):
        """The detour, the shaped route and the corridor of a route along the limit."""
        m = mission(self.r, self.free)
        ok, msg, q = m.start(0.0, {"mode": "via", "points": [(40.0, 8.2)]}, (10.0, 8.2))
        self.assertTrue(ok, msg)
        self.assertTrue((self.r.conf_at(np.c_[q.x, q.y]) > 0).all())
        live = Live(self.r, self.free)
        live.put(20.0, 0.0, 20.6, 8.4)                           # leaves free only the ground beyond the limit
        args = (q, 5.0, (15.0, 8.2), 9.3, live.grid, live.lethal, np.zeros(live.grid.shape, bool), np.eye(4), m.rp)
        D, why = RC.plan_detour(*args, cs=m.cs)
        self.assertIsNone(D)
        live.lethal[:] = False
        live.put(20.0, 6.9, 20.6, 9.5)                           # free on the inner side
        D, _ = RC.plan_detour(*(args[:4] + (live.grid, live.lethal) + args[6:]), cs=m.cs)
        self.assertIsNotNone(D)
        self.assertLess(D[:, 1].max(), 8.6)
        inner = PS.corridor_interior_grid(m.cs, q, self.r.grid, np.eye(4), 0.0, q.length, 0.75, 4.0)
        self.assertLess(self.Y[inner].max(), 10.0 - 0.335)       # the whole robot inside, also at the corridor's wall

    def test_resume_from_outside(self):
        """Less than rejoin_max_offset_m from the route but beyond the limit's margin: no straight way back."""
        for y, state in ((10.1, M.PAUSED), (9.2, M.FOLLOWING)):
            m, live = mission(self.r, self.free), Live(self.r, self.free)
            self.assertTrue(m.start(0.0, {"mode": "via", "points": [(40.0, 8.2)]}, (10.0, 8.2))[0])
            tick(m, live, 0.0, 1.0, (10.0, 8.2, 0.0))
            tick(m, live, 1.0, 1.4, (10.0, 8.2, 0.0), joy=True)
            tick(m, live, 1.4, 2.0, (11.0, y, 0.0), deadman_presses=0)
            tick(m, live, 2.0, 4.0, (11.0, y, 0.0), deadman_presses=1)
            self.assertEqual(m.state, state, m.message)
            if state == M.PAUSED:
                self.assertEqual(m.paused_by, "offroute")


if __name__ == "__main__":
    unittest.main()
