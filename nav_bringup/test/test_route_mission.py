"""Route manager core, mission state machine and velocity gate (stdlib unittest; Python 3.8 and 3.12).

  python -m unittest discover -s nav_bringup/test
"""
import json
import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim_scan  # noqa: E402,F401  (sys.path)

from nav_bringup import cmd_gate as CG  # noqa: E402
from nav_bringup import mission as M  # noqa: E402
from nav_bringup import route_core as RC  # noqa: E402
from umh_map_builder.elevation import GridSpec  # noqa: E402
from umh_map_builder.geodesy import EnuFrame  # noqa: E402

GEOREF = {"lat0_deg": 38.2765, "lon0_deg": -0.6880, "alt0_m": 100.0}


def line(a, b, step=0.5):
    a, b = np.asarray(a, float), np.asarray(b, float)
    n = max(2, int(np.ceil(np.hypot(*(b - a)) / step)) + 1)
    t = np.linspace(0, 1, n)[:, None]
    P = a + t * (b - a)
    return np.c_[P, np.zeros(n)]


def graph():
    """Square block 0..60 x 0..40 (4 corner nodes) + a middle node on the south side; the north side is inferred."""
    N = {0: (0, 0), 1: (30, 0), 2: (60, 0), 3: (60, 40), 4: (0, 40)}
    E = [(0, 0, 1, True), (1, 1, 2, True), (2, 2, 3, True), (3, 3, 4, False), (4, 4, 0, True)]
    nodes = [{"id": k, "x": float(v[0]), "y": float(v[1]), "z": 0.0, "degree": 2, "kind": "node"} for k, v in N.items()]
    edges = []
    for eid, u, v, drv in E:
        P = line(N[u], N[v])
        L = float(np.hypot(*(np.array(N[v]) - N[u])))
        edges.append({"id": eid, "u": u, "v": v, "points": P, "length_m": L, "width_min_m": 2.0, "width_p10_m": 3.0,
                      "slope_p95_deg": 1.0, "driven": drv, "inferred": not drv, "conflict_frac": 0.0,
                      "indoor_frac": 0.0, "surface": "paved", "sessions": 1 if drv else 0})
    return {"nodes": nodes, "edges": edges, "georef": GEOREF, "version": "vTEST"}


class TestRouteCore(unittest.TestCase):
    def setUp(self):
        self.router = RC.GraphRouter(graph())
        self.enu = EnuFrame.from_dict(GEOREF)

    def test_via_driven_only(self):
        r = self.router.plan_via([(5, -1), (55, 39)])
        # north side inferred: must go south then east side
        self.assertEqual(r.inferred_length(), 0.0)
        self.assertEqual(r.edges(), [0, 1, 2])
        r2 = self.router.plan_via([(5, 41), (55, 41)], allow_inferred=True)
        self.assertEqual(r2.edges(), [3])
        with self.assertRaises(ValueError):
            self.router.plan_via([(5, 41), (55, 41)], allow_inferred=False, excluded={2, 4})

    def test_excluded_edge_reroute(self):
        r = self.router.plan_via([(10, 0), (59, 30)], excluded={1}, allow_inferred=True)
        self.assertEqual(r.edges(), [0, 4, 3, 2])

    def test_geojson_follow_and_points(self):
        # a slightly offset hand-drawn line along the west and north sides
        xy = np.array([[1.5, 5.0], [1.0, 38.0], [30.0, 41.5], [55.0, 39.0]])
        lat, lon, _ = self.enu.to_geodetic(np.c_[xy, np.zeros(len(xy))])
        gj = {"type": "Feature", "geometry": {"type": "LineString", "coordinates": [[a, b] for a, b in zip(lon, lat)]},
              "properties": {"allow_inferred": True}}
        mode, P, props = RC.parse_geojson(json.dumps(gj), self.enu)
        self.assertEqual(mode, "follow")
        np.testing.assert_allclose(P, xy, atol=1e-3)
        r = self.router.plan_follow(P, allow_inferred=True)
        self.assertEqual(r.edges(), [4, 3])
        pts = {"type": "FeatureCollection", "features": [
            {"type": "Feature", "geometry": {"type": "Point", "coordinates": [lon[k], lat[k]]}, "properties": {"order": k}}
            for k in (2, 0)]}
        mode, P2, _ = RC.parse_geojson(pts, self.enu)
        self.assertEqual(mode, "via")
        np.testing.assert_allclose(P2, xy[[0, 2]], atol=1e-3)
        out = r.geojson(self.enu, step=4)
        self.assertEqual(out["features"][0]["geometry"]["type"], "LineString")
        self.assertEqual(out["features"][0]["properties"]["edges"], [4, 3])

    def test_edges_sequence(self):
        r = self.router.plan_edges([0, 1, 2], start=(1, 0))
        self.assertEqual(r.edges(), [0, 1, 2])
        with self.assertRaises(ValueError):
            self.router.plan_edges([0, 2])
        with self.assertRaises(ValueError):
            self.router.plan_edges([99])

    def test_tracker_windowed(self):
        r = self.router.plan_via([(0, 0), (60, 0), (60, 40), (0.5, 40), (0.5, 1)], allow_inferred=True)
        tr = RC.RouteTracker(r)
        for x in np.arange(0, 60, 1.0):
            s, d = tr.update((x, 0.3))
        self.assertAlmostEqual(s, 59.0, delta=0.6)
        self.assertAlmostEqual(d, 0.3, delta=0.05)
        # the route ends near its start: progress must not jump back to 0
        for y in np.arange(0, 40, 1.0):
            s, _ = tr.update((60, y))
        self.assertGreater(s, 95)
        # out and back along the same path, the way back 0.1 m beside it (the robot a few cm closer to it): the progress
        # stays on the way out up to the turn (before 2026-12-03 it jumped up to 12 m ahead: fuzz v2 seed 217)
        x = np.r_[np.arange(0.0, 20.0, 0.25), np.arange(20.0, -0.01, -0.25)]
        y = np.r_[np.zeros(80), np.full(81, 0.1)]
        r2 = RC.Route(x, y, np.zeros(len(x)), np.zeros(len(x)), np.full(len(x), 2.0), [])
        tr2 = RC.RouteTracker(r2)
        for xr in np.arange(0.0, 18.6, 0.2):                         # (within ~1 m of the turn both are the same)
            s, _ = tr2.update((xr, 0.07))
            self.assertAlmostEqual(s, xr, delta=0.3)
        for xr in np.r_[np.arange(18.6, 20.0, 0.2), np.arange(19.8, 12.0, -0.2)]:   # the turn, then the way back
            s, _ = tr2.update((xr, 0.07))
        self.assertAlmostEqual(s, 20.0 + (20.0 - 12.2), delta=0.4)

    def test_progress_kept_after_a_detour(self):
        """Back on the route 1 m from the rejoin point and nearer to an earlier stretch (a bend): the progress stays at the
        rejoin point (nightly: 14.2 -> 12.5 m, and a new detour)."""
        s = np.arange(0.0, 10.01, 0.25)
        x, y = np.r_[s, np.full(len(s) - 1, 10.0)], np.r_[np.zeros(len(s)), s[1:]]
        n = len(x)
        tr = RC.RouteTracker(RC.Route(x, y, np.zeros(n), np.zeros(n), np.full(n, 2.0), []))
        tr.update((7.0, 0.3))
        for keep, s1 in ((False, 9.0), (True, 11.0)):
            tr.seek(11.0, keep=keep)                             # 1 m after the corner, the robot still before it
            self.assertAlmostEqual(tr.update((9.0, 0.4))[0], s1, delta=0.01)
        self.assertAlmostEqual(tr.update((10.0, 3.0))[0], 13.0, delta=0.01)
        tr.seek(5.0)                                             # a resume after a takeover: from anywhere
        self.assertAlmostEqual(tr.update((4.0, 0.0))[0], 4.0, delta=0.01)

    def test_folds(self):
        p = RC.merged({})
        r = self.router.plan_via([(0, 0), (20, 0), (2, 0)])                  # out to x = 20 and back
        self.assertEqual(len(r.folds(p)), 1)
        self.assertAlmostEqual(r.folds(p)[0], 20.0, delta=0.3)
        self.assertEqual(self.router.plan_via([(5, 0), (59, 30)]).folds(p), [])   # a 90 deg corner is not a fold
        # the way back 2.5 m beside the robot's detour: the progress stays on the way out until the fold is reached
        tr = RC.RouteTracker(r)
        for x in np.arange(0.0, 15.0, 0.2):
            tr.update((x, 0.0))
        self.assertEqual((tr.leg, tr.last_leg), (0, False))
        for x in np.arange(15.0, 10.0, -0.2):                                # turned back before the fold
            s, _ = tr.update((x, 0.0))
        self.assertAlmostEqual(s, 10.2, delta=0.3)
        for x in np.r_[np.arange(10.0, 19.9, 0.2), np.arange(19.8, 12.0, -0.2)]:
            s, _ = tr.update((x, 0.0))
        self.assertTrue(tr.last_leg)
        self.assertAlmostEqual(s, 27.8, delta=0.4)
        tr.seek(5.0)
        self.assertEqual((tr.leg, tr.s), (0, 5.0))

    def test_fold_at_waypoint(self):
        """A hook at a waypoint (a turn by 110 deg, short of fold_angle_deg) is a fold only there: driven to its tip, so
        a detour past it cannot cut the waypoint (fuzz v3 seed 107: 119 deg at a re-route's junction, cut by a 1.2 m
        detour). A 90 deg corner at a waypoint is not one."""
        p = RC.merged({})
        for turn, folds in ((110.0, [10.0]), (90.0, [])):
            h = math.radians(turn)
            s = np.arange(0.0, 10.01, 0.25)
            x = np.r_[s, 10.0 + s[1:] * math.cos(h)]
            y = np.r_[np.zeros(len(s)), s[1:] * math.sin(h)]
            n = len(x)
            a = RC.Route(x, y, np.zeros(n), np.zeros(n), np.full(n, 2.0), [], anchors=[len(s) - 1])
            self.assertEqual([round(f, 1) for f in a.folds(p)], folds, turn)
            free = RC.Route(x, y, np.zeros(n), np.zeros(n), np.full(n, 2.0), [])     # not at a waypoint: no fold
            self.assertEqual(free.folds(p), [], turn)

    def test_static_cell_is_no_intrusion(self):
        """An isolated obstacle cell of the static map between two side rays is not an unexpected obstacle in a narrow
        passage (day route 2026-12-05 on v0006); the same cell when the map does not have it is."""
        r = self.router.plan_via([(0, 0), (30, 0)])
        r.side_l, r.side_r = np.full(len(r.s), 2.0), np.full(len(r.s), 2.0)
        grid = GridSpec.covering((0, -8), (30, 8), 0.2)
        X, Y = grid.centers()
        cell = (np.abs(X - 10.1) < 0.05) & (np.abs(Y - 0.5) < 0.05)
        self.assertEqual(int(cell.sum()), 1)
        live = {"grid": grid, "lethal": cell, "unknown": np.zeros(grid.shape, bool), "T_grid_map": np.eye(4), "t": 0.0}
        p = RC.merged({})
        for static, hit in ((None, True), ((grid, np.zeros(grid.shape, bool)), True), ((grid, cell), False)):
            b, _ = RC.intrusions_in_sweep(r, 5.0, 12.0, live, p, -0.08, 0.25, static=static)
            self.assertEqual(b is not None, hit)

    def test_block_and_detour(self):
        r = self.router.plan_via([(0, 0), (60, 0)])
        grid = GridSpec.covering((0, -8), (30, 8), 0.2)
        lethal = np.zeros(grid.shape, bool)
        X, Y = grid.centers()
        lethal[(np.abs(X - 15) < 0.4) & (np.abs(Y - 0.2) < 0.5)] = True       # a person on the path at x = 15
        unknown = np.zeros(grid.shape, bool)
        p = RC.merged({})
        Tg = np.eye(4)
        s_blk, n = RC.first_blocked(r, 10.0, grid, lethal, Tg, p)
        self.assertIsNotNone(s_blk)
        self.assertTrue(13.5 < s_blk < 15.5, s_blk)
        # cells inside the robot's own footprint are not obstacles (it stands there: map artefacts at a parking spot)
        s_self, _ = RC.first_blocked(r, 14.5, grid, lethal, Tg, p, robot_pose=(15.0, 0.0, 0.0))
        self.assertIsNone(s_self)
        s_none, _ = RC.first_blocked(r, 0.0, grid, lethal, Tg, p)      # 6 m look-ahead from 0: not yet
        self.assertIsNone(s_none)
        D, s_rej = RC.plan_detour(r, 10.0, (10.0, 0.0), s_blk, grid, lethal, unknown, Tg, p)
        self.assertIsNotNone(D, s_rej)
        # the detour stays inside the corridor (half width 3/2 + 0.3 = 1.8 m) and clears the person by the inflation
        self.assertLess(np.max(np.abs(D[:, 1])), 1.8 + 0.2)
        dmin = np.min(np.hypot(D[:, 0] - 15, D[:, 1] - 0.2))
        self.assertGreater(dmin, 0.8)
        # a wall across the whole corridor: no detour
        lethal2 = lethal | ((np.abs(X - 15) < 0.3) & (np.abs(Y) < 3.0))
        D2, why = RC.plan_detour(r, 10.0, (10.0, 0.0), s_blk, grid, lethal2, unknown, Tg, p)
        self.assertIsNone(D2)
        # moved grid frame (odom != map)
        Tg2 = np.eye(4)
        Tg2[:2, 3] = [-5.0, 2.0]
        grid2 = GridSpec(grid.x0 - 5.0, grid.y0 + 2.0, 0.2, grid.nx, grid.ny)
        s_blk2, _ = RC.first_blocked(r, 10.0, grid2, lethal, Tg2, p)
        self.assertAlmostEqual(s_blk2, s_blk, delta=0.3)

    def test_corridor_wall(self):
        r = self.router.plan_via([(0, 0), (60, 0)])
        g, data = RC.corridor_wall_grid(r, (20, 0), 20.0, 0.2, RC.merged({}))
        X, Y = g.centers()
        wall = data == 100
        self.assertTrue(wall.any())
        self.assertFalse(wall[np.abs(Y) < 1.7].any())
        self.assertTrue(wall[(np.abs(Y) > 1.85) & (np.abs(Y) < 2.15) & (np.abs(X - 20) < 5)].all())
        self.assertFalse((data < 0).any())


    def test_unexpected_obstacles(self):
        """Live obstacles the static map explains (within the tolerance) do not count; others near the robot do, ahead
        and to the sides, not behind; the live grid may be in another frame (odom) than the static map."""
        p = RC.merged({})
        g = GridSpec.covering((0, -10), (30, 10), 0.2)
        X, Y = g.centers()
        cls = np.full(g.shape, 1, np.uint8)
        reasons = np.zeros(g.shape, np.uint16)
        wall = (X > 8) & (X < 14) & (np.abs(Y - 2.0) < 0.15)
        grass = (X > 8) & (X < 14) & (Y < -2.0) & (Y > -3.0)            # lethal only for its surface
        cls[wall | grass] = 3
        reasons[wall] = 1
        reasons[grass] = 16
        static = (g, RC.static_obstacle_mask(cls, reasons, g.res, 0.5))
        self.assertTrue(static[1][wall].all() and not static[1][grass].any())
        person = (np.hypot(X - 11.0, Y + 1.5) < 0.25)
        behind = (np.hypot(X - 7.0, Y) < 0.25)                           # 2 m behind the rear bumper
        on_grass = (np.hypot(X - 10.3, Y + 2.5) < 0.25)
        pose = (10.0, 0.0, 0.0)
        for ang, off in ((0.0, (0.0, 0.0)), (0.6, (3.0, -2.0))):          # live grid = map, then a rotated odom frame
            Tg = np.eye(4)
            c, s_ = np.cos(ang), np.sin(ang)
            Tg[:2, :2] = [[c, -s_], [s_, c]]
            Tg[:2, 3] = off

            def live_of(mask_map, shift=(0.0, 0.0)):
                lg = GridSpec.covering((-20, -20), (40, 40), 0.2)
                P = RC.transform_xy(Tg, np.c_[X[mask_map] + shift[0], Y[mask_map] + shift[1]])
                lethal = np.zeros(lg.shape, bool)
                i, j, ok = lg.index(P)
                lethal[j[ok], i[ok]] = True
                return {"grid": lg, "lethal": lethal, "T_grid_map": Tg}
            d, n = RC.unexpected_obstacles(pose, live_of(wall, (0.0, 0.3)), static, p)      # wall seen 0.3 m off
            self.assertEqual(n, 0)
            d, n = RC.unexpected_obstacles(pose, live_of(wall), None, p)                    # no static map
            self.assertGreater(n, 0)
            self.assertAlmostEqual(d, 2.0 - 0.15 - 0.335, delta=0.25)
            d, n = RC.unexpected_obstacles(pose, live_of(wall | person | behind), static, p)
            self.assertGreaterEqual(n, 3)
            self.assertAlmostEqual(d, 1.5 - 0.25 - 0.335, delta=0.25)
            d, n = RC.unexpected_obstacles(pose, live_of(behind | on_grass), static, p)     # person on the grass counts
            self.assertAlmostEqual(d, 2.5 - 0.25 - 0.335, delta=0.25)
            d, n = RC.unexpected_obstacles(pose, live_of(behind), static, p)
            self.assertEqual(n, 0)


def closed_edges(m):
    """Edges the mission keeps its route out of."""
    return {z["edge"] for z in m.closed}


class FakeLive(object):
    def __init__(self):
        self.grid = GridSpec.covering((-5, -10), (70, 50), 0.2)
        self.lethal = np.zeros(self.grid.shape, bool)
        self.unknown = np.zeros(self.grid.shape, bool)

    def obs(self, t):
        return {"grid": self.grid, "lethal": self.lethal, "unknown": self.unknown, "T_grid_map": np.eye(4), "t": t}


class TestMission(unittest.TestCase):
    def setUp(self):
        self.router = RC.GraphRouter(graph())
        self.logs = []
        self.m = M.Mission(self.router, {"blocked_wait_s": 3.0, "resume_ok_s": 1.0},
                           log=lambda s: self.logs.append(s))
        self.live = FakeLive()

    def run_to(self, t0, t1, xy_fn, status="OK", joy=False, ctrl=None, dt=0.2):
        cmds = []
        t = t0
        while t < t1 - 1e-9:
            xy = xy_fn(t)
            obs = {"pose": (xy[0], xy[1], 0.0), "pose_t": t, "loc_status": status, "loc_t": t, "joy": joy,
                   "ctrl": ctrl or {"state": "active"}, "ctrl_new": False, "live": self.live.obs(t)}
            cmds += self.m.tick(t, obs)
            t += dt
        return cmds

    def test_follow_to_goal(self):
        ok, msg, route = self.m.start(0.0, {"mode": "via", "points": [(30, 0), (60, 20)]}, robot_xy=(1.0, 0.0))
        self.assertTrue(ok, msg)
        cmds = self.run_to(0.0, 1.0, lambda t: (1.0, 0.0))
        self.assertEqual(self.m.state, M.FOLLOWING)
        self.assertTrue(any(c[0] == "send_path" for c in cmds))
        self.assertTrue(("speed_limit", 0.5) in cmds)
        L = route.length

        def pos(t):
            s = min((t - 1.0) * 0.5, L)
            k = route.index_at(s)
            return route.x[k], route.y[k]
        cmds = self.run_to(1.0, 1.0 + L / 0.5 + 2.0, pos)
        self.assertEqual(self.m.state, M.SUCCEEDED)
        self.assertTrue(any(c[0] == "done" and c[1] == M.SUCCEEDED for c in cmds))

    def test_out_and_back_leg_by_leg(self):
        """A route out to a waypoint and back: the controller never gets a path past the waypoint before reaching it, and
        a blockage just before it is not "detoured" onto the way back (nightly 2026-12-04..06, sim seed 33708)."""
        m = self.m
        ok, msg, route = m.start(0.0, {"mode": "via", "points": [(20, 0), (2, 0)]}, robot_xy=(1.0, 0.0))
        self.assertTrue(ok, msg)
        sent = [c for c in self.run_to(0.0, 1.0, lambda t: (1.0, 0.0)) if c[0] == "send_path"]
        np.testing.assert_allclose(sent[-1][1][-1][:2], (20.0, 0.0), atol=0.3)
        cmds = self.run_to(1.0, 30.0, lambda t: (1.0 + 0.5 * (t - 1.0), 0.0))
        self.assertFalse(any(c[0] == "send_path" for c in cmds))
        X, Y = self.live.grid.centers()
        self.live.lethal = (np.abs(X - 19.4) < 0.4) & (np.abs(Y) < 0.5)
        self.run_to(30.0, 31.0, lambda t: (15.5, 0.0))
        self.assertEqual(m.state, M.BLOCKED)
        self.live.lethal = np.zeros(self.live.grid.shape, bool)
        self.run_to(31.0, 32.0, lambda t: (15.5, 0.0))
        self.assertEqual(m.state, M.FOLLOWING)
        cmds = self.run_to(32.0, 42.0, lambda t: (min(15.5 + 0.5 * (t - 32.0), 19.8), 0.0))
        sent = [c for c in cmds if c[0] == "send_path"]
        self.assertEqual(len(sent), 1)
        np.testing.assert_allclose(sent[0][1][0][:2], (20.0, 0.0), atol=0.3)
        np.testing.assert_allclose(sent[0][1][-1][:2], (2.0, 0.0), atol=0.3)
        self.run_to(42.0, 80.0, lambda t: (max(19.8 - 0.5 * (t - 42.0), 2.0), 0.0))
        self.assertEqual(m.state, M.SUCCEEDED)

    def test_detour_checked_while_driven(self):
        """More of the obstacle appears on the detour itself: planned again at once, not after stuck_s (nightly
        2026-12-07, sim seed 34001: a wall seen only in part when the detour was planned)."""
        m = self.m
        m.start(0.0, {"mode": "via", "points": [(30, 0)]}, robot_xy=(1.0, 0.0))
        X, Y = self.live.grid.centers()
        self.live.lethal = (np.abs(X - 12.0) < 0.2) & (Y > -0.3) & (Y < 8.0)
        self.run_to(0.0, 12.0, lambda t: (1.0 + 0.5 * t, 0.0))
        self.assertEqual(m.state, M.DETOUR)
        self.run_to(12.0, 16.0, lambda t: (7.0, 0.0))
        self.assertEqual(m.state, M.DETOUR)                     # free: kept
        self.live.lethal = (np.abs(X - 12.0) < 0.2) & (np.abs(Y) < 8.0)
        self.run_to(16.0, 17.0, lambda t: (7.0, 0.0))
        self.assertEqual(m.state, M.BLOCKED)

    def test_stuck_near_a_fold_turns_back(self):
        """No progress within goal_stuck_tol_m of the waypoint: as at the goal, close enough; the route goes on."""
        m = self.m
        m.start(0.0, {"mode": "via", "points": [(20, 0), (2, 0)]}, robot_xy=(17.0, 0.0))
        self.run_to(0.0, 40.0, lambda t: (min(17.0 + 0.5 * t, 18.9), 0.0))
        self.assertEqual((m.state, m.tracker.last_leg, m.reroutes), (M.FOLLOWING, True, 0))

    def test_progress_watchdog_after_reroute(self):
        """The no-progress watchdog restarts with the re-route's own arc length (sim seed 33708: "no progress for 30 s"
        while driving at 0.5 m/s, because the old route's progress was larger)."""
        m = self.m
        m.start(0.0, {"mode": "via", "points": [(59, 30)], "allow_inferred": True}, robot_xy=(1.0, 0.0))
        self.run_to(0.0, 50.0, lambda t: (1.0 + 0.5 * t, 0.0))
        self.assertGreater(m.tracker.s, 20.0)
        self.run_to(50.0, 85.0, lambda t: (26.0, 0.0))                       # stuck: re-routed without the edge
        self.assertEqual((m.state, m.reroutes), (M.FOLLOWING, 1))
        r = m.route
        t0 = 85.0

        def pos(t):
            k = r.index_at((t - t0) * 0.4)
            return r.x[k], r.y[k]
        self.run_to(t0, t0 + 45.0, pos)
        self.assertEqual((m.state, m.reroutes), (M.FOLLOWING, 1))
        self.assertEqual(sum("no progress" in s for s in self.logs), 1, self.logs)

    def test_beside_the_end_is_not_the_goal(self):
        """The operator leaves the robot 1.7 m beside the route's end: it drives there (fuzz v3 seed 3381474)."""
        m = self.m
        m.start(0.0, {"mode": "via", "points": [(20, 0)]}, robot_xy=(12.0, 0.0))
        self.run_to(0.0, 12.0, lambda t: (12.0 + 0.5 * t, 0.0))
        self.run_to(12.0, 13.0, lambda t: (20.0, 1.7), joy=True)
        self.run_to(13.0, 13.4, lambda t: (20.0, 1.7))
        m.resume(13.4)
        cmds = self.run_to(13.4, 15.0, lambda t: (20.0, 1.7))
        self.assertEqual(m.state, M.FOLLOWING)
        self.assertTrue(any(c[0] == "send_path" for c in cmds))
        self.run_to(15.0, 18.0, lambda t: (20.0, max(1.7 - 0.8 * (t - 15.0), 0.1)))
        self.assertEqual(m.state, M.SUCCEEDED)

    def test_refuse_inferred_and_wait_ok(self):
        ok, msg, _ = self.m.start(0.0, {"mode": "via", "points": [(30, 41)], "allow_inferred": False},
                                  robot_xy=(55, 41))
        # inferred north edge: the planner goes around (driven only) or refuses
        if ok:
            self.assertEqual(self.m.route.inferred_length(), 0.0)
        ok, msg, _ = self.m.start(0.0, {"mode": "edges", "edges": [3], "allow_inferred": False}, robot_xy=(59, 40))
        self.assertFalse(ok)
        # start waits for OK
        ok, _, _ = self.m.start(0.0, {"mode": "via", "points": [(30, 0)]}, robot_xy=(1, 0))
        self.run_to(0.0, 2.0, lambda t: (1, 0), status="DEGRADED")
        self.assertEqual(self.m.state, M.WAIT_LOC)
        self.run_to(2.0, 3.0, lambda t: (1, 0), status="OK")
        self.assertEqual(self.m.state, M.FOLLOWING)

    def test_lost_degraded_override(self):
        self.m.start(0.0, {"mode": "via", "points": [(30, 0)]}, robot_xy=(1, 0))
        self.run_to(0.0, 1.0, lambda t: (1, 0))
        cmds = self.run_to(1.0, 2.0, lambda t: (2, 0), status="DEGRADED")
        self.assertIn(("speed_limit", 0.25), cmds)
        cmds = self.run_to(2.0, 3.0, lambda t: (2, 0), status="LOST")
        self.assertEqual(self.m.state, M.STOPPED_LOC)
        self.assertIn(("stop",), cmds)
        self.run_to(3.0, 3.6, lambda t: (2, 0), status="OK")
        self.assertEqual(self.m.state, M.STOPPED_LOC)       # resume_ok_s = 1 s
        cmds = self.run_to(3.6, 4.6, lambda t: (2, 0), status="OK")
        self.assertEqual(self.m.state, M.FOLLOWING)
        self.assertTrue(any(c[0] == "send_path" for c in cmds))
        cmds = self.run_to(4.6, 5.0, lambda t: (2, 0), joy=True)
        self.assertEqual(self.m.state, M.OVERRIDE)
        self.run_to(5.0, 6.0, lambda t: (2, 0), joy=False)
        self.assertEqual(self.m.state, M.PAUSED)
        self.assertTrue(self.m.resume(6.0))
        self.run_to(6.0, 7.0, lambda t: (2, 0))
        self.assertEqual(self.m.state, M.FOLLOWING)

    def test_stop_pause_and_gate_hold(self):
        m = M.Mission(self.router, {"stuck_s": 10.0}, log=lambda s: None)
        self.m = m
        m.start(0.0, {"mode": "via", "points": [(30, 0)]}, robot_xy=(1, 0))
        self.run_to(0.0, 1.0, lambda t: (1, 0))
        self.assertEqual(m.state, M.FOLLOWING)
        # the gate's STOP pauses the route; a long pause must not count as a stall after the resume
        self.assertTrue(m.pause(1.0, "stop"))
        self.assertEqual((m.state, m.feedback()["paused_by"]), (M.PAUSED, "stop"))
        cmds = self.run_to(1.0, 40.0, lambda t: (1, 0))
        self.assertIn(("stop",), cmds)
        self.assertTrue(m.resume(40.0))
        cmds = self.run_to(40.0, 45.0, lambda t: (1 + (t - 40.0) * 0.4, 0))
        self.assertEqual(m.state, M.FOLLOWING)
        self.assertTrue(any(c[0] == "send_path" for c in cmds))
        # dead-man released: HELD (controller stopped, no stall / re-route however long), back at once when held
        def held(t0, t1, hold):
            out, t = [], t0
            while t < t1 - 1e-9:
                out += m.tick(t, {"pose": (3.0, 0.0, 0.0), "pose_t": t, "loc_status": "OK", "loc_t": t, "joy": False,
                                  "ctrl": {"state": "active"}, "ctrl_new": False, "live": self.live.obs(t),
                                  "hold": hold})
                t += 0.2
            return out
        cmds = held(45.0, 90.0, "deadman_released")
        self.assertEqual(m.state, M.HELD)
        self.assertEqual(m.feedback()["hold"], "deadman_released")
        self.assertEqual(cmds[:2], [("stop",), ("speed_limit", 0.0)])
        self.assertFalse(any(c[0] in ("send_path", "done") for c in cmds))
        cmds = held(90.0, 90.2, None)
        self.assertEqual(m.state, M.FOLLOWING)
        self.assertTrue(any(c[0] == "send_path" for c in cmds))
        cmds = held(90.2, 95.0, None)                              # driving again: no immediate stall
        self.assertEqual(m.state, M.FOLLOWING)
        # a hold before the route was ever sent goes back to waiting for localization
        m.start(100.0, {"mode": "via", "points": [(30, 0)]}, robot_xy=(1, 0))
        held(100.0, 101.0, "e_stop")
        self.assertEqual(m.state, M.HELD)
        held(101.0, 101.2, None)
        self.assertEqual(m.state, M.FOLLOWING)

    def tick(self, m, t0, t1, xy_fn, dt=0.2, **extra):
        out, t = [], t0
        while t < t1 - 1e-9:
            xy = xy_fn(t)
            obs = {"pose": (xy[0], xy[1], 0.0), "pose_t": t, "loc_status": "OK", "loc_t": t, "joy": False,
                   "ctrl": {"state": "active"}, "ctrl_new": False, "live": self.live.obs(t)}
            obs.update(extra)
            out += m.tick(t, obs)
            t += dt
        return out

    def test_takeover_resume_with_fresh_deadman_press(self):
        m = M.Mission(self.router, {}, log=lambda s: None)
        m.start(0.0, {"mode": "via", "points": [(30, 0)]}, robot_xy=(1, 0))
        self.tick(m, 0.0, 1.0, lambda t: (1, 0), deadman_presses=4)
        self.assertEqual(m.state, M.FOLLOWING)
        # takeover (L1 + stick): the operator drives the robot 10 m ahead, keeping L2 held the whole time
        self.tick(m, 1.0, 6.0, lambda t: (1 + 2 * (t - 1.0), 0), joy=True, deadman_presses=4)
        self.assertEqual(m.state, M.OVERRIDE)
        self.tick(m, 6.0, 8.0, lambda t: (11, 0), deadman_presses=4)
        self.assertEqual((m.state, m.paused_by), (M.PAUSED, "joystick"))     # L2 still held: no surprise restart
        # STOP latched meanwhile: a dead-man press does not resume
        self.tick(m, 8.0, 9.0, lambda t: (11, 0), deadman_presses=5, stop_latched=True)
        self.assertEqual((m.state, m.paused_by), (M.PAUSED, "stop"))
        self.tick(m, 9.0, 10.0, lambda t: (11, 0), deadman_presses=6, stop_latched=False)
        self.assertEqual(m.state, M.PAUSED)
        self.assertTrue(m.resume(10.0))                                       # the STOP release resumes it
        cmds = self.tick(m, 10.0, 10.4, lambda t: (11, 0), deadman_presses=6)
        self.assertEqual(m.state, M.FOLLOWING)
        sent = [c for c in cmds if c[0] == "send_path"][0][1]
        self.assertGreater(sent[0][0], 10.0)        # rejoined ahead, where the operator left it (not back at 1 m)
        # another takeover, then a fresh press after it ended resumes it
        self.tick(m, 10.4, 11.0, lambda t: (11.5, 0), joy=True, deadman_presses=6)
        self.tick(m, 11.0, 12.0, lambda t: (12, 0), deadman_presses=6)
        self.assertEqual(m.state, M.PAUSED)
        cmds = self.tick(m, 12.0, 12.4, lambda t: (12, 0), deadman_presses=7)
        self.assertEqual(m.state, M.FOLLOWING)
        self.assertTrue(any(c[0] == "send_path" for c in cmds))
        # a pause from the GUI is not resumed by the dead-man (only by «Reanudar»)
        m.pause(13.0)
        self.tick(m, 13.0, 14.0, lambda t: (12.5, 0), deadman_presses=8)
        self.assertEqual((m.state, m.paused_by), (M.PAUSED, "request"))

    def test_rejoin_off_route_connector(self):
        m = M.Mission(self.router, {}, log=lambda s: None)
        m.start(0.0, {"mode": "via", "points": [(59, 0), (60, 30)]}, robot_xy=(5, 0))
        self.tick(m, 0.0, 1.0, lambda t: (5, 0))
        L0 = m.route.length
        # takeover: the operator drives 6 m off the route (north) and 10 m along it
        self.tick(m, 1.0, 3.0, lambda t: (10 + 2 * (t - 1.0), 3 * (t - 1.0)), joy=True)
        self.tick(m, 3.0, 4.0, lambda t: (15, 6))
        self.assertEqual(m.state, M.PAUSED)
        self.assertTrue(m.resume(4.0))
        cmds = self.tick(m, 4.0, 4.4, lambda t: (15, 6))
        self.assertEqual(m.state, M.FOLLOWING)
        new = [c[1] for c in cmds if c[0] == "route"]
        self.assertEqual(len(new), 1)                                         # a connector was spliced in
        self.assertLess(new[0].length, L0)                                    # ... and the route starts ahead
        self.assertLess(np.hypot(new[0].x[0] - 15, new[0].y[0] - 6), 8.0)

    def test_resume_through_hold_rejoins(self):
        """A resume that waits in HELD (dead-man not yet pressed) still rejoins the route ahead through a connector
        when the operator drove the robot off it (fuzz seed 519, fixed 2026-12-03)."""
        m = M.Mission(self.router, {}, log=lambda s: None)
        m.start(0.0, {"mode": "via", "points": [(59, 0), (60, 30)]}, robot_xy=(5, 0))
        self.tick(m, 0.0, 1.0, lambda t: (5, 0))
        L0 = m.route.length
        self.tick(m, 1.0, 3.0, lambda t: (10 + 2 * (t - 1.0), 3 * (t - 1.0)), joy=True)
        self.tick(m, 3.0, 4.0, lambda t: (15, 6))
        self.assertTrue(m.resume(4.0))
        self.tick(m, 4.0, 5.0, lambda t: (15, 6), hold="deadman_released")
        self.assertEqual(m.state, M.HELD)
        cmds = self.tick(m, 5.0, 5.4, lambda t: (15, 6))
        self.assertEqual(m.state, M.FOLLOWING)
        new = [c[1] for c in cmds if c[0] == "route"]
        self.assertEqual(len(new), 1)                                         # the connector, as without the hold
        self.assertLess(new[0].length, L0)

    def test_controller_failures_no_livelock(self):
        """The controller keeps failing where the live layer shows nothing (a pinch TEB cannot pass): after the
        retries it is a "stuck" blockage (not cleared by the empty live layer, no detour), re-routed after
        blocked_wait_s; never FOLLOWING <-> BLOCKED for ever (fuzz seeds 15 / 46 / 108 / 350, fixed 2026-12-03)."""
        m = M.Mission(self.router, {"blocked_wait_s": 3.0}, log=lambda s: None)
        m.start(0.0, {"mode": "via", "points": [(59, 0)]}, robot_xy=(5, 0))
        X, Y = self.live.grid.centers()
        # walls 0.45 m either side of the path: the blockage check (footprint shrunk 0.05 m) sees nothing, a detour
        # (obstacles inflated 0.45 m) has no room: only the controller knows it cannot pass
        self.live.lethal[(np.abs(np.abs(Y) - 0.5) < 0.1) & (X > 2) & (X < 14)] = True
        states, t = [], 0.0
        while t < 40.0:
            fail = abs((t + 1e-6) % 2.0) < 0.2 and t > 1.0          # a failure every 2 s
            self.tick(m, t, t + 0.2, lambda tt: (5, 0), ctrl={"state": "failed" if fail else "active",
                                                              "outcome": 104}, ctrl_new=fail)
            states.append(m.state)
            t += 0.2
        flips = sum(1 for a, b in zip(states[:-1], states[1:]) if a != b)
        self.assertLessEqual(flips, 6, [b for a, b in zip(states[:-1], states[1:]) if a != b])
        self.assertTrue(m.closed or m.state in (M.FAILED, M.BLOCKED), (m.state, m.closed))
        self.live.lethal[:] = False

    def test_reroute_edge_choice(self):
        """A blockage on a route segment without a graph edge (the approach from an off-graph robot) re-routes without
        the nearest edge instead of giving up; a blockage on an edge already closed (boxed in on the way back) does
        not re-route without it again (testing agent's fuzz v3 "reroute" checks, fixed 2026-12-03)."""
        m = M.Mission(self.router, {}, log=lambda s_: None)
        ok, msg, r = m.start(0.0, {"mode": "via", "points": [(59, 0)]}, robot_xy=(5, -4))
        self.assertTrue(ok, msg)
        self.assertEqual(r.segments[0]["kind"], "approach")
        self.assertEqual(self.router.blockage(r, 1.0)["edge"], 0)
        m.closed.append(self.router.blockage(r, 1.0))
        cmds = m._reroute(1.0, 0.5, (5, -4, 0.0), 1.0, [])
        self.assertEqual(m.reroutes, 0)
        self.assertIn(m.state, (M.FAILED, M.BLOCKED))
        self.assertIn("closed already", m.message)

    def test_detour_then_reroute(self):
        self.m.start(0.0, {"mode": "via", "points": [(59, 0), (59, 30)]}, robot_xy=(5, 0))
        self.run_to(0.0, 1.0, lambda t: (5, 0))
        X, Y = self.live.grid.centers()
        self.live.lethal[(np.abs(X - 9.5) < 0.3) & (np.abs(Y - 0.3) < 0.4)] = True     # small obstacle on the path
        cmds = self.run_to(1.0, 1.4, lambda t: (5, 0))
        self.assertEqual(self.m.state, M.DETOUR)
        self.assertTrue(any(c[0] == "send_path" and c[2] == "detour" for c in cmds))
        ll = np.array(self.m.feedback()["detour_latlon"])                    # drawable: from the robot, beside the
        E = EnuFrame.from_dict(GEOREF).to_enu(ll[:, 0], ll[:, 1], np.full(len(ll), GEOREF["alt0_m"]))   # obstacle ...
        self.assertLess(np.hypot(E[0, 0] - 5, E[0, 1]), 0.5)
        self.assertGreater(np.abs(E[:, 1]).max(), 0.3)
        self.assertTrue(9.5 < E[-1, 0] < 20 and abs(E[-1, 1]) < 0.5, E[-1])      # ... and back on the route
        # robot goes past it: back to following
        self.run_to(1.4, 3.0, lambda t: (5 + (t - 1.4) * 5, 0))
        self.assertEqual(self.m.state, M.FOLLOWING)
        self.assertIsNone(self.m.feedback()["detour_latlon"])
        # wall across the corridor at x = 20 (south edge 0 -> 1): blocked, wait, re-route via the west side
        self.live.lethal[(np.abs(X - 20) < 0.3) & (np.abs(Y) < 4)] = True
        cmds = self.run_to(3.0, 3.4, lambda t: (15, 0))
        self.assertEqual(self.m.state, M.BLOCKED)
        self.assertIn(("stop",), cmds)
        cmds = self.run_to(3.4, 7.0, lambda t: (15, 0))
        self.assertEqual(self.m.state, M.FAILED)     # the only alternative is the inferred north edge
        # same with inferred edges allowed: re-routes
        m2 = M.Mission(self.router, {"blocked_wait_s": 3.0}, log=lambda s: self.logs.append(s))
        self.m = m2
        m2.start(0.0, {"mode": "via", "points": [(59, 0), (59, 30)], "allow_inferred": True}, robot_xy=(15, 0))
        cmds = self.run_to(0.0, 5.0, lambda t: (15, 0))
        # re-routed back along edge 0 (where the first obstacle still is: detour around it) then west / north
        self.assertIn(m2.state, (M.FOLLOWING, M.DETOUR), self.logs[-3:])
        self.assertTrue(any("re-routed round the blockage at edge 0" in s for s in self.logs))
        self.assertEqual(closed_edges(m2), {0})
        self.assertEqual(m2.route.edges()[:3], [0, 4, 3])
        self.assertTrue(any(c[0] == "route" for c in cmds))


    def test_two_blockages_no_livelock(self):
        """A detourable blockage 3 m ahead and an undetourable wall 8 m ahead (the user's sim, 2026-12-02: BLOCKED <->
        DETOUR every 2 s, the wait reset each cycle, never re-routed): no detour is taken into the wall, the wait keeps
        counting, and the route is re-routed on the graph after blocked_wait_s."""
        X, Y = self.live.grid.centers()

        def scene():
            self.live.lethal[:] = False
            self.live.lethal[(np.abs(X - 8.5) < 0.3) & (np.abs(Y - 0.3) < 0.4)] = True      # 3 m ahead, detourable
            self.live.lethal[(np.abs(X - 13.5) < 0.3) & (np.abs(Y) < 4)] = True             # 8 m ahead, wall
        m = M.Mission(self.router, {"blocked_wait_s": 3.0}, log=lambda s: self.logs.append(s))
        self.m = m
        m.start(0.0, {"mode": "via", "points": [(59, 0), (59, 30)], "allow_inferred": True}, robot_xy=(5, 0))
        self.run_to(0.0, 1.0, lambda t: (5, 0))
        self.assertEqual(m.state, M.FOLLOWING)
        scene()
        states, fbs = [], []
        t = 1.0
        while t < 4.6:                                 # the robot does not move (the livelock case)
            self.run_to(t, t + 0.2, lambda t: (5, 0))
            states.append(m.state)
            fbs.append(m.feedback())
            t += 0.2
            if any("re-routed round the blockage at edge 0" in s for s in self.logs):
                break
        self.assertNotIn(M.DETOUR, states)            # a detour that runs into the wall is not a detour
        self.assertTrue(any("re-routed round the blockage at edge 0" in s for s in self.logs), self.logs[-6:])
        self.assertEqual(closed_edges(m), {0})
        self.assertLessEqual(t, 1.0 + 3.0 + 0.8)      # after blocked_wait_s, not later
        blocked = [f for f in fbs if f["state"] == M.BLOCKED]
        self.assertTrue(blocked and blocked[0]["reroute_in_s"] is not None and blocked[0]["reroute_in_s"] <= 3.0)
        self.assertLess(blocked[-1]["reroute_in_s"], blocked[0]["reroute_in_s"])        # counts down
        # the wait survives re-entries: a detour accepted and the same blockage found again keeps t_blocked
        m2 = M.Mission(self.router, {"blocked_wait_s": 3.0, "detour_chain_max": 0}, log=lambda s: self.logs.append(s))
        self.m = m2
        self.live.lethal[:] = False
        m2.start(0.0, {"mode": "via", "points": [(59, 0), (59, 30)], "allow_inferred": True}, robot_xy=(5, 0))
        self.run_to(0.0, 1.0, lambda t: (5, 0))
        scene()
        n0 = len(self.logs)
        self.run_to(1.0, 5.0, lambda t: (5, 0))
        seq = self.logs[n0:]
        self.assertTrue(any("-> DETOUR" in s for s in seq), seq)       # the old behaviour: detour into the wall ...
        self.assertTrue(any("re-routed round the blockage at edge 0" in s for s in seq), seq[-6:])   # ... but the wait kept counting

    def test_long_reroute_needs_operator(self):
        """A re-route longer than max(reroute_max_factor x the remaining length, the remaining + reroute_max_extra_m)
        is not taken silently (sim 2026-12-03 seed 129: 104 m -> 1074 m): BLOCKED, no_alternative "long_reroute",
        nothing closed yet; continues on the old route if it clears; taken when the operator accepts it."""
        X, Y = self.live.grid.centers()
        wall = (np.abs(X - 20) < 0.3) & (np.abs(Y) < 4)
        for accept in (False, True):
            self.live.lethal[:] = False
            m = M.Mission(self.router, {"blocked_wait_s": 2.0, "reroute_max_factor": 1.2, "reroute_max_extra_m": 10.0},
                          log=lambda s: self.logs.append(s))
            self.m = m
            self.assertFalse(m.accept_reroute(0.0))
            m.start(0.0, {"mode": "via", "points": [(59, 0), (59, 30)], "allow_inferred": True}, robot_xy=(15, 0))
            self.run_to(0.0, 1.0, lambda t: (15, 0))
            rem = m.route.length - m.tracker.s
            self.live.lethal[wall] = True
            self.run_to(1.0, 5.0, lambda t: (15, 0))
            fb = m.feedback()
            self.assertEqual(m.state, M.BLOCKED, m.message)
            self.assertEqual(fb["no_alternative"], "long_reroute")
            self.assertIsNone(fb["reroute_in_s"])
            lr = fb["long_reroute"]
            self.assertGreater(lr["length_m"], lr["cap_m"])
            ll = np.array(lr["path_latlon"])                             # the detour, drawable before accepting
            self.assertEqual(ll.shape[1], 2)
            self.assertTrue(2 <= len(ll) <= 300, len(ll))
            E = EnuFrame.from_dict(GEOREF).to_enu(ll[:, 0], ll[:, 1], np.full(len(ll), GEOREF["alt0_m"]))
            self.assertLess(np.hypot(E[0, 0] - 15, E[0, 1]), 2.0)          # from the robot ...
            self.assertGreater(E[:, 1].max(), 25.0)                        # ... round the block (north side)
            self.assertAlmostEqual(lr["cap_m"], max(1.2 * rem, rem + 10.0), delta=1.0)
            self.assertEqual((m.reroutes, closed_edges(m)), (0, set()))      # nothing spent before the operator decides
            self.run_to(5.0, 7.0, lambda t: (15, 0))
            self.assertEqual(m.state, M.BLOCKED)                         # waits (no FAILED, no silent re-route)
            if not accept:
                self.live.lethal[:] = False                              # cleared: the old route, no card left
                self.run_to(7.0, 7.6, lambda t: (15, 0))
                self.assertEqual(m.state, M.FOLLOWING)
                self.assertIsNone(m.feedback()["long_reroute"])
                self.assertEqual(m.reroutes, 0)
                continue
            self.assertTrue(m.accept_reroute(7.0))
            cmds = self.run_to(7.0, 7.4, lambda t: (15, 0))
            self.assertIn(m.state, (M.FOLLOWING, M.DETOUR), m.message)
            self.assertEqual((m.reroutes, closed_edges(m)), (1, {0}))
            self.assertEqual(m.route.edges()[:3], [0, 4, 3])
            self.assertTrue(any(c[0] == "route" for c in cmds))
            self.assertIsNone(m.code)
        # default limit (3 x 74 m left): the same re-route is taken by itself (test_detour_then_reroute)
        self.assertGreater(M.Mission(self.router).reroute_cap(74.0), 200.0)
        self.assertIsNone(M.Mission(self.router, {"reroute_max_factor": 0}).reroute_cap(74.0))

    def test_blocked_no_alternative_waits_for_operator(self):
        """blocked_no_alternative "wait" (route_manager.yaml): no re-route left -> BLOCKED with no_alternative (not
        FAILED); continues by itself when the path clears."""
        m = M.Mission(self.router, {"blocked_wait_s": 2.0, "blocked_no_alternative": "wait"},
                      log=lambda s: self.logs.append(s))
        self.m = m
        m.start(0.0, {"mode": "via", "points": [(59, 0), (59, 30)]}, robot_xy=(15, 0))
        self.run_to(0.0, 1.0, lambda t: (15, 0))
        X, Y = self.live.grid.centers()
        self.live.lethal[(np.abs(X - 20) < 0.3) & (np.abs(Y) < 4)] = True
        self.run_to(1.0, 5.0, lambda t: (15, 0))
        self.assertEqual(m.state, M.BLOCKED)
        fb = m.feedback()
        self.assertIn(fb["no_alternative"], ("blocked", "alternative_inferred"))
        self.assertIsNone(fb["reroute_in_s"])
        self.run_to(5.0, 7.0, lambda t: (15, 0))
        self.assertEqual(m.state, M.BLOCKED)                       # waits (no FAILED, no re-route loop)
        self.live.lethal[:] = False
        self.run_to(7.0, 7.6, lambda t: (15, 0))
        self.assertEqual(m.state, M.FOLLOWING)
        self.assertIsNone(m.feedback()["no_alternative"])

    def test_final_heading_turn_in_place(self):
        """final_yaw_deg: at the goal the robot turns in place (ALIGNING, an "align" exe_path goal) when the swept
        footprint is free; with an obstacle beside the goal the turn is skipped and the route ends goal_reached_no_turn."""
        X, Y = self.live.grid.centers()
        g = self.live.grid
        P = np.array([[20.0, 0.0, 0.0]])
        rp = RC.merged({})
        live = self.live.obs(0.0)
        self.assertEqual(RC.turn_room(P[0], np.pi / 2, rp, live)[0], True)
        self.live.lethal[(np.abs(X - 20.0) < 0.1) & (np.abs(Y - 0.55) < 0.1)] = True   # beside: hit by the turn only
        ok, why = RC.turn_room(P[0], np.pi / 2, rp, live)
        self.assertFalse(ok)
        self.assertIn("live obstacle", why)
        self.live.lethal[:] = False
        self.live.lethal[(np.abs(X - 20.0) < 0.1) & (np.abs(Y - 0.2) < 0.1)] = True    # under the robot: map noise
        self.assertTrue(RC.turn_room(P[0], np.pi / 2, rp, live)[0])
        static = (g, self.live.lethal.copy())
        self.live.lethal[:] = False
        self.assertTrue(RC.turn_room(P[0], np.pi / 2, rp, None, static)[0])
        static[1][(np.abs(X - 20.4) < 0.1) & (np.abs(Y + 0.5) < 0.1)] = True
        self.assertFalse(RC.turn_room(P[0], np.pi / 2, rp, None, static)[0])

        def drive(m, t0, t1, yaw_fn, xy=(29.5, 0.0), ctrl=None):
            cmds, t = [], t0
            while t < t1 - 1e-9:
                obs = {"pose": (xy[0], xy[1], yaw_fn(t)), "pose_t": t, "loc_status": "OK", "loc_t": t, "joy": False,
                       "ctrl": ctrl or {"state": "active"}, "ctrl_new": False, "live": self.live.obs(t)}
                cmds += m.tick(t, obs)
                t += 0.2
            return cmds
        m = M.Mission(self.router, {}, log=lambda s: self.logs.append(s))
        ok, msg, route = m.start(0.0, {"mode": "via", "points": [(29.5, 0.0)], "final_yaw_deg": 90.0}, robot_xy=(25, 0))
        self.assertTrue(ok, msg)
        drive(m, 0.0, 1.0, lambda t: 0.0, xy=(25.0, 0.0))
        cmds = drive(m, 1.0, 1.4, lambda t: 0.0)                         # at the goal, heading east
        self.assertEqual(m.state, M.ALIGNING, self.logs[-3:])
        al = [c for c in cmds if c[0] == "send_path" and c[2] == "align"]
        self.assertTrue(al)
        self.assertAlmostEqual(al[0][1][-1][2], np.pi / 2)
        self.assertEqual(m.feedback()["final_yaw_deg"], 90.0)
        drive(m, 1.4, 3.0, lambda t: min((t - 1.4) * 1.2, np.pi / 2))     # turning
        self.assertEqual((m.state, m.code), (M.SUCCEEDED, "goal_reached"))
        # no room: an obstacle beside the goal
        self.live.lethal[(np.abs(X - 29.5) < 0.1) & (np.abs(Y - 0.55) < 0.1)] = True
        m = M.Mission(self.router, {}, log=lambda s: self.logs.append(s))
        m.start(0.0, {"mode": "via", "points": [(29.5, 0.0)], "final_yaw_deg": 90.0}, robot_xy=(25, 0))
        drive(m, 0.0, 1.0, lambda t: 0.0, xy=(25.0, 0.0))
        drive(m, 1.0, 1.6, lambda t: 0.0)
        self.assertEqual((m.state, m.code), (M.SUCCEEDED, "goal_reached_no_turn"))
        self.assertIn("no room to turn", m.message)
        self.live.lethal[:] = False
        # the controller says "reached" (its own yaw tolerance) but the heading is far off: not trusted
        m = M.Mission(self.router, {}, log=lambda s: self.logs.append(s))
        m.start(0.0, {"mode": "via", "points": [(29.5, 0.0)], "final_yaw_deg": 90.0}, robot_xy=(25, 0))
        drive(m, 0.0, 1.0, lambda t: 0.0, xy=(25.0, 0.0))
        drive(m, 1.0, 1.4, lambda t: 0.0)
        self.assertEqual(m.state, M.ALIGNING)
        m.tick(1.6, {"pose": (29.5, 0.0, 0.1), "pose_t": 1.6, "loc_status": "OK", "loc_t": 1.6, "joy": False,
                     "ctrl": {"state": "succeeded"}, "ctrl_new": True, "live": self.live.obs(1.6)})
        self.assertEqual((m.state, m.code), (M.SUCCEEDED, "goal_reached_no_turn"))
        self.assertIn("controller stopped", m.turn_note)
        # the turn times out (controller never gets there)
        m = M.Mission(self.router, {"final_turn_timeout_s": 2.0}, log=lambda s: self.logs.append(s))
        m.start(0.0, {"mode": "via", "points": [(29.5, 0.0)], "final_yaw_deg": -90.0}, robot_xy=(25, 0))
        drive(m, 0.0, 1.0, lambda t: 0.0, xy=(25.0, 0.0))
        drive(m, 1.0, 1.4, lambda t: 0.0)
        self.assertEqual(m.state, M.ALIGNING)
        drive(m, 1.4, 4.0, lambda t: 0.0)
        self.assertEqual((m.state, m.code), (M.SUCCEEDED, "goal_reached_no_turn"))
        # the route GeoJSON carries it
        gj = {"type": "FeatureCollection", "final_yaw_deg": 45.0, "features": [
            {"type": "Feature", "properties": {"order": 0}, "geometry": {"type": "Point", "coordinates": [-0.688, 38.2765]}}]}
        mode, pts, props = RC.parse_geojson(gj, EnuFrame.from_dict(GEOREF))
        self.assertEqual((mode, props["final_yaw_deg"]), ("via", 45.0))

    def test_reroute_destination_blocked(self):
        """The blocked edge is the only way to the destination (it holds it; no other edge within max_snap_m): the
        re-route cannot reach it -> code dest_blocked ("the only known way to the destination is blocked"), not a
        cryptic snap distance."""
        router = RC.GraphRouter(graph(), None, {"max_snap_m": 10.0})
        X, Y = self.live.grid.centers()
        for mode in ("wait", "fail"):
            self.live.lethal[:] = False
            m = M.Mission(router, {"blocked_wait_s": 2.0, "blocked_no_alternative": mode},
                          log=lambda s: self.logs.append(s))
            self.m = m
            m.start(0.0, {"mode": "via", "points": [(15.0, 0.0)], "allow_inferred": True}, robot_xy=(5, 0))
            self.run_to(0.0, 1.0, lambda t: (5, 0))
            self.live.lethal[(np.abs(X - 10) < 0.3) & (np.abs(Y) < 4)] = True
            self.run_to(1.0, 5.0, lambda t: (5, 0))
            fb = m.feedback()
            if mode == "wait":
                self.assertEqual((m.state, fb["no_alternative"]), (M.BLOCKED, "dest_blocked"), self.logs[-3:])
                self.assertEqual(fb["error"]["zone"]["edge"], 0)
                self.assertIn("route blocked at edge 0, the only way to waypoint 1", m.message)
            else:
                self.assertEqual((m.state, m.code), (M.FAILED, "dest_blocked"), self.logs[-3:])
        self.live.lethal[:] = False

    def test_proximity_slowdown_and_stuck(self):
        self.m.start(0.0, {"mode": "via", "points": [(59, 0)]}, robot_xy=(5, 0))
        self.run_to(0.0, 1.0, lambda t: (5, 0))
        X, Y = self.live.grid.centers()
        # a person 1.2 m ahead of the bumper, beside the path (not on it: no blockage, but closer than 2 m)
        self.live.lethal[(np.abs(X - 6.7) < 0.2) & (np.abs(Y + 0.7) < 0.2)] = True
        cmds = self.run_to(1.0, 1.4, lambda t: (5, 0))
        lim = [c[1] for c in cmds if c[0] == "speed_limit"]
        self.assertTrue(lim and 0.15 <= lim[-1] < 0.4, lim)
        self.assertEqual(self.m.state, M.FOLLOWING)
        self.live.lethal[:] = False
        # a wall the static map knows beside the path does not slow it down unless the robot brushes it; in front, or a
        # person standing against it, does (2026-12-17: 0.15 m/s beside every wall at 0.4 m)
        for y, person, lo, hi in ((0.9, False, 0.49, 0.51), (0.5, False, 0.25, 0.35), (0.0, False, 0.15, 0.45), (0.9, True, 0.15, 0.31)):
            m = M.Mission(self.router, {}, log=self.logs.append)
            self.m = m
            wall = (np.abs(Y + y) < 0.11) & (X > (6.5 if y == 0.0 else 0.0)) & (X < 20)
            m.set_static_obstacles(self.live.grid, RC.static_obstacle_mask(np.where(wall, 3, 1).astype(np.uint8), np.where(
                wall, 1, 0).astype(np.uint16), 0.2, 0.5), wall)
            m.start(0.0, {"mode": "via", "points": [(59, 0)]}, robot_xy=(5, 0))
            m.route.narrow[:] = False
            self.live.lethal[:] = wall
            if person:
                self.live.lethal[(np.abs(X - 6.3) < 0.3) & (Y > -0.9) & (Y < -0.35)] = True
            self.run_to(0.0, 1.0, lambda t: (5, 0))
            self.assertTrue(lo <= m.speed <= hi, (y, person, m.speed, m.prox_d))
        self.live.lethal[:] = False
        # no progress for stuck_s while following: handled as a blockage -> re-route / fail, never hangs
        m = M.Mission(self.router, {"stuck_s": 5.0, "blocked_wait_s": 3.0}, log=lambda s: self.logs.append(s))
        self.m = m
        m.start(0.0, {"mode": "via", "points": [(59, 0)]}, robot_xy=(5, 0))
        self.run_to(0.0, 12.0, lambda t: (5, 0))
        self.assertIn(m.state, (M.FAILED, M.FOLLOWING), self.logs[-3:])
        self.assertTrue(any("no progress" in s for s in self.logs))


    def test_stuck_or_blocked_at_the_goal(self):
        """UX review 2026-12-03 (stuck 0.9 m from the goal, then a 1091 m detour offered): no progress or a failing
        controller within goal_stuck_tol_m of the route's end = arrived (SUCCEEDED, code goal_reached_near, why in the
        message); a blockage with less than reroute_min_remaining_m left is never re-routed (BLOCKED, near_goal)."""
        for how in ("stuck", "ctrl"):
            m = M.Mission(self.router, {"stuck_s": 5.0, "blocked_wait_s": 3.0}, log=self.logs.append)
            m.start(0.0, {"mode": "via", "points": [(59, 0)]}, robot_xy=(5, 0))
            L = m.route.length

            def pos(t):                                   # 1 m/s up to 1 m before the end, then held there
                k = m.route.index_at(min(t, L - 1.0))
                return m.route.x[k], m.route.y[k]
            self.tick(m, 0.0, L, pos)
            self.assertEqual(m.state, M.FOLLOWING)
            if how == "stuck":
                self.tick(m, L, L + 7.0, pos)
            else:
                t = L
                while t < L + 4.0 and m.state not in M.TERMINAL:
                    self.tick(m, t, t + 0.2, pos, ctrl={"state": "failed", "outcome": 105}, ctrl_new=True)
                    t += 0.2
            self.assertEqual((m.state, m.code), (M.SUCCEEDED, "goal_reached_near"), self.logs[-3:])
            self.assertIn("short of the end", m.message)
            self.assertIn("no progress" if how == "stuck" else "controller failed", m.message)
        # a wall 2 m before the end, the robot 4 m before it: waits (wait mode) or fails, no re-route either way
        X, Y = self.live.grid.centers()
        for mode in ("wait", "fail"):
            self.live.lethal[:] = False
            m = M.Mission(self.router, {"blocked_wait_s": 2.0, "blocked_no_alternative": mode}, log=self.logs.append)
            m.start(0.0, {"mode": "via", "points": [(59, 0)]}, robot_xy=(55, 0))
            self.tick(m, 0.0, 1.0, lambda t: (55, 0))
            self.live.lethal[(np.abs(X - 57) < 0.3) & (np.abs(Y) < 4)] = True
            self.tick(m, 1.0, 5.0, lambda t: (55, 0))
            self.assertEqual(m.code, "near_goal", self.logs[-3:])
            self.assertEqual((m.state, m.reroutes, closed_edges(m)),
                             (M.BLOCKED if mode == "wait" else M.FAILED, 0, set()))
            self.assertIsNone(m.feedback()["long_reroute"])
            if mode == "wait":
                self.assertEqual(m.feedback()["no_alternative"], "near_goal")
        self.live.lethal[:] = False

    def test_destination_itself_blocked(self):
        """An obstacle on the goal itself (its footprint at the route's end in the live layer): no re-route can reach
        it, so none is tried (predeploy sim seed 105: two 6 m re-routes to a goal beside obstacle cells): BLOCKED
        no_alternative goal_blocked; continues if it clears. Without it the same blockage is re-routed (long_reroute
        here: round the block)."""
        X, Y = self.live.grid.centers()
        wall = (np.abs(X - 58.8) < 0.3) & (np.abs(Y) < 3)
        for goal_wall in (True, False):
            self.live.lethal[:] = False
            m = M.Mission(self.router, {"blocked_wait_s": 2.0, "blocked_no_alternative": "wait"}, log=self.logs.append)
            m.start(0.0, {"mode": "via", "points": [(59, 0)], "allow_inferred": True}, robot_xy=(53, 0))
            self.tick(m, 0.0, 1.0, lambda t: (53, 0))
            self.live.lethal[wall if goal_wall else (np.abs(X - 57.0) < 0.3) & (np.abs(Y) < 3)] = True
            self.tick(m, 1.0, 5.0, lambda t: (53, 0))
            fb = m.feedback()
            self.assertEqual(m.state, M.BLOCKED, self.logs[-3:])
            self.assertEqual(fb["no_alternative"], "goal_blocked" if goal_wall else "long_reroute", self.logs[-3:])
            self.assertEqual((m.reroutes, closed_edges(m)), (0, set()))
            if goal_wall:
                self.assertIn("obstacle at the destination", m.message)
                self.live.lethal[:] = False
                self.tick(m, 5.0, 5.6, lambda t: (53, 0))
                self.assertEqual(m.state, M.FOLLOWING)
        self.live.lethal[:] = False

    def test_route_lengths_consistent(self):
        """driven + inferred never exceed the route length (UX review: "route 355 m (driven 391)"): the segments are
        measured along the route (seg_s0), not by the graph edges' length_m; an approach connector counts in neither."""
        for robot, pts in (((5, -2), [(59, 0), (59, 30)]), ((1, 0), [(30, 0)]), ((30, 1), [(5, 40)])):
            r = self.router.plan_via([robot] + pts, allow_inferred=True)
            self.assertLessEqual(r.driven_length() + r.inferred_length(), r.length + 1e-6, r.edges())
            self.assertGreater(r.driven_length() + r.inferred_length(), r.length - 3.5, r.edges())   # connectors
            gj = r.geojson(self.router.enu)["features"][0]["properties"]
            self.assertLessEqual(gj["driven_length_m"], gj["length_m"] + 0.01)

    def test_near_unexpected_cap(self):
        """A person 2 m beside the path (not in front: no proximity slow-down) caps the speed at near_speed while seen
        and near_hold_s after; the same obstacle explained by the static map does not."""
        self.m.start(0.0, {"mode": "via", "points": [(59, 0)]}, robot_xy=(5, 0))
        cmds = self.run_to(0.0, 1.0, lambda t: (5, 0))
        self.assertIn(("speed_limit", 0.5), cmds)
        X, Y = self.live.grid.centers()
        person = np.hypot(X - 6.0, Y + 2.0) < 0.25
        self.live.lethal[person] = True
        cmds = self.run_to(1.0, 1.4, lambda t: (5, 0))
        self.assertIn(("speed_limit", 0.3), cmds)
        self.assertEqual(self.m.state, M.FOLLOWING)
        self.assertAlmostEqual(self.m.feedback()["unexpected_obstacle_m"], 2.0 - 0.25 - 0.335, delta=0.25)
        self.live.lethal[person] = False                     # gone (stepped aside): cap held near_hold_s = 2 s
        cmds = self.run_to(1.4, 3.0, lambda t: (5, 0))
        self.assertNotIn(("speed_limit", 0.5), cmds)
        cmds = self.run_to(3.0, 4.0, lambda t: (5, 0))
        self.assertIn(("speed_limit", 0.5), cmds)
        # a bench the static map knows at the same place: no cap
        m = M.Mission(self.router, {}, log=lambda s: None)
        m.set_static_obstacles(self.live.grid, RC.static_obstacle_mask(np.where(person, 3, 1).astype(np.uint8),
                                                                        np.where(person, 1, 0).astype(np.uint16),
                                                                        0.2, 0.5))
        self.m = m
        m.start(0.0, {"mode": "via", "points": [(59, 0)]}, robot_xy=(5, 0))
        self.live.lethal[person] = True
        cmds = self.run_to(0.0, 2.0, lambda t: (5, 0))
        self.assertNotIn(("speed_limit", 0.3), cmds)
        self.assertIsNone(m.feedback()["unexpected_obstacle_m"])
        # disabled
        m = M.Mission(self.router, {"near_speed": 0.0}, log=lambda s: None)
        self.m = m
        m.start(0.0, {"mode": "via", "points": [(59, 0)]}, robot_xy=(5, 0))
        cmds = self.run_to(0.0, 2.0, lambda t: (5, 0))
        self.assertNotIn(("speed_limit", 0.3), cmds)


class TestGate(unittest.TestCase):
    def feed(self, g, t, status="OK", hb=True, limit=None, layer=True):
        g.on_status(t, status)
        if layer:
            g.on_layer(t)
        if hb:
            g.on_heartbeat(t, True, limit)

    def test_caps_and_curvature(self):
        g = CG.CmdGate({"max_accel": 100.0, "max_yaw_accel": 100.0})
        for k in range(5):
            t = 0.1 * k
            self.feed(g, t)
            g.on_cmd(t, 1.2, 0.6)
            pub, vx, wz, why = g.step(t)
        self.assertTrue(pub)
        self.assertAlmostEqual(vx, 0.5)
        self.assertAlmostEqual(wz, 0.25)            # same curvature as 1.2 / 0.6
        g.on_cmd(0.5, -1.0, 0.0)
        self.feed(g, 0.5)
        g.step(0.5)
        g.on_cmd(0.6, -1.0, 0.0)
        self.feed(g, 0.6)
        _, vx, _, _ = g.step(0.6)
        self.assertAlmostEqual(vx, -0.2)

    def test_config_cannot_exceed(self):
        g = CG.CmdGate({"max_speed": 1.0})
        self.assertEqual(g.p["max_speed"], 0.5)
        self.assertTrue(g.errors)
        g = CG.CmdGate({"max_speed": 0.8})
        self.assertEqual(g.p["max_speed"], 0.5)
        g = CG.CmdGate({"max_speed": 0.7, "max_yaw_rate": 5.0})
        self.assertEqual(g.p["max_speed"], 0.7)
        self.assertEqual(g.p["max_yaw_rate"], CG.GATE_DEFAULTS["max_yaw_rate"])

    def test_stops(self):
        g = CG.CmdGate({"max_accel": 100.0})
        cases = [dict(status="LOST"), dict(status="OUT_OF_MAP"), dict(hb=False), dict(layer=False)]
        for c in cases:
            g = CG.CmdGate({"max_accel": 100.0})
            self.feed(g, 0.0)
            for t in (2.0, 2.1):
                self.feed(g, t, **c)
                g.on_cmd(t, 0.4, 0.0)
                pub, vx, wz, why = g.step(t)
            self.assertTrue(pub)
            self.assertEqual(vx, 0.0, (c, why))
        g = CG.CmdGate({"max_accel": 100.0})
        self.feed(g, 0.0)
        g.on_joy_cmd(0.0)
        g.on_cmd(0.1, 0.4, 0.0)
        self.assertEqual(g.step(0.1)[1], 0.0)
        g.on_cmd(0.7, 0.4, 0.0)
        self.feed(g, 0.7)
        self.assertGreater(g.step(0.7)[1], 0.0)          # joystick released 0.7 s ago
        g.on_estop(0.8, True)
        g.on_cmd(0.8, 0.4, 0.0)
        self.feed(g, 0.8)
        self.assertEqual(g.step(0.8)[1], 0.0)

    def test_degraded_route_limit_timeout_accel(self):
        g = CG.CmdGate({"max_accel": 100.0})
        self.feed(g, 0.0, status="DEGRADED")
        g.on_cmd(0.0, 0.5, 0.0)
        self.assertAlmostEqual(g.step(0.0)[1], 0.25)
        self.feed(g, 0.1, limit=0.1)
        g.on_cmd(0.1, 0.5, 0.0)
        self.assertAlmostEqual(g.step(0.1)[1], 0.1)
        # timeout: one zero, then silence
        self.assertEqual(g.step(0.5)[:2], (True, 0.0))
        self.assertFalse(g.step(0.6)[0])
        # acceleration limit
        g = CG.CmdGate({"max_accel": 0.5})
        v = []
        for k in range(12):
            t = 0.1 * k
            self.feed(g, t)
            g.on_cmd(t, 0.5, 0.0)
            v.append(g.step(t)[1])
        self.assertAlmostEqual(v[0], 0.05)
        self.assertTrue(all(b - a <= 0.05 + 1e-9 for a, b in zip(v[:-1], v[1:])))
        self.assertAlmostEqual(v[-1], 0.5)

    def test_deadman(self):
        g = CG.CmdGate({"deadman_button": 2, "max_accel": 100.0})
        self.feed(g, 0.0)
        g.on_cmd(0.0, 0.3, 0.0)
        self.assertEqual(g.step(0.0)[1], 0.0)
        g.on_joy(0.1, [0, 0, 1])
        self.feed(g, 0.1)
        g.on_cmd(0.1, 0.3, 0.0)
        self.assertAlmostEqual(g.step(0.1)[1], 0.3)
        g.on_joy(0.2, [0, 0, 0])
        g.on_cmd(0.2, 0.3, 0.0)
        self.feed(g, 0.2)
        self.assertEqual(g.step(0.2)[1], 0.0)

    def test_deadman_trigger_axis(self):
        # DS4 L2 through ds4drv (xpad_wireless layout: 15 buttons, 6 axes, L2 = axis 2, triggers +1 released / -1
        # pressed): held only beyond the threshold, only with fresh messages, every fresh press counted
        g = CG.CmdGate({"deadman_axis": 2, "max_accel": 100.0})
        self.assertTrue(g.uses_joy() and g.deadman_configured())
        axes = [0.0, 1.0, 1.0, 0.0, 0.0, 1.0]
        for t, l2, moving in ((0.0, 1.0, False), (0.1, 0.0, False), (0.2, -0.6, True), (0.3, -1.0, True),
                              (0.4, 0.9, False)):
            axes[2] = l2
            g.on_joy(t, [0] * 15, axes, stamp=t)
            self.feed(g, t)
            g.on_cmd(t, 0.3, 0.0)
            self.assertEqual(g.step(t)[1] > 0, moving, (t, l2))       # released: zero at the very next message
            self.assertEqual(g.deadman_state(t), moving)
        self.assertEqual(g.limit(0.4)[1], "deadman_released")
        self.assertEqual(g.deadman_presses, 1)
        g.on_joy(0.5, [0] * 15, axes[:2], stamp=0.5)                   # a pad with fewer axes: never "held"
        self.assertFalse(g.deadman_state(0.5))
        axes[2] = -1.0
        for k in range(10):                                            # held, joy_node autorepeat at 20 Hz
            g.on_joy(0.6 + 0.05 * k, [0] * 15, axes, stamp=0.6 + 0.05 * k)
        self.assertEqual(g.deadman_presses, 2)                         # one press, not one per message
        self.assertTrue(g.deadman_state(1.1))
        self.assertFalse(g.deadman_state(1.6))     # controller silent (lost, off, out of range) 0.5 s: released
        g.on_joy(1.7, [0] * 15, axes, stamp=1.0)   # a late message with an old stamp does not count as fresh
        self.assertFalse(g.deadman_state(1.7))
        g.on_joy(1.8, [0] * 15, axes, stamp=1.8)   # back: pressed again counts as a fresh press
        self.assertEqual((g.deadman_state(1.8), g.deadman_presses), (True, 3))
        self.assertEqual(g.state(1.8)["deadman"], {"configured": True, "held": True, "presses": 3, "two_speeds": False,
                                                   "fast": True})
        # L2 never releases a latched STOP
        g.set_stop(1.9, True, "gui")
        for k in range(5):
            axes[2] = 1.0 if k % 2 else -1.0
            g.on_joy(2.0 + 0.1 * k, [0] * 15, axes, stamp=2.0 + 0.1 * k)
        self.assertTrue(g.stop["latched"])

    def test_two_speeds(self):
        """L2 (axis 2) drives at slow_speed at most, R2 (axis 5) up to max_speed, both: slow, none: stop; changing from one
        to the other without letting go of both is not a new press; route and localization limits hold for both."""
        g = CG.CmdGate({"deadman_axis": 2, "deadman_fast_axis": 5, "max_speed": 0.7, "slow_speed": 0.3, "max_accel": 100.0})

        def step(t, l2, r2, limit=None, status="OK"):
            g.on_joy(t, [0] * 15, [0.0, 0.0, -1.0 if l2 else 1.0, 0.0, 0.0, -1.0 if r2 else 1.0], stamp=t)
            self.feed(g, t, status, limit=limit)
            g.on_cmd(t, 0.7, 0.35)
            return g.step(t)[1:]
        v, w, why = step(0.0, False, False)
        self.assertEqual((v, why), (0.0, "deadman_released"))
        v, w, why = step(0.1, True, False)
        self.assertEqual((round(v, 3), round(w, 3), why), (0.3, 0.15, "slow_trigger"))       # the curvature is kept
        self.assertFalse(g.state(0.1)["deadman"]["fast"])
        v, w, why = step(0.2, True, True)
        self.assertEqual((round(v, 3), why), (0.3, "slow_trigger"))
        v, w, why = step(0.3, False, True)
        self.assertEqual((round(v, 3), why), (0.7, "ok"))
        self.assertTrue(g.state(0.3)["deadman"]["fast"])
        self.assertEqual(g.deadman_presses, 1)
        self.assertEqual(step(0.4, False, True, limit=0.15)[2], "route_limit")
        self.assertAlmostEqual(g.out[0], 0.15)
        self.assertAlmostEqual(step(0.5, True, False, limit=0.15)[0], 0.15)
        self.assertAlmostEqual(step(0.6, False, True, status="DEGRADED")[0], 0.25)
        self.assertEqual(step(0.7, False, True, status="LOST")[0], 0.0)
        self.assertEqual(step(0.8, False, False)[0], 0.0)
        self.assertFalse(g.deadman_state(1.6))
        self.assertEqual(g.limit(1.6)[0], 0.0)                         # controller silent
        self.assertTrue(CG.CmdGate({"deadman_fast_axis": 5}).deadman_configured())

    def test_stop_latch(self):
        g = CG.CmdGate({"max_accel": 100.0, "stop_button": 0, "resume_button": 3})
        for t in (0.0, 0.1):
            self.feed(g, t)
            g.on_cmd(t, 0.4, 0.0)
            g.step(t)
        self.assertEqual(g.set_stop(0.15, True, "gui"), (True, "STOP latched (gui)"))
        self.assertFalse(g.set_stop(0.16, True, "gui")[0])        # idempotent
        self.assertEqual(g.limit(0.2), (0.0, "stop_latched"))
        for t in (0.2, 5.0, 60.0):                               # latched until released, everything else fine
            self.feed(g, t)
            g.on_cmd(t, 0.4, 0.0)
            self.assertEqual(g.step(t)[1:3], (0.0, 0.0))
        st = g.state(60.0)
        self.assertTrue(st["hold"] and st["stop"]["latched"] and st["stop"]["source"] == "gui")
        self.assertEqual(g.set_stop(60.1, False, "gui"), (True, "STOP released (gui)"))
        self.assertTrue(g.stop["resume"])
        self.feed(g, 60.2)
        g.on_cmd(60.2, 0.4, 0.0)
        self.assertGreater(g.step(60.2)[1], 0.0)
        # joystick: STOP button latches at once; resume needs the resume button held resume_hold_s (1 s)
        self.assertEqual(g.on_joy(61.0, [1, 0, 0, 0]), "stop")
        self.assertIsNone(g.on_joy(61.05, [1, 0, 0, 0]))          # already latched
        self.assertTrue(g.stop["latched"] and g.stop["source"] == "joystick")
        self.assertIsNone(g.on_joy(62.0, [0, 0, 0, 1]))
        self.assertIsNone(g.on_joy(62.5, [0, 0, 0, 1]))
        self.assertIsNone(g.on_joy(62.7, [0, 0, 0, 0]))           # let go before 1 s: still latched
        self.assertIsNone(g.on_joy(62.8, [0, 0, 0, 1]))
        self.assertIsNone(g.on_joy(63.5, [0, 0, 0, 1]))
        self.assertTrue(g.stop["latched"])
        self.assertEqual(g.on_joy(63.9, [0, 0, 0, 1]), "resume")
        self.assertFalse(g.stop["latched"])
        self.assertIsNone(g.on_joy(65.0, [0, 0, 0, 1]))           # not latched: nothing to release

    def test_runtime_arming(self):
        g = CG.CmdGate({})
        self.assertFalse(g.set_armed(0.0, True)[0])               # not allowed at run time
        g = CG.CmdGate({"allow_arm": True})
        ok, msg = g.set_armed(0.0, True)
        self.assertFalse(ok)
        self.assertIn("dead-man", msg)
        g = CG.CmdGate({"allow_arm": True, "deadman_axis": 2})
        g.on_heartbeat(0.0, True, 0.5)                            # a route is being driven
        self.assertFalse(g.set_armed(0.1, True)[0])
        g.on_heartbeat(0.2, False, 0.0)
        g.set_stop(0.2, True)
        self.assertFalse(g.set_armed(0.3, True)[0])               # STOP latched
        g.set_stop(0.3, False)
        self.assertEqual(g.set_armed(0.4, True), (True, "armed"))
        self.assertTrue(g.state(0.4)["armed"])
        g.on_heartbeat(0.5, True, 0.5)
        self.assertTrue(g.set_armed(0.6, False)[0])               # disarming is always allowed
        self.assertFalse(g.armed)
        self.assertTrue(CG.CmdGate({"allow_arm": True, "no_deadman": True}).set_armed(0.0, True)[0])


if __name__ == "__main__":
    unittest.main()
