"""Parking maneuver core (nav_bringup.parking): the turn and the straight line, driven on a kinematic robot with the
response lag, yaw-rate slip and localization noise of the lab; the stops that must happen. stdlib unittest."""
import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src"))
sys.path.insert(0, HERE)
from nav_bringup import parking as PK  # noqa: E402

LAB = PK.spot(88.734, -61.54, math.radians(12.0), name="lab")      # measured: where six outings ended


def drive(man, pose, noise=0.01, seed=0, slip=0.92, lag=0.15, dt=0.05, obstacles=None, t_max=90.0, sigma=0.03):
    """Kinematic skid-steer with first-order lag and yaw slip; the maneuver sees the pose with noise (m, rad / 10)."""
    rng = np.random.default_rng(seed)
    x, y, a = pose
    v = w = 0.0
    t = 0.0
    trace = []
    while t < t_max:
        seen = (x + rng.normal(0, noise), y + rng.normal(0, noise), a + rng.normal(0, noise / 10))
        st, vc, wc, why = man.step(t, seen, sigma, obstacles)
        trace.append((t, x, y, a, st))
        if st != "run":
            return st, why, (x, y, a), trace
        v += (vc - v) * min(dt / lag, 1)
        w += (wc - w) * min(dt / lag, 1)
        x += v * math.cos(a) * dt
        y += v * math.sin(a) * dt
        a += slip * w * dt
        t += dt
    return "timeout", "", (x, y, a), trace


class TestParking(unittest.TestCase):
    def test_spot_geometry(self):
        self.assertAlmostEqual(math.hypot(LAB["ax"] - LAB["x"], LAB["ay"] - LAB["y"]), 1.2)
        self.assertGreater(LAB["ax"], LAB["x"])               # reverse entry: the approach is in front (east)
        self.assertIs(PK.parked_at((88.80, -61.50, math.radians(14)), [LAB]), LAB)
        self.assertIsNone(PK.parked_at((88.80, -61.50, math.radians(40)), [LAB]))
        self.assertIsNone(PK.parked_at((89.5, -61.50, math.radians(12)), [LAB]))

    def test_park_from_the_approach_point(self):
        """Arriving up to 40 cm and 75 deg off the approach point (the route ends there facing the corridor): turn, back in,
        within 3 cm sideways, 0-5 cm short and 1.6 deg of the spot, never more than 4 cm off the line inside the gap."""
        for seed in range(6):
            pose = (LAB["ax"] + 0.25 * math.cos(seed), LAB["ay"] - 0.3 * math.sin(seed), math.radians(12 + 60 - 25 * seed))
            st, why, end, tr = drive(PK.Maneuver("park", LAB), pose, seed=seed)
            self.assertEqual(st, "done", why)
            along, lat, L, _ = PK.line_frame(end, (LAB["ax"], LAB["ay"]), (LAB["x"], LAB["y"]))
            self.assertLess(abs(lat), 0.03, (seed, end))
            self.assertLess(along - L, 0.01, (seed, end))           # never past the spot (the wall is 3-6 cm behind)
            self.assertGreater(along - L, -0.05, (seed, end))       # stops short by the lag of the wheels at most
            self.assertLess(abs(PK.wrap(end[2] - LAB["yaw"])), math.radians(1.6))
            inside = [q for q in tr if math.hypot(q[1] - LAB["x"], q[2] - LAB["y"]) < 0.6]
            lat = max(abs(PK.line_frame(q[1:4], (LAB["ax"], LAB["ay"]), (LAB["x"], LAB["y"]))[1]) for q in inside)
            self.assertLess(lat, 0.045, seed)

    def test_leave(self):
        for seed in range(4):
            pose = (LAB["x"] + 0.02, LAB["y"] - 0.02, LAB["yaw"] + math.radians(1.0))
            st, why, end, tr = drive(PK.Maneuver("leave", LAB), pose, seed=seed)
            self.assertEqual(st, "done", why)
            self.assertLess(math.hypot(end[0] - LAB["ax"], end[1] - LAB["ay"]), 0.04)
            self.assertTrue(all(q[1] >= LAB["x"] - 0.03 for q in tr))      # never backwards into the wall

    def test_stops(self):
        # a box in the gap
        box = np.array([[LAB["x"] + 0.1 * math.cos(LAB["yaw"]), LAB["y"] + 0.1 * math.sin(LAB["yaw"])]])
        st, why, end, _ = drive(PK.Maneuver("park", LAB), (LAB["ax"], LAB["ay"], LAB["yaw"]), obstacles=box)
        self.assertEqual(st, "stop")
        self.assertIn("in the way", why)
        # the walls beside the gap (12 cm from the robot) and at its back (0.53 m behind the spot), as the centres of
        # 0.2 m cells may place them (up to 0.14 m nearer), stop it neither parking nor leaving
        rot = lambda u, q: [LAB["x"] + u * math.cos(LAB["yaw"]) - q * math.sin(LAB["yaw"]),
                            LAB["y"] + u * math.sin(LAB["yaw"]) + q * math.cos(LAB["yaw"])]
        walls = np.array([rot(u, q) for u in np.arange(-0.5, 0.45, 0.05) for q in (0.33, -0.30)] +
                         [rot(-0.39, q) for q in np.arange(-0.4, 0.45, 0.05)])
        st, why, _, _ = drive(PK.Maneuver("park", LAB), (LAB["ax"], LAB["ay"], LAB["yaw"]), obstacles=walls)
        self.assertEqual(st, "done", why)
        st, why, _, _ = drive(PK.Maneuver("leave", LAB), (LAB["x"], LAB["y"], LAB["yaw"]), obstacles=walls)
        self.assertEqual(st, "done", why)
        # something left in the gap, 20 cm in front of the wall: found
        st, why, _, _ = drive(PK.Maneuver("park", LAB), (LAB["ax"], LAB["ay"], LAB["yaw"]),
                              obstacles=np.array([rot(-0.25, 0.0)]))
        self.assertEqual((st, "in the way" in why), ("stop", True))
        # localization worse than 12 cm for more than 5 s: it waits still, then stops
        st, why, _, tr = drive(PK.Maneuver("park", LAB), (LAB["ax"], LAB["ay"], LAB["yaw"]), sigma=0.15)
        self.assertEqual((st, "localization" in why), ("stop", True))
        self.assertGreater(tr[-1][0], 5.0)
        self.assertLess(math.hypot(tr[-1][1] - LAB["ax"], tr[-1][2] - LAB["ay"]), 0.01)      # never moved
        # pushed off the line (a wheel slipping): it stops instead of scraping the furniture
        man = PK.Maneuver("park", LAB)
        man.legs = [man._plan((LAB["ax"], LAB["ay"], LAB["yaw"]))[-1]]
        st, why, _, _ = drive(man, (LAB["x"] + 0.7 * math.cos(LAB["yaw"]) + 0.09 * math.sin(LAB["yaw"]),
                                    LAB["y"] + 0.7 * math.sin(LAB["yaw"]) - 0.09 * math.cos(LAB["yaw"]), LAB["yaw"]))
        self.assertEqual((st, "off the line" in why), ("stop", True))


class TestParkingMission(unittest.TestCase):
    """The mission with a parking spot: the route ends at its approach point and parks (PARKING), a route started
    parked leaves first (LEAVING); joystick, gate holds, pauses, obstacles and the localization during them."""
    SPOT = PK.spot(40.0, -1.2, math.pi / 2, name="hueco")      # facing north, its approach point (40, 0) on the route

    def setUp(self):
        from test_route_mission import FakeLive, graph
        from nav_bringup import mission as M
        from nav_bringup import route_core as RC
        self.M, self.logs = M, []
        self.router = RC.GraphRouter(graph())
        self.live = FakeLive()
        self.m = M.Mission(self.router, {"resume_ok_s": 1.0}, log=lambda s: self.logs.append(s))
        self.m.set_spots([self.SPOT])

    def drive(self, pose, t0, t1, dt=0.1, extra=None, v_route=0.5):
        """Routes followed at v_route along the route (pose on it), maneuvers integrated from their twists."""
        M, m = self.M, self.m
        x, y, a = pose
        t, s, out, twists = t0, None, [], []
        while t < t1 - 1e-9 and m.state not in M.TERMINAL:
            obs = {"pose": (x, y, a), "pose_t": t, "loc_status": "OK", "loc_t": t, "joy": False,
                   "ctrl": {"state": "active"}, "ctrl_new": False, "live": self.live.obs(t), "loc_sigma": 0.03}
            obs.update((extra or (lambda t: {}))(t))
            cmds = m.tick(t, obs)
            out += cmds
            tw = [c for c in cmds if c[0] == "twist"]
            if m.state in (M.PARKING, M.LEAVING):
                s = None
                if tw:
                    v, w = tw[-1][1], tw[-1][2]
                    twists.append((t, v, w))
                    x, y, a = x + v * math.cos(a) * dt, y + v * math.sin(a) * dt, a + w * dt
            elif m.state == M.FOLLOWING:
                r = m.route
                s = (m.tracker.s if s is None else s) + v_route * dt
                k = r.index_at(min(s, r.length))
                x, y, a = r.x[k], r.y[k], r.yaw[k]
            t += dt
        self.twists = twists
        return out, (x, y, a), t

    def test_parks_at_the_end(self):
        M, m = self.M, self.m
        ok, msg, route = m.start(0.0, {"mode": "via", "points": [(40.0, -1.1)]}, robot_xy=(10.0, 0.0, 0.0))
        self.assertTrue(ok, msg)
        self.assertLess(math.hypot(route.x[-1] - 40.0, route.y[-1]), 0.05)        # ends at the approach point
        self.assertEqual(m.spec["park"]["name"], "hueco")
        cmds, end, _ = self.drive((10.0, 0.0, 0.0), 0.0, 200.0)
        self.assertEqual((m.state, m.code), (M.SUCCEEDED, "parked"), self.logs[-4:])
        self.assertLess(math.hypot(end[0] - 40.0, end[1] + 1.2), 0.04, end)
        self.assertLess(abs(PK.wrap(end[2] - math.pi / 2)), math.radians(2))
        self.assertTrue(any(v < 0 for _, v, _ in self.twists))                  # backed in
        self.assertTrue(all(abs(v) <= 0.1 + 1e-9 for _, v, _ in self.twists))

    def test_park_false_and_far_goals_do_not_park(self):
        m = self.m
        ok, msg, route = m.start(0.0, {"mode": "via", "points": [(40.0, -1.1)], "park": False}, robot_xy=(10.0, 0.0, 0.0))
        self.assertTrue(ok, msg)
        self.assertIsNone(m.spec["park"])
        ok, msg, route = m.start(0.0, {"mode": "via", "points": [(45.0, 0.0)]}, robot_xy=(10.0, 0.0, 0.0))
        self.assertIsNone(m.spec["park"])
        ok, msg, route = m.start(0.0, {"mode": "via", "points": [(45.0, 0.0)], "park": "hueco"}, robot_xy=(10, 0, 0))
        self.assertEqual(m.spec["park"]["name"], "hueco")                       # by name: after the last stop
        self.assertLess(math.hypot(route.x[-1] - 40.0, route.y[-1]), 0.05)
        ok, msg, _ = m.start(0.0, {"mode": "via", "points": [(45.0, 0.0)], "park": "otro"}, robot_xy=(10, 0, 0))
        self.assertFalse(ok)
        self.assertIn("unknown parking spot", msg)

    def test_leaves_first(self):
        M, m = self.M, self.m
        parked = (40.01, -1.19, math.pi / 2 + 0.02)
        ok, msg, route = m.start(0.0, {"mode": "via", "points": [(55.0, 0.0)]}, robot_xy=parked)
        self.assertTrue(ok, msg)
        self.assertEqual(m.state, M.LEAVING)
        self.assertLess(math.hypot(route.x[0] - 40.0, route.y[0]), 0.3)          # the route starts at the approach point
        cmds, end, _ = self.drive(parked, 0.0, 200.0)
        self.assertEqual((m.state, m.code), (M.SUCCEEDED, "goal_reached"), self.logs[-4:])
        self.assertTrue(self.twists and all(v >= 0 for _, v, _ in self.twists))   # out forwards
        self.assertFalse(any(c[0] == "send_path" for c in cmds[:cmds.index(next(c for c in cmds if c[0] == "twist"))]))

    def test_joystick(self):
        M, m = self.M, self.m
        m.start(0.0, {"mode": "via", "points": [(40.0, -1.2)]}, robot_xy=(10.0, 0.0, 0.0))
        self.drive((10.0, 0.0, 0.0), 0.0, 200.0, extra=lambda t: {"joy": m.state == M.PARKING and m.man.k >= 1})
        self.assertEqual((m.state, m.code), (M.SUCCEEDED, "goal_reached_no_park"))
        self.assertIn("joystick", m.message)
        m.start(0.0, {"mode": "via", "points": [(55.0, 0.0)]}, robot_xy=(40.0, -1.2, math.pi / 2))
        self.drive((40.0, -1.2, math.pi / 2), 0.0, 1.0, extra=lambda t: {"joy": t > 0.5})
        self.assertEqual(m.state, M.OVERRIDE)

    def test_holds_wait_and_the_time_limit_stops_counting(self):
        """The gate's hold (dead-man released), its STOP and a pause request stop the maneuver without ending it; it
        goes on after 100 s held (its own time limit is 60 s)."""
        M, m = self.M, self.m
        m.start(0.0, {"mode": "via", "points": [(55.0, 0.0)]}, robot_xy=(40.0, -1.2, math.pi / 2))
        held = lambda t: {"hold": "deadman"} if 1.0 < t < 101.0 else {}
        cmds, end, t = self.drive((40.0, -1.2, math.pi / 2), 0.0, 101.0, extra=held)
        self.assertEqual(m.state, M.LEAVING)
        self.assertTrue(all(v == 0.0 for tt, v, _ in self.twists if tt > 1.05))
        self.assertTrue(m.pause(t, "stop"))
        self.drive(end, t, t + 5.0)
        self.assertEqual(m.state, M.LEAVING)
        self.assertTrue(m.resume(t + 5.0))
        self.drive(end, t + 5.0, t + 200.0)
        self.assertEqual((m.state, m.code), (M.SUCCEEDED, "goal_reached"), self.logs[-4:])
        self.assertTrue(M.LEAVING in M.DRIVING and M.PARKING in M.DRIVING)

    def test_something_in_the_gap_or_poor_localization(self):
        M, m = self.M, self.m
        X, Y = self.live.grid.centers()
        box = (np.abs(X - 40.0) < 0.1) & (np.abs(Y + 1.3) < 0.1)
        self.live.lethal[box] = True
        m.start(0.0, {"mode": "via", "points": [(40.0, -1.2)]}, robot_xy=(10.0, 0.0, 0.0))
        cmds, end, _ = self.drive((10.0, 0.0, 0.0), 0.0, 200.0)
        self.assertEqual((m.state, m.code), (M.SUCCEEDED, "goal_reached_no_park"))
        self.assertIn("in the way", m.message)
        self.assertGreater(end[1], -0.5)                                          # stopped at the entrance
        self.live.lethal[box] = False
        m.start(0.0, {"mode": "via", "points": [(40.0, -1.2)]}, robot_xy=(10.0, 0.0, 0.0))
        self.drive((10.0, 0.0, 0.0), 0.0, 200.0, extra=lambda t: {"loc_sigma": 0.2 if m.state == M.PARKING else 0.03})
        self.assertEqual((m.state, m.code), (M.SUCCEEDED, "goal_reached_no_park"))
        self.assertIn("localization", m.message)
        # a robot parked elsewhere (not in a spot) does not "leave"
        m.start(0.0, {"mode": "via", "points": [(55.0, 0.0)]}, robot_xy=(30.0, 0.0, 0.0))
        self.assertNotEqual(m.state, M.LEAVING)

    def test_load_spots(self):
        import json
        import tempfile
        d = tempfile.mkdtemp()
        path = os.path.join(d, "pois.json")
        pois = [{"id": "lab", "name": "Lab", "kind": "home", "lat": 0, "lon": 0, "map_version": "vT", "x": 1.0, "y": 2.0,
                 "yaw_deg": 90.0},
                {"id": "p2", "name": "Muelle", "kind": "aparcamiento", "lat": 0, "lon": 0, "map_version": "vT", "x": 5.0,
                 "y": 0.0, "yaw_deg": 0.0, "depth_m": 2.0, "reverse": False},
                {"id": "p3", "kind": "aparcamiento", "lat": 0, "lon": 0, "map_version": "vT", "x": 5, "y": 0},   # no heading
                {"id": "p4", "kind": "aparcamiento", "deleted": True, "map_version": "vT", "x": 5, "y": 0, "yaw_deg": 0},
                {"id": "d", "kind": "puerta", "lat": 0, "lon": 0, "map_version": "vT", "x": 5.0, "y": 0.0}]
        with open(path, "w") as f:
            json.dump({"format": "umh_annotations/1", "pois": pois}, f)
        S = PK.load_spots(path, os.path.join(d, "vT"), None, "vT")
        self.assertEqual([q["id"] for q in S], ["lab", "p2"])
        self.assertAlmostEqual(S[0]["ay"], 3.2)                                   # reverse: approach in front
        self.assertAlmostEqual(S[1]["ax"], 3.0)                                   # forwards: approach behind


if __name__ == "__main__":
    unittest.main()
