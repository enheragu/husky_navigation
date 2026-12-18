"""Fine near zone of the live layer and the measurements on its cloud (nav_bringup.near_cloud), on synthetic ray-cast
scans (stdlib unittest; Python 3.8 venv and RoboStack 3.12).

  python -m unittest discover -s nav_bringup/test -p test_near_cloud.py
"""
import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from sim_scan import box, pose, scan  # noqa: E402

from nav_bringup import live_layer as LL  # noqa: E402
from nav_bringup import near_cloud as NC  # noqa: E402

BASE_Z = 0.132
T_BASE_SENSOR = pose(0.006, 0.0, 0.0, 0.77)
ROOM = [box(-4.0, 9.0, 3.0, 3.2, 0.0, 2.5), box(-4.0, 9.0, -3.2, -3.0, 0.0, 2.5), box(8.0, 8.2, -3.0, 3.0, 0.0, 2.5),
        box(-4.2, -4.0, -3.0, 3.0, 0.0, 2.5)]            # walls all round: every ray returns (indoors)
# furniture 1.0 m high with a 0.90 m gap between x 2 and 4, and a low box (0.3 m) beside the way in
GAP = [box(2.0, 4.0, 0.45, 2.0, 0.0, 1.0), box(2.0, 4.0, -2.0, -0.45, 0.0, 1.0), box(1.0, 1.3, 0.6, 0.9, 0.0, 0.3)]


def drive(layer, poses, world, t0=0.0, every=2):
    """One scan per pose (x, y, yaw) with world(k) -> boxes; classification every `every` scans. Returns the updates."""
    out = []
    for k, (x, y, yaw) in enumerate(poses):
        Twb = pose(x, y, yaw, BASE_Z)
        Tws = Twb @ T_BASE_SENSOR
        Ps, ring, col, Pw = scan(Tws[:3, 3], yaw, world(k), cols=512)
        keep, coarse = layer.scan_masks(Ps)
        t = t0 + 0.2 * k
        layer.add_scan(Pw[keep], Tws, P_sensor=Ps[keep], ring=ring[keep], t=t, coarse=coarse)
        layer.add_pose(t, Twb)
        if k % every == every - 1:
            out.append((Twb, layer.update(Twb)))
    return out


def count(P, x0, x1, y0, y1):
    return int(np.sum((P[:, 0] >= x0) & (P[:, 0] < x1) & (P[:, 1] >= y0) & (P[:, 1] < y1)))


class TestNearZone(unittest.TestCase):
    def test_gap_width_low_box_and_people(self):
        """The 0.90 m gap measured to the centimetre from 2-3 m before it; the low box stays when it is beside the robot
        (below the sensor's view); a person who walked away disappears; the robot's footprint stays empty."""
        person = box(1.85, 2.15, -0.15, 0.15, 0.0, 1.7)
        layer = LL.LiveLayer({"window_m": 20.0}, T_base_sensor=T_BASE_SENSOR)
        poses = [(-1.0 + 0.1 * k, 0.0, 0.0) for k in range(22)]
        ups = drive(layer, poses, lambda k: ROOM + GAP + ([person] if k < 8 else []))
        Twb, res = ups[-1]
        N = res["near"]
        self.assertGreater(len(N), 500)
        self.assertTrue(np.all((N[:, 2] >= 0.10) & (N[:, 2] <= 1.25)))
        w = NC.free_width(N, (3.0, 0.0, 0.0), -0.9, 0.9)
        self.assertAlmostEqual(w["width_m"], 0.90, delta=0.03)
        self.assertAlmostEqual(w["centre_m"], 0.0, delta=0.03)
        self.assertGreater(min(w["n_left"], w["n_right"]), 20)
        self.assertGreater(count(N, 1.0, 1.3, 0.6, 0.9), 10, "low box beside the robot (out of view now) remembered")
        self.assertEqual(count(N, 1.8, 2.2, -0.2, 0.2), 0, "the person left")
        u = NC.to_robot(N, (Twb[0, 3], Twb[1, 3], 0.0))
        self.assertFalse(np.any((np.abs(u[:, 0]) < 0.49) & (np.abs(u[:, 1]) < 0.33)), "footprint empty")
        # the 0.2 m layer sees the same furniture (the near zone does not replace it)
        i, j, _ = res["grid"].index(np.array([[3.0, 0.5]]))
        self.assertTrue(res["lethal"][j[0], i[0]])

    def test_close_returns(self):
        """Parked with a wall 0.45 m behind the sensor: in the near zone (returns from 0.3 m), not in the 0.2 m layer
        (min_range_m 0.5); with the near zone off, nothing of it."""
        wall = [box(-0.65, -0.55, -1.0, 1.0, 0.0, 1.5)]
        for on in (True, False):
            layer = LL.LiveLayer({"window_m": 20.0, "near_enable": on}, T_base_sensor=T_BASE_SENSOR)
            _, res = drive(layer, [(0.0, 0.0, 0.0)] * 4, lambda k: ROOM + wall)[-1]
            if on:
                self.assertGreater(count(res["near"], -0.7, -0.5, -0.4, 0.4), 20)
            else:
                self.assertIsNone(res["near"])
            self.assertIsNone(layer.near if not on else None)

    def test_planar_move_and_cloud(self):
        """World -> odom by the robot's planar motion (heights kept); pack / from_cloud round trip."""
        Twb = pose(5.0, 2.0, 0.3, 0.2)
        Tob = pose(-1.0, 4.0, 1.2, 0.0)
        P = np.array([[5.0 + math.cos(0.3), 2.0 + math.sin(0.3), 0.5]])    # 1 m ahead of the robot
        Q = LL.planar_move(P, Twb, Tob)
        np.testing.assert_allclose(Q[0], [-1.0 + math.cos(1.2), 4.0 + math.sin(1.2), 0.5], atol=1e-9)

        class Msg(object):
            pass
        from map_session_logger.pointcloud2 import cloud_dtype  # noqa: F401
        m = Msg()
        m.height, m.width, m.point_step, m.row_step, m.is_bigendian = 1, 2, 12, 24, False

        class F(object):
            def __init__(self, n, o):
                self.name, self.offset, self.datatype, self.count = n, o, 7, 1
        m.fields = [F("x", 0), F("y", 4), F("z", 8)]
        m.data = NC.pack([[1.0, 2.0, 0.5], [3.0, -1.0, 1.0]])
        np.testing.assert_allclose(NC.from_cloud(m), [[1.0, 2.0, 0.5], [3.0, -1.0, 1.0]], atol=1e-6)


class TestCostmapPoints(unittest.TestCase):
    def test_near_points_replace_obstacle_cells(self):
        """Within 4.7 m of the robot an obstacle-only cell holding near points gives those (5 cm columns); a step cell, a
        cell without near points and a cell beyond keep their 4 points."""
        from umh_map_builder import traversability as T
        from umh_map_builder.elevation import GridSpec
        g = GridSpec(-6.0, -6.0, 0.2, 60, 60)
        lethal = np.zeros(g.shape, bool)
        reasons = np.zeros(g.shape, np.uint16)
        cells = {"wall": (1.1, 0.1), "step": (-1.1, 0.1), "empty": (0.1, 2.1), "far": (5.3, 0.1)}
        for name, (x, y) in cells.items():
            i, j, _ = g.index(np.array([[x, y]]))
            lethal[j[0], i[0]] = True
            reasons[j[0], i[0]] = T.R_STEP if name == "step" else T.R_OBSTACLE
        near = np.array([[1.02, 0.03, 0.5], [1.02, 0.03, 0.9], [1.02, 0.17, 0.5], [-1.1, 0.1, 0.12], [5.3, 0.1, 0.5]])
        P = LL.costmap_obstacles(g, lethal, reasons, near, (0.0, 0.0), 5.0, 0.05, 2)

        def n_in(x, y):
            return int(np.sum((np.abs(P[:, 0] - x) < 0.1) & (np.abs(P[:, 1] - y) < 0.1)))
        self.assertEqual(n_in(1.1, 0.1), 2)                  # the two 5 cm columns of the wall's points
        np.testing.assert_allclose(sorted(P[(np.abs(P[:, 0] - 1.1) < 0.1), 1]), [0.025, 0.175], atol=1e-9)
        self.assertEqual((n_in(-1.1, 0.1), n_in(0.1, 2.1), n_in(5.3, 0.1)), (4, 4, 4))
        np.testing.assert_allclose(LL.costmap_obstacles(g, lethal, reasons, None, (0.0, 0.0), 5.0, 0.05, 2),
                                   LL.LiveLayer.cell_points(g, lethal, sub=2))


class TestMeasures(unittest.TestCase):
    def setUp(self):
        # two walls along x at y = +0.50 and y = -0.40 (5 cm spacing, heights 0.2-1.0)
        x = np.arange(-2.0, 2.0, 0.05)
        h = np.arange(0.2, 1.01, 0.2)
        X, H = np.meshgrid(x, h)
        self.walls = np.r_[np.c_[X.ravel(), np.full(X.size, 0.5), H.ravel()],
                           np.c_[X.ravel(), np.full(X.size, -0.4), H.ravel()]]

    def test_free_width(self):
        w = NC.free_width(self.walls, (0.0, 0.0, 0.0))
        self.assertAlmostEqual(w["width_m"], 0.9, places=6)
        self.assertAlmostEqual(w["centre_m"], 0.05, places=6)
        # rotated frame: the same walls seen from a pose heading west
        w2 = NC.free_width(self.walls, (0.0, 0.1, math.pi))
        self.assertAlmostEqual(w2["left_m"], 0.5, places=6)
        self.assertAlmostEqual(w2["right_m"], 0.4, places=6)
        # beyond the walls' end: nothing seen, both sides open
        w3 = NC.free_width(self.walls, (5.0, 0.0, 0.0), max_side_m=1.5)
        self.assertEqual((w3["n_left"], w3["n_right"], w3["width_m"]), (0, 0, 3.0))
        # out of the band: ignored
        low = np.c_[self.walls[:, :2] * [1, 0.5], np.full(len(self.walls), 0.05)]
        self.assertAlmostEqual(NC.free_width(np.r_[self.walls, low], (0.0, 0.0, 0.0))["width_m"], 0.9, places=6)
        # a straight reverse of 2 m from x = 2.5 meets the walls' end: the swept stretch counts
        self.assertAlmostEqual(NC.free_width(self.walls, (2.5, 0.0, 0.0), -2.0, 0.0)["width_m"], 0.9, places=6)
        self.assertEqual(NC.free_width(self.walls, (4.5, 0.0, 0.0), -2.0, 0.0)["n_left"], 0)

    def test_widths_along_and_clearance(self):
        poses = np.c_[np.arange(-1.0, 3.01, 0.5), np.zeros(9), np.zeros(9)]
        left, right, nl, nr = NC.widths_along(self.walls, poses, max_side_m=1.0)
        np.testing.assert_allclose(left[:4], 0.5, atol=1e-6)
        np.testing.assert_allclose(right[:4], 0.4, atol=1e-6)
        self.assertEqual(int(nl[-1]), 0)
        self.assertAlmostEqual(left[-1], 1.0)
        c = NC.clearance(self.walls, poses[:3])
        np.testing.assert_allclose(c, 0.4 - 0.335, atol=1e-6)
        post = np.r_[self.walls, [[2.3, 0.0, 0.5]]]
        S = NC.straight_poses((0.0, 0.0, 0.0), 2.0)
        self.assertAlmostEqual(float(S[-1, 0]), 2.0)
        c2 = NC.clearance(post, S)
        self.assertAlmostEqual(float(c2[0]), 0.065, places=6)
        self.assertAlmostEqual(float(c2[-1]), 0.0, places=6)            # the post inside the footprint at x = 2
        B = NC.straight_poses((0.0, 0.0, 0.0), -1.0)
        self.assertAlmostEqual(float(B[-1, 0]), -1.0)


if __name__ == "__main__":
    unittest.main()
