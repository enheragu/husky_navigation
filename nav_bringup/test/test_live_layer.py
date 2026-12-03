"""Live traversability layer on synthetic ray-cast scans (stdlib unittest; Python 3.8 venv and RoboStack 3.12).

  python -m unittest discover -s nav_bringup/test
"""
import os
import sys
import time
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from sim_scan import box, pose, scan  # noqa: E402

from nav_bringup import live_layer as LL  # noqa: E402
from umh_map_builder import traversability as T  # noqa: E402

BASE_Z = 0.132
T_BASE_SENSOR = pose(0.006, 0.0, 0.0, 0.825)


def run(layer, boxes, poses, ground_z=0.0, cols=512):
    """Feed one scan per pose (x, y, yaw) and return the last update."""
    res = None
    for k, (x, y, yaw) in enumerate(poses):
        Twb = pose(x, y, yaw, ground_z + BASE_Z)
        Tws = Twb @ T_BASE_SENSOR
        Ps, ring, col, Pw = scan(Tws[:3, 3], yaw, boxes, cols=cols)
        keep = layer.filter_scan(Ps)
        layer.add_scan(Pw[keep], Tws, P_sensor=Ps[keep], ring=ring[keep], t=0.1 * k)
        layer.add_pose(0.1 * k, Twb)
        res = layer.update(Twb)
    return res


def cell(res, x, y):
    i, j, ok = res["grid"].index(np.array([[x, y]]))
    assert ok[0]
    return j[0], i[0]


def region(res, x0, x1, y0, y1):
    X, Y = res["grid"].centers()
    return (X >= x0) & (X < x1) & (Y >= y0) & (Y < y1)


def ground_rows_scan(Tws, lawn=None, W=1024, refl=6.0):
    """Organised ground rows (beams -22..-6 deg, full columns) of a flat ground at z = 0 seen from the sensor pose Tws:
    world points (R, W, 3), ranges, reflectivity (lawn box (x0, x1, y0, y1): true reflectivity 13 instead of 6; the
    sensor's near-range artefact of the default curve applied)."""
    from map_session_logger.surface import RangeCurve
    el = np.radians(np.linspace(-22.0, -6.0, 40))
    az = 2 * np.pi * np.arange(W) / W
    E_, A = np.meshgrid(el, az, indexing="ij")
    D = np.stack([np.cos(E_) * np.cos(A), np.cos(E_) * np.sin(A), np.sin(E_)], -1) @ Tws[:3, :3].T
    h = Tws[2, 3]
    r = h / -D[..., 2]
    P = Tws[:3, 3] + D * r[..., None]
    true = np.full(r.shape, refl)
    if lawn is not None:
        m = (P[..., 0] >= lawn[0]) & (P[..., 0] < lawn[1]) & (P[..., 1] >= lawn[2]) & (P[..., 1] < lawn[3])
        true[m] = 13.0
    meas = np.expm1(np.log1p(true) + RangeCurve.default()(r))
    return P, r, meas, np.ones(r.shape, bool)


class TestLiveLayer(unittest.TestCase):
    def test_surface_close(self):
        try:
            from map_session_logger import surface  # noqa: F401
        except ImportError:
            self.skipTest("map_session_logger.surface not installed")
        lawn = (2.0, 9.0, 1.5, 6.0)
        res = {}
        for on in (False, True):
            layer = LL.LiveLayer({"window_m": 20.0, "surface_close": on}, T_base_sensor=T_BASE_SENSOR)
            out = None
            for k in range(25):
                x = -2.0 + 0.3 * k
                Twb = pose(x, 0.0, 0.0, BASE_Z)
                Tws = Twb @ T_BASE_SENSOR
                Ps, ring, col, Pw = scan(Tws[:3, 3], 0.0, [], cols=512)
                keep = layer.filter_scan(Ps)
                layer.add_scan(Pw[keep], Tws, P_sensor=Ps[keep], ring=ring[keep], t=0.1 * k)
                layer.add_pose(0.1 * k, Twb)
                P, r, refl, valid = ground_rows_scan(Tws, lawn)
                layer.add_surface_scan(P, r, refl, valid, Tws, t=0.1 * k)
                if k % 2:
                    out = layer.update(Twb)
            res[on] = out
        lawn_cells = region(res[True], 3.0, 8.0, 2.5, 5.0)
        path_cells = region(res[True], 2.0, 6.0, -0.4, 0.4)
        self.assertGreater(np.mean(res[True]["lethal"][lawn_cells]), 0.8)
        self.assertTrue(np.all((res[True]["reasons"][lawn_cells & res[True]["lethal"]] & T.R_NONPAVED) > 0))
        self.assertEqual(int(res[True]["lethal"][path_cells].sum()), 0)
        self.assertEqual(int(res[False]["lethal"][lawn_cells].sum()), 0)

    def test_objects_overhangs_ground(self):
        boxes = [box(5.0, 5.4, 1.0, 1.4, 0.0, 1.7),          # person
                 box(-2.0, 12.0, 5.0, 5.3, 0.0, 2.5),        # wall
                 box(3.0, 9.0, -4.0, -1.5, 2.6, 4.0),        # canopy (no trunk inside the window)
                 box(8.0, 8.3, -3.0, 3.0, 1.9, 2.2),         # door lintel over the path
                 box(10.0, 13.0, -3.0, 3.0, 0.0, 0.15),      # raised platform (curb 15 cm)
                 box(3.0, 3.3, -1.0, -0.7, 0.0, 0.6)]        # bollard
        layer = LL.LiveLayer({"window_m": 26.0}, T_base_sensor=T_BASE_SENSOR)
        poses = [(-1.0 + 0.15 * k, 0.0, 0.0) for k in range(12)]
        res = run(layer, boxes, poses)
        L, F = res["lethal"], res["free"]
        self.assertTrue(L[region(res, 5.0, 5.4, 1.0, 1.4)].any(), "person")
        self.assertTrue(L[region(res, 0.0, 10.0, 5.0, 5.3)].mean() > 0.5, "wall")
        self.assertTrue(L[region(res, 3.0, 3.3, -1.0, -0.7)].any(), "bollard")
        under = region(res, 3.6, 8.6, -3.6, -1.9)
        self.assertEqual(int(L[under].sum()), 0, "canopy must not be an obstacle")
        self.assertGreater(F[under].mean(), 0.8)
        lint = region(res, 7.8, 8.5, -2.5, 2.5)
        self.assertEqual(int(L[lint].sum()), 0, "door lintel must not be an obstacle")
        edge = region(res, 9.8, 10.2, -2.0, 2.0)
        self.assertGreater(L[edge].mean(), 0.5, "curb edge")
        top = region(res, 10.8, 12.0, -1.5, 1.5)
        self.assertLess(L[top].mean(), 0.1, "platform top is traversable")
        ground = region(res, 0.0, 9.0, -1.0, 0.8) & ~region(res, 2.8, 3.5, -1.2, -0.5)
        self.assertLess(L[ground].mean(), 0.01, "open ground")
        self.assertEqual(int(L[res["hint"]].sum()), 0)

    def test_moving_person_cleared(self):
        layer = LL.LiveLayer({"window_m": 24.0}, T_base_sensor=T_BASE_SENSOR)
        person_a = box(6.0, 6.4, 0.0, 0.4, 0.0, 1.7)
        person_b = box(6.0, 6.4, 3.0, 3.4, 0.0, 1.7)
        wall = box(15.0, 15.5, -8.0, 8.0, 0.0, 3.0)
        poses = [(0.0, 0.0, 0.0)] * 4
        res = run(layer, [person_a, wall], poses)
        self.assertTrue(res["lethal"][region(res, 6.0, 6.4, 0.0, 0.4)].any())
        res = run(layer, [person_b, wall], poses)
        self.assertFalse(res["lethal"][region(res, 6.0, 6.4, 0.0, 0.4)].any(), "the person left: cleared")
        self.assertTrue(res["lethal"][region(res, 6.0, 6.4, 3.0, 3.4)].any())

    def test_low_obstacle_kept_in_blind_zone(self):
        layer = LL.LiveLayer({"window_m": 24.0}, T_base_sensor=T_BASE_SENSOR)
        low = box(3.0, 3.4, -0.3, 0.3, 0.0, 0.35)
        wall = box(15.0, 15.5, -8.0, 8.0, 0.0, 3.0)
        poses = [(-4.0 + 0.25 * k, 0.0, 0.0) for k in range(23)]   # ends at x = 1.5: box 0.9 m ahead of the bumper
        res = run(layer, [low, wall], poses)
        self.assertTrue(res["lethal"][region(res, 3.0, 3.4, -0.3, 0.3)].any(), "low box in the blind zone kept")

    def test_drop_is_lethal(self):
        # upper level (top z = 1.0) for x < 6, lower ground (z = 0) beyond: a 1 m ledge
        upper = box(-30.0, 6.0, -30.0, 30.0, -1.0, 1.0)
        layer = LL.LiveLayer({"window_m": 24.0}, T_base_sensor=T_BASE_SENSOR)
        poses = [(-2.0 + 0.3 * k, 0.0, 0.0) for k in range(11)]       # ends 5 m before the edge
        res = run(layer, [upper], poses, ground_z=1.0)
        band = region(res, 6.0, 7.0, -2.0, 2.0) | region(res, 5.6, 6.0, -2.0, 2.0)
        self.assertTrue(res["lethal"][band].any(), "ledge")
        self.assertLess(res["lethal"][region(res, 0.0, 5.0, -2.0, 2.0)].mean(), 0.02)

    def test_cell_points_cover_cells(self):
        layer = LL.LiveLayer({}, T_base_sensor=T_BASE_SENSOR)
        from umh_map_builder.elevation import GridSpec
        g = GridSpec(0.0, 0.0, 0.2, 5, 5)
        m = np.zeros(g.shape, bool)
        m[2, 3] = True
        P = layer.cell_points(g, m, sub=2)
        self.assertEqual(len(P), 4)
        np.testing.assert_allclose(sorted(P[:, 0]), [0.65, 0.65, 0.75, 0.75])
        np.testing.assert_allclose(sorted(P[:, 1]), [0.45, 0.45, 0.55, 0.55])

    def test_deskew_rotation(self):
        T0 = pose(0, 0, 0.0)
        T1 = pose(0.1, 0, 0.2)
        P = np.array([[10.0, 0, 0], [10.0, 0, 0]])
        W = LL.deskew_scan(P, np.array([0, 1]), np.array([0.0, 0.1]), T0, T1, 0.0, 0.1)
        np.testing.assert_allclose(W[0], [10.0, 0, 0], atol=1e-9)
        np.testing.assert_allclose(W[1], [0.1 + 10 * np.cos(0.2), 10 * np.sin(0.2), 0], atol=1e-9)

    def test_runtime(self):
        boxes = [box(-12.0, 12.0, 6.0, 6.5, 0.0, 3.0), box(-12.0, 12.0, -6.5, -6.0, 0.0, 3.0)]
        boxes += [box(x, x + 0.4, y, y + 0.4, 0.0, 1.0) for x in range(-10, 10, 3) for y in (-4, 3)]
        layer = LL.LiveLayer({"window_m": 30.0}, T_base_sensor=T_BASE_SENSOR)
        run(layer, boxes, [(-2.0 + 0.1 * k, 0.0, 0.0) for k in range(5)])
        tic = time.time()
        res = layer.update(pose(-1.6, 0.0, 0.0, BASE_Z))
        dt = time.time() - tic
        self.assertLess(dt, 3.0)
        self.assertTrue(res["lethal"].any())


if __name__ == "__main__":
    unittest.main()
