"""Unit tests (stdlib unittest, Python 3.8+): python -m unittest discover -s map_session_logger/test"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

from map_session_logger import geometry as g  # noqa: E402
from map_session_logger.keyframes import (KeyframeSelector, NoveltyFilter, RangeImage, ScanQueue, TimeBuffer,  # noqa: E402
                                          mean_accel, reduce_scan)


def random_pose(rng):
    T = np.eye(4)
    T[:3, :3] = g.so3_exp(rng.normal(size=3))
    T[:3, 3] = rng.normal(size=3) * 10
    return T


class GeometryTest(unittest.TestCase):
    def test_quat_roundtrip(self):
        rng = np.random.default_rng(0)
        R = g.so3_exp(rng.normal(size=(200, 3)) * 2)
        q = g.rot_to_quat(R)
        self.assertTrue(np.allclose(g.quat_to_rot(q), R, atol=1e-9))
        self.assertTrue(np.all(q[:, 3] >= 0))
        # special cases: identity and 180 deg rotations
        for R1 in [np.eye(3), np.diag([1.0, -1, -1]), np.diag([-1.0, 1, -1]), np.diag([-1.0, -1, 1])]:
            self.assertTrue(np.allclose(g.quat_to_rot(g.rot_to_quat(R1)), R1, atol=1e-9))

    def test_log_exp_inv(self):
        rng = np.random.default_rng(1)
        w = rng.normal(size=(50, 3))
        w = w / np.linalg.norm(w, axis=1, keepdims=True) * rng.uniform(0, 3.0, (50, 1))
        self.assertTrue(np.allclose(g.so3_log(g.so3_exp(w)), w, atol=1e-8))
        T = random_pose(rng)
        self.assertTrue(np.allclose(g.inv(T) @ T, np.eye(4), atol=1e-12))
        self.assertAlmostEqual(float(g.rot_angle(g.so3_exp(np.array([0, 0, 0.3])))), 0.3, places=9)

    def test_rot_between(self):
        a, b = np.array([0.1, 0.2, 9.8]), np.array([0, 0, 1.0])
        R = g.rot_between(a, b)
        self.assertTrue(np.allclose(R @ (a / np.linalg.norm(a)), b, atol=1e-12))
        R = g.rot_between(np.array([0, 0, 1.0]), np.array([0, 0, -1.0]))
        self.assertTrue(np.allclose(R @ [0, 0, 1.0], [0, 0, -1.0], atol=1e-12))

    def test_voxel_keys(self):
        p = np.array([[0.05, 0.05, 0.05], [0.15, 0.05, 0.05], [-0.05, 0.0, 0.0], [1000.0, -2000.0, 3.0]])
        k = g.pack_voxel_keys(p, 0.1)
        self.assertEqual(len(set(k.tolist())), 4)
        self.assertTrue(np.array_equal(g.unpack_voxel_keys(k), np.floor(p / 0.1).astype(np.int64)))

    def test_voxel_downsample(self):
        p = np.array([[0.01, 0.01, 0.0], [0.03, 0.01, 0.0], [0.5, 0.5, 0.5]])
        out, attrs, cnt = g.voxel_downsample(p, 0.2, {"i": np.array([1.0, 3.0, 10.0])})
        self.assertEqual(len(out), 2)
        j = int(np.argmin(out[:, 0]))
        self.assertTrue(np.allclose(out[j], [0.02, 0.01, 0.0]))
        self.assertAlmostEqual(float(attrs["i"][j]), 2.0)
        self.assertEqual(int(cnt[j]), 2)

    def test_trajectory_interpolation(self):
        st = np.array([0.0, 1.0, 2.0])
        T = np.stack([np.eye(4)] * 3)
        T[1, :3, 3] = [1, 0, 0]
        T[1, :3, :3] = g.rot_z(0.2)
        T[2, :3, 3] = [2, 0, 0]
        T[2, :3, :3] = g.rot_z(0.4)
        tr = g.Trajectory(st, T)
        Ti, ok = tr.interpolate([0.5, 1.5, 3.0], max_gap=1.5)
        self.assertTrue(ok[0] and ok[1] and not ok[2])
        self.assertTrue(np.allclose(Ti[0, :3, 3], [0.5, 0, 0]))
        self.assertAlmostEqual(float(g.yaw_of(Ti[1, :3, :3])), 0.3, places=9)

    def test_deskew(self):
        # sensor moving +x at 1 m/s; a wall point at x=10 m measured at t=0 and t=0.1 is the same world point
        st = np.array([0.0, 0.1])
        T = np.stack([np.eye(4)] * 2)
        T[1, 0, 3] = 0.1
        tr = g.Trajectory(st, T)
        world = np.array([10.0, 0.0, 0.0])
        xyz = np.array([world - [0.0, 0, 0], world - [0.05, 0, 0], world - [0.1, 0, 0]])
        t = np.array([0.0, 0.05, 0.1])
        out, ok = g.deskew_points(xyz, t, tr, 0.1)
        self.assertTrue(ok)
        self.assertTrue(np.allclose(out, [world - [0.1, 0, 0]] * 3, atol=1e-9))


    def test_odometry_restart(self):
        """A FAST-LIO restart = back at the origin of a new frame after having moved / turned away from it."""
        far = g.pose_matrix(np.array([35.0, -4.0, 0.3]), np.array([0.0, 0.0, math.sin(0.4), math.cos(0.4)]))
        origin = np.eye(4)
        turned = g.pose_matrix(np.zeros(3), np.array([0.0, 0.0, math.sin(0.15), math.cos(0.15)]))   # 17 deg
        step = far.copy()
        step[0, 3] += 0.1
        self.assertTrue(g.is_odometry_restart(far, origin))
        self.assertTrue(g.is_odometry_restart(turned, origin))     # restarted where it started, but facing elsewhere
        self.assertFalse(g.is_odometry_restart(far, step))         # normal motion
        self.assertFalse(g.is_odometry_restart(origin, origin))    # standing at the start
        near = origin.copy()
        near[0, 3] = 0.3
        self.assertFalse(g.is_odometry_restart(near, origin))      # moving near the start


class KeyframeTest(unittest.TestCase):
    def test_selector(self):
        s = KeyframeSelector(1.0, 10.0, 10.0, 0.1, 2.0)
        T = np.eye(4)
        self.assertEqual(s.check(0.0, T), "first")
        T1 = T.copy()
        T1[0, 3] = 0.5
        self.assertIsNone(s.check(1.0, T1))
        T1[0, 3] = 1.0
        self.assertEqual(s.check(2.0, T1), "dist")
        T2 = T1.copy()
        T2[:3, :3] = g.rot_z(math.radians(11))
        self.assertEqual(s.check(3.0, T2), "angle")
        # stationary with jitter: no keyframe however long
        T3 = T2.copy()
        T3[0, 3] += 0.03
        self.assertIsNone(s.check(100.0, T3))
        # slow motion: time keyframe after 10 s
        T3[0, 3] += 0.2
        self.assertEqual(s.check(110.0, T3), "time")

    def test_range_image(self):
        ri = RangeImage(64, 360)
        pts = np.array([[10.0, 0.0, 0.0], [5.0, 0.0, 0.0], [0.0, 20.0, 1.0], [1.0, 0.0, 50.0]])
        img = ri.encode(pts)
        r = ri.decode(img)
        row, col, rng, valid = ri.pixel(pts)
        self.assertFalse(valid[3])  # above the vertical field of view
        self.assertAlmostEqual(float(r[row[0], col[0]]), 5.0, delta=ri.range_tolerance(5.0))  # min range per pixel
        self.assertAlmostEqual(float(r[row[2], col[2]]), float(np.linalg.norm(pts[2])), delta=ri.range_tolerance(20.0))
        self.assertEqual(int(np.isfinite(r).sum()), 2)
        back = ri.to_points(img)
        self.assertEqual(len(back), 2)

    def test_novelty(self):
        nf = NoveltyFilter(0.2, window_m=30.0, refine_ratio=0.5)
        T = np.eye(4)
        pts = np.array([[10.0, 0.0, 0.0], [10.0, 5.0, 0.0]])
        self.assertTrue(nf.filter(T, pts, 0.0).all())
        self.assertFalse(nf.filter(T, pts, 1.0).any())          # already stored
        T2 = np.eye(4)
        T2[0, 3] = 6.0                                          # now 4 m away (< 0.5 * 10 m): refine the first point
        m = nf.filter(T2, pts - [6.0, 0, 0], 6.0)
        self.assertTrue(m[0] and not m[1])
        self.assertTrue(nf.filter(T, pts, 40.0).all())          # expired after 30 m of path
        off = NoveltyFilter(0.2, window_m=0.0)
        self.assertTrue(off.filter(T, pts, 0.0).all() and off.filter(T, pts, 1.0).all())

    def test_time_buffer_and_accel(self):
        b = TimeBuffer(10.0)
        for t in [0.0, 1.0, 2.0, 1.5]:
            b.add(t, t)
        self.assertEqual(b.t, [0.0, 1.0, 1.5, 2.0])
        self.assertEqual(b.nearest(1.6, 0.2), (1.5, 1.5))
        self.assertIsNone(b.nearest(5.0, 0.5))
        b.add(20.0, 20.0)
        self.assertEqual(b.t, [20.0])
        a = TimeBuffer(5.0)
        for i in range(10):
            a.add(i * 0.1, np.array([0.0, 0.0, 9.8 + i * 0.01]))
        m = mean_accel(a, 0.9, 1.0)
        self.assertAlmostEqual(float(m[2]), 9.8 + 0.045, places=9)

    def test_scan_queue_late_odometry(self):
        """Every scan gets its odometry, in order, however many scans later it arrives; only a longer wait loses any."""
        for late, lost in ((0, 0), (1, 0), (7, 0), (30, 10)):
            q, got = ScanQueue(max_scans=20), []
            self.assertIsNone(q.take(None))
            for k in range(60):
                q.add(0.1 * k, k)
                while k >= late:                                # the odometry of scan k - late arrives now
                    hit = q.take(0.1 * (k - late))
                    if hit is None:
                        break
                    got.append(hit[1])
            self.assertEqual(got, sorted(got))
            if late < 20:
                self.assertEqual(got, list(range(60 - late)))
            self.assertEqual(q.lost > 0, lost > 0)

    def test_reduce_scan(self):
        xyz = np.array([[0.5, 0, 0], [5.0, 0, 0], [5.01, 0.01, 0], [100.0, 0, 0]])
        out, attrs, cnt = reduce_scan(xyz, {"intensity": np.array([1, 2, 4, 8])}, 1.0, 80.0, 0.2)
        self.assertEqual(len(out), 1)
        self.assertAlmostEqual(float(attrs["intensity"][0]), 3.0)


if __name__ == "__main__":
    unittest.main()
