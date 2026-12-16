"""lidar_localization unit tests (stdlib unittest; Python 3.8 venv and 3.12 RoboStack; numpy, scipy, kiss-icp).

  python -m unittest discover -s lidar_localization/test
"""
import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim  # noqa: E402,F401  (sets sys.path)

from map_session_logger.geometry import rot_z, so3_exp, transform  # noqa: E402
from lidar_localization import evaluation as E  # noqa: E402
from lidar_localization.buffers import GravityEstimator, PoseBuffer, ScanBuffer  # noqa: E402
from lidar_localization.filter import (CorrectionFilter, apply_about, delta_about, recentre_jacobian,  # noqa: E402
                                       registration_covariance)
from lidar_localization.guard import OdomGuard  # noqa: E402


def pose(x, y, yaw, z=0.0):
    T = np.eye(4)
    T[:3, :3] = rot_z(yaw)
    T[:3, 3] = [x, y, z]
    return T


class TestFilter(unittest.TestCase):
    def test_apply_delta_roundtrip(self):
        c = np.array([120.0, -40.0, 1.0])
        d = np.array([0.01, -0.02, 0.05, 0.3, -0.2, 0.1])
        T = apply_about(np.eye(4), d, c)
        np.testing.assert_allclose(delta_about(T, c), d, atol=1e-9)
        # the robot position c moves only by the translation part
        np.testing.assert_allclose(transform(T, c[None])[0], c + d[3:], atol=1e-9)

    def test_recentre(self):
        # the same physical correction expressed about two centres
        c1, c2 = np.array([0.0, 0, 0]), np.array([30.0, 10, 0])
        d1 = np.array([0, 0, 0.01, 0.1, 0, 0])
        T = apply_about(np.eye(4), d1, c1)
        d2 = delta_about(T, c2)
        np.testing.assert_allclose(recentre_jacobian(c2 - c1) @ d1, d2, atol=2e-3)

    def test_converges_and_gates(self):
        rng = np.random.default_rng(1)
        truth = pose(2.0, -1.0, math.radians(3))       # T_map_ci
        f = CorrectionFilter()
        f.reset(pose(1.5, -0.6, 0.0), np.diag([1e-4, 1e-4, 0.01, 1.0, 1.0, 0.25]), np.zeros(3))
        R = np.diag([np.radians(0.2) ** 2] * 3 + [0.03 ** 2] * 3)
        for k in range(30):
            T_ci_body = pose(k * 1.0, 0.0, 0.0)
            c = (f.T @ T_ci_body)[:3, 3]
            f.predict(c, 1.0, 1.0)
            meas = truth @ T_ci_body
            meas[:3, 3] += rng.normal(0, 0.02, 3)
            ok, d2, _ = f.update(meas, T_ci_body, R)
            self.assertTrue(ok)
        err = f.pose(pose(30, 0, 0))[:3, 3] - (truth @ pose(30, 0, 0))[:3, 3]
        self.assertLess(np.linalg.norm(err[:2]), 0.05)
        sxy, _, syaw = f.sigmas()
        self.assertLess(sxy, 0.1)
        # an outlier 3 m off is gated
        T_ci_body = pose(31, 0, 0)
        meas = truth @ T_ci_body
        meas[0, 3] += 3.0
        ok, d2, _ = f.update(meas, T_ci_body, R)
        self.assertFalse(ok)
        self.assertGreater(d2, 22.0)

    def test_registration_covariance_degenerate(self):
        # corridor along x: all normals along y / z -> x translation unobservable
        n = np.zeros((500, 3))
        n[:250, 1] = 1.0
        n[250:, 2] = 1.0
        q = np.random.default_rng(0).uniform(-10, 10, (500, 3))
        J = np.c_[np.cross(q, n), n]
        C = registration_covariance(J.T @ J, 500, 0.05)
        self.assertGreater(C[3, 3], 100 * C[4, 4])


class TestGuard(unittest.TestCase):
    def run_guard(self, mod=None, wheels=1.0, n=200, imu_gap=None):
        g = OdomGuard()
        for k in range(n):
            t = 100.0 + 0.1 * k
            T = pose(1.0 * k * 0.1, 0.0, 0.0)
            if mod:
                T = mod(t, T)
            for j in range(10):
                ti = t + 0.01 * j
                if imu_gap is None or not (imu_gap[0] <= ti < imu_gap[1]):
                    g.on_imu(ti)
            g.on_wheel(t, wheels)
            g.on_odometry(t, T)
        return g, g.health(100.0 + 0.1 * n)

    def test_nominal(self):
        _, (h, r, _) = self.run_guard()
        self.assertEqual(h, "ok", r)

    def test_jump(self):
        g, (h, r, onset) = self.run_guard(lambda t, T: pose(T[0, 3] + (3.0 if t >= 110 else 0.0), 0, 0))
        self.assertEqual(h, "fail")
        self.assertIn("jump", r[0])
        self.assertAlmostEqual(onset, 109.9, places=3)

    def test_vertical_runaway(self):
        def m(t, T):
            if t >= 110:
                T = T.copy()
                T[2, 3] = -0.5 * (t - 110) ** 2
            return T
        _, (h, r, onset) = self.run_guard(m)
        self.assertEqual(h, "fail")
        self.assertIn("vertical", r[0])
        self.assertLess(onset, 111.5)

    def test_speed_vs_wheels(self):
        # LiDAR odometry runs at 1 m/s while the wheels say 0.1 m/s
        _, (h, r, _) = self.run_guard(wheels=0.1)
        self.assertEqual(h, "fail")
        self.assertIn("wheels", r[0])

    def test_imu_gap(self):
        _, (h, r, _) = self.run_guard(imu_gap=(110.0, 112.0))
        self.assertEqual(h, "fail")
        self.assertIn("imu", r[0])

    def test_silence_on_the_clock(self):
        # late messages are not lost messages: only a long silence, counted from the end of the caller's work, fails
        g, (h, r, _) = self.run_guard()          # last odometry at 119.9, last IMU at 119.99
        self.assertEqual(g.health(122.5)[0], "warn")
        self.assertEqual(g.health(125.0, clock=False)[0], "ok")
        self.assertEqual(g.health(125.0, idle_since=124.9)[0], "ok")
        self.assertEqual(g.health(128.0, idle_since=124.9)[0], "warn")
        h, r, onset = g.health(129.0, idle_since=124.9)
        self.assertEqual(h, "fail")
        self.assertIn("silent", r[0])
        self.assertAlmostEqual(onset, 119.99, places=3)

    def test_reset(self):
        g = OdomGuard()
        for k in range(50):
            g.on_odometry(100 + 0.1 * k, pose(0.1 * k, 0, 0))
        self.assertEqual(g.on_odometry(110.0, np.eye(4)), "reset")


class TestBuffers(unittest.TestCase):
    def test_pose_buffer(self):
        b = PoseBuffer()
        b.add(0.0, pose(0, 0, 0))
        b.add(1.0, pose(1, 0, 0.2))
        T = b.at(0.5, max_gap=2.0)
        self.assertAlmostEqual(T[0, 3], 0.5)
        self.assertAlmostEqual(math.atan2(T[1, 0], T[0, 0]), 0.1, places=6)
        self.assertIsNone(b.at(1.5))
        self.assertIsNone(b.at(0.5))          # across a gap > max_gap (0.5 s)

    def test_gravity(self):
        g = GravityEstimator({"accel_bias": [0.24, 0.0, 0.0]})
        R = so3_exp(np.array([0.05, -0.03, 0.4]))       # body tilted in camera_init
        T = np.eye(4)
        T[:3, :3] = R
        for k in range(300):
            t = 0.1 * k
            g.on_imu(t, sim.imu_acc(T))
            g.on_odometry(t, R)
        up = g.up_body(R)
        np.testing.assert_allclose(up, R.T @ np.array([0, 0, 1.0]), atol=1e-6)

    def test_submap_frame(self):
        sb = ScanBuffer()
        pts = np.array([[5.0, 0.0, 0.0]])
        sb.add(0.0, pose(0, 0, 0), pts)
        sb.add(1.0, pose(2, 0, 0), np.zeros((0, 3)))
        m = sb.submap(pose(2, 0, 0), voxel=None)
        np.testing.assert_allclose(m, [[3.0, 0.0, 0.0]], atol=1e-6)


class TestEvaluation(unittest.TestCase):
    def test_reexpress(self):
        # version B = version A moved by a rigid transform: re-expressed poses come back exactly
        rng = np.random.default_rng(0)
        kA = np.array([pose(x, rng.uniform(-1, 1), rng.uniform(-1, 1)) for x in np.arange(0, 100, 2.0)])
        M = pose(3.0, -2.0, math.radians(1.5))
        kB = M @ kA
        X_A = np.array([pose(x + 0.5, 0.3, 0.2) for x in np.arange(5, 95, 7.0)])
        out, spread = E.reexpress(M @ X_A, kA, kB)
        np.testing.assert_allclose(out, X_A, atol=1e-6)
        far, _ = E.reexpress(np.array([pose(500, 500, 0)]), kA, kB)
        self.assertTrue(np.isnan(far[0, 0, 0]))

    def test_errors_and_fractions(self):
        t = np.arange(0, 10, 0.1)
        T = np.array([pose(x, 0, 0) for x in t])
        est = T.copy()
        est[:, 1, 3] += 0.1
        e = E.errors_at(t[5:-5], T[5:-5], t, est)
        self.assertAlmostEqual(float(np.nanmax(e["xy"])), 0.1, places=6)
        fr = E.time_fractions(t, np.array(["OK"] * 50 + ["LOST"] * 50))
        self.assertAlmostEqual(fr["OK"], 0.5, delta=0.01)


if __name__ == "__main__":
    unittest.main()
