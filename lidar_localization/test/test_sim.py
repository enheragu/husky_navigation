"""Synthetic end-to-end tests of relocalization and of the localizer (ray-cast box world; ~1-2 min).

  python -m unittest discover -s lidar_localization/test
"""
import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim  # noqa: E402
from sim import W  # noqa: E402

from map_session_logger.geometry import inv, pose_matrix, transform  # noqa: E402
from map_session_logger.keyframes import RangeImage  # noqa: E402
from umh_map_builder.scancontext import ScanContext  # noqa: E402
from lidar_localization.localizer import LOST, OK, Localizer  # noqa: E402
from lidar_localization.maps import PlaceDB  # noqa: E402
from lidar_localization.relocalization import Prior, Query, Relocalizer, scan_context_query  # noqa: E402

UP = np.array([0.0, 0.0, 1.0])


def place_db(fake, boxes):
    """Scan Context of every map keyframe from its full scan's range image (as the map sessions do)."""
    ri, sc = RangeImage(), ScanContext()
    D = [sc.describe(ri.to_points(ri.encode(sim.scan(T, boxes, voxel=None)))) for T in fake.kf_T]
    return PlaceDB(np.array(D), fake.kf_T, np.zeros(len(D), np.int32), "sim", ["sim"])


def query(T_body_path, k, boxes, n=10, step=3):
    """Local submap of n scans before index k (every `step`), in the body frame at k."""
    Tk = T_body_path[k]
    pts = [transform(inv(Tk) @ T_body_path[j], sim.scan(T_body_path[j], boxes)) for j in range(max(k - n * step, 0), k + 1, step)]
    src = np.concatenate(pts)
    recent = np.concatenate(pts[-4:])
    return Query(0.0, src, UP, scan_context_query(recent, UP)), Tk


class TestRelocalization(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.boxes = W.make_world(seed=0)
        cls.T_base = W.gt_trajectory(1, laps=1.0, wobble=0.0)
        cls.T_body = cls.T_base @ sim.SENSOR
        cls.map = sim.FakeMap(cls.boxes, cls.T_base, step=20)
        cls.db = place_db(cls.map, cls.boxes)
        cls.reloc = Relocalizer(cls.map, cls.db, log=lambda s: None)

    def check(self, res, T_true, tol=0.15):
        self.assertTrue(res["ok"], res.get("reason"))
        self.assertLess(np.linalg.norm(res["T"][:2, 3] - T_true[:2, 3]), tol)
        d = inv(T_true) @ res["T"]
        self.assertLess(abs(math.degrees(math.atan2(d[1, 0], d[0, 0]))), 1.0)

    def test_gnss_prior(self):
        q, Tk = query(self.T_body, 1500, self.boxes)
        res = self.reloc.search(q, [Prior(Tk[:2, 3] + [3.0, -2.0], 5.0, None, None, "gnss")], use_sc=True)
        self.check(res, Tk)

    def test_global_scan_context(self):
        """Without any prior: whatever locks must be right (this box world is very self-similar: rows of similar
        buildings on both sides, a point-symmetric block; without the ambiguity test, 300 and 1900 lock 40 m off),
        and the distinctive places do lock."""
        n_ok = 0
        for k in (300, 900, 1500, 2800):
            q, Tk = query(self.T_body, k, self.boxes)
            res = self.reloc.search(q, [], use_sc=True)
            if res["ok"]:
                self.check(res, Tk)
                n_ok += 1
        self.assertGreaterEqual(n_ok, 2)

    def test_wrong_prior_refused(self):
        for k in (300, 1900):
            q, Tk = query(self.T_body, k, self.boxes)
            wrong = Tk[:2, 3] + [0.0, 45.0 if Tk[1, 3] < 30 else -45.0]
            res = self.reloc.search(q, [Prior(wrong, 3.0, 0.0, math.radians(10), "operator")], use_sc=True)
            self.assertFalse(res["ok"] and np.linalg.norm(res["T"][:2, 3] - Tk[:2, 3]) > 0.5, res.get("reason"))

    def test_gnss_inconsistent_refused(self):
        q, Tk = query(self.T_body, 1500, self.boxes)
        # true pose found by Scan Context, but GNSS says 60 m away: refused
        res = self.reloc.search(q, [], gnss=(Tk[:2, 3] + [60.0, 0.0], 3.0), use_sc=True, lever_body=np.zeros(3))
        self.assertFalse(res["ok"])

    def test_periodic_corridor_ambiguous(self):
        # 120 m corridor with identical pillars every 6 m: positions 6 m apart verify alike -> no lock
        boxes = [(np.array([-10.0, 4.0, 0.0]), np.array([130.0, 4.5, 4.0])),
                 (np.array([-10.0, -4.5, 0.0]), np.array([130.0, -4.0, 4.0]))]
        for x in np.arange(-6.0, 126.0, 6.0):
            for y in (-2.5, 2.5):
                boxes.append((np.array([x - 0.2, y - 0.2, 0.0]), np.array([x + 0.2, y + 0.2, 3.0])))
        path = np.array([pose_matrix(np.array([x, 0.0, 0.0]), np.array([0, 0, 0, 1.0])) for x in np.arange(0, 120, 0.1)])
        fake = sim.FakeMap(boxes, path, step=10)
        T_body = path @ sim.SENSOR
        q, Tk = query(T_body, 600, boxes, n=5, step=2)
        res = Relocalizer(fake, None, log=lambda s: None).search(
            q, [Prior(Tk[:2, 3] + [1.0, 0.5], 8.0, None, None, "gnss")], use_sc=False)
        self.assertFalse(res["ok"], res.get("reason"))


class TestLocalizer(unittest.TestCase):
    """Drifting odometry + simulated scans through the full state machine: global lock without GNSS, tracking
    accuracy, map->odom consistency, divergence -> LOST + FAST-LIO restart -> re-anchored."""

    def test_end_to_end(self):
        boxes = W.make_world(seed=0)
        T_base = W.gt_trajectory(1, laps=0.36, wobble=0.2)
        fake = sim.FakeMap(boxes, W.gt_trajectory(1, laps=1.0, wobble=0.0), step=20)
        db = place_db(fake, boxes)
        T_body = T_base @ sim.SENSOR
        odo = W.drift_odometry(T_body, seed=3, yaw_rate_drift_deg_per_m=0.01, scale=1.003)
        # the robot's EKF odom frame: some rotated / shifted frame, drifting slowly
        ekf = np.array([pose_matrix(np.array([5.0 + 0.002 * k, -3.0, 0.0]), np.array([0, 0, math.sin(0.15), math.cos(0.15)]))
                        @ inv(T_base[0]) @ T for k, T in enumerate(T_base)])
        t0 = 1000.0
        stamps = t0 + 0.1 * np.arange(len(T_base))
        restarts = []
        loc = Localizer(fake, db, {"restart_min_interval_s": 1.0}, T_base_body=sim.SENSOR,
                        lookup_odom_base=lambda t: ekf[int(np.clip(round((t - t0) * 10), 0, len(ekf) - 1))],
                        restart_cb=lambda r: restarts.append(loc.now), log=lambda s: None)
        fault_t, restart_delay = t0 + 60.0, 3.0
        rebase = None
        errs, status = [], []
        for k, t in enumerate(stamps):
            T = odo[k]
            if t >= fault_t and not restarts:
                dt = t - fault_t           # FAST-LIO diverges: sinks and slides
                T = pose_matrix(np.array([0.4 * dt * dt, 0.0, -0.6 * dt * dt]), np.array([0, 0, 0, 1.0])) @ T
            elif restarts:
                if t < restarts[0] + restart_delay:
                    continue               # FAST-LIO restarting: nothing published
                if rebase is None:
                    rebase = inv(T)        # new camera_init frame at the restart
                T = rebase @ T
            for j in range(5):
                loc.on_imu(t + 0.02 * j, sim.imu_acc(T_body[k]))
            loc.on_wheel(t, 1.0)
            loc.on_odometry(t, T)
            if k % 2 == 0 or t < fault_t:
                loc.on_scan(t, sim.scan(T_body[k], boxes))
            loc.step(t)
            status.append((t, loc.status))
            Tb = loc.T_map_body(t)
            if Tb is not None and loc.status == OK:
                errs.append((t, np.linalg.norm(Tb[:2, 3] - T_body[k][:2, 3])))
                # map -> odom composes with the EKF odometry to the map pose of base_link
                Tmo = loc.T_map_odom(t)
                np.testing.assert_allclose(Tmo @ ekf[k], Tb @ inv(sim.SENSOR), atol=1e-6)
        st = dict(status)
        first_ok = min(t for t, s in status if s == OK)
        self.assertLess(first_ok - t0, 15.0)
        e = np.array([v for _, v in errs])
        self.assertLess(np.percentile(e, 95), 0.15, "p95 xy error")
        # the divergence is noticed quickly (not OK within 1.2 s, LOST within 1.5 s) and a FAST-LIO restart requested
        not_ok = [t for t, s in status if s != OK and t >= fault_t]
        lost_after = [t for t, s in status if s == LOST and t > fault_t]
        self.assertLess(not_ok[0] - fault_t, 1.2)
        self.assertTrue(lost_after and lost_after[0] - fault_t < 1.5)
        self.assertEqual(len(restarts), 1)
        # never OK with a wrong pose, and OK again after the restart
        ok_after = [t for t, s in status if s == OK and t > restarts[0] + restart_delay]
        self.assertTrue(ok_after, "re-anchored after the FAST-LIO restart")
        self.assertLess(max(v for t, v in errs if not fault_t <= t < fault_t + 1.2), 0.3)
        self.assertIn(st[stamps[-1]], (OK, "DEGRADED"))

    def test_late_messages_do_not_restart_fastlio(self):
        # after a long relocalization the queued messages arrive in any order: odometry first, the IMU of the same time
        # later. Nothing is lost, so FAST-LIO must not be restarted (it was, twice, in the outing of 2026-12-16).
        restarts = []
        loc = Localizer(sim.FakeMap(W.make_world(seed=0), W.gt_trajectory(1, laps=1.0, wobble=0.0), step=20), None, {},
                        T_base_body=sim.SENSOR, restart_cb=restarts.append, log=lambda s: None)
        T = np.eye(4)
        for k in range(50):
            for j in range(10):
                loc.on_imu(100.0 + 0.1 * k + 0.01 * j, sim.imu_acc(T))
            loc.on_odometry(100.0 + 0.1 * k, T)
        for k in range(50, 80):                    # 3 s of queued odometry
            loc.on_odometry(100.0 + 0.1 * k, T)
        for i in range(500, 800):                  # and the IMU of those 3 s
            loc.on_imu(100.0 + 0.01 * i, sim.imu_acc(T))
        loc.on_odometry(108.0, T)
        loc.step(110.0)                            # 2 s without a message: late, not lost
        self.assertEqual(restarts, [])
        self.assertTrue(loc.segment_active)
        loc.step(112.5)                            # 4.5 s: FAST-LIO is hung
        self.assertEqual(len(restarts), 1)


if __name__ == "__main__":
    unittest.main()
