"""umh_map_builder tests (stdlib unittest, Python 3.8; needs numpy, scipy, gtsam, kiss-icp, matplotlib).

  python -m unittest discover -s umh_map_builder/test            fast unit tests (~1 min)
  UMH_SLOW_TESTS=1 python -m unittest discover -s umh_map_builder/test   + end-to-end synthetic multi-session test
Run with TMPDIR on a local disk (the tests fsync many small files)."""
import os
import shutil
import sys
import tempfile
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "map_session_logger", "src"))
sys.path.insert(0, HERE)

from map_session_logger.geometry import inv, rot_angle, rot_z, so3_exp, transform  # noqa: E402
from umh_map_builder import mapgen  # noqa: E402
from umh_map_builder.alignment import ate, umeyama, weighted_rigid_2d  # noqa: E402
from umh_map_builder.geodesy import EnuFrame, ecef_to_geodetic, geodetic_to_ecef  # noqa: E402
from umh_map_builder.graph import PoseGraph, key  # noqa: E402
from umh_map_builder.registration import Target, bev_search, evaluate, icp  # noqa: E402
from umh_map_builder.scancontext import ScanContext  # noqa: E402
import sim_world as W  # noqa: E402


def sim_scan(T_world_sensor, boxes, dirs=None):
    dirs = W.beam_dirs(64, 720) if dirs is None else dirs
    o = T_world_sensor[:3, 3]
    dw = dirs @ T_world_sensor[:3, :3].T
    r = W.ray_cast(o, dw, boxes)
    ok = np.isfinite(r)
    return dirs[ok] * r[ok][:, None]


def pose(x, y, yaw, z=W.SENSOR_H):
    T = np.eye(4)
    T[:3, :3] = rot_z(yaw)
    T[:3, 3] = [x, y, z]
    return T


class GeodesyTest(unittest.TestCase):
    def test_roundtrip(self):
        lat, lon, h = 38.2765, -0.6887, 140.0
        e = geodetic_to_ecef(lat, lon, h)
        la, lo, hh = ecef_to_geodetic(e)
        self.assertAlmostEqual(float(la), lat, places=9)
        self.assertAlmostEqual(float(lo), lon, places=9)
        self.assertAlmostEqual(float(hh), h, places=4)
        f = EnuFrame(lat, lon, h)
        p = f.to_enu(lat + 1e-4, lon, h)  # ~11.1 m north
        self.assertAlmostEqual(float(p[1]), 11.1, delta=0.05)
        self.assertLess(abs(float(p[0])), 1e-3)
        back = f.to_geodetic(np.array([[100.0, -50.0, 3.0]]))
        self.assertTrue(np.allclose(f.to_enu(*back), [[100.0, -50.0, 3.0]], atol=1e-4))


class AlignmentTest(unittest.TestCase):
    def test_rigid(self):
        rng = np.random.default_rng(0)
        P = rng.normal(size=(50, 3)) * 20
        T = np.eye(4)
        T[:3, :3] = so3_exp(np.array([0.01, -0.02, 0.7]))
        T[:3, 3] = [5, -3, 1]
        Q = transform(T, P)
        self.assertTrue(np.allclose(umeyama(P, Q), T, atol=1e-9))
        yaw, t = weighted_rigid_2d(P[:, :2], Q[:, :2] @ np.eye(2), np.ones(50))
        self.assertLess(ate(P, Q)["rmse_m"], 1e-9)


class ScanContextTest(unittest.TestCase):
    def test_yaw_recovery(self):
        boxes = W.make_world(0)
        sc = ScanContext()
        Ta, Tb = pose(30.0, 0.2, 0.0), pose(30.5, -0.2, np.radians(150))
        a, b = sim_scan(Ta, boxes), sim_scan(Tb, boxes)
        da, db = sc.describe(a), sc.describe(b)
        dist, shift = sc.distance(da, db)
        yaw = sc.yaw_from_shift(shift)
        true = np.arctan2(*(inv(Tb) @ Ta)[[1, 0], 0])  # p_b = R p_a
        err = abs((yaw - true + np.pi) % (2 * np.pi) - np.pi)
        self.assertLess(np.degrees(err), 7.0)
        self.assertLess(dist, 0.3)
        far = sc.describe(sim_scan(pose(100.0, 30.0, 0.0), W.make_world(3, other_place=True)))
        self.assertGreater(sc.distance(da, far)[0], dist)


class RegistrationTest(unittest.TestCase):
    def test_bev_and_icp(self):
        boxes = W.make_world(0)
        Ta = pose(40.0, 0.0, 0.0)
        tgt_pts = np.concatenate([sim_scan(pose(x, 0.0, 0.0), boxes) + [x - 40.0, 0, 0] for x in (34.0, 40.0, 46.0)])
        Tb = pose(42.5, 1.2, np.radians(-4))
        src = sim_scan(Tb, boxes)
        true = inv(Ta) @ Tb  # pose of b in a's frame
        tgt = Target(tgt_pts)
        z = np.array([0.0, 0.0, 0.0])
        yaw, txy, score, ratio = bev_search(src, tgt_pts, 0.0, 8.0, 1.0, 8.0)
        self.assertLess(abs(np.degrees(yaw) - (-4)), 1.5)
        self.assertLess(np.linalg.norm(txy - true[:2, 3]), 1.0)
        T0 = np.eye(4)
        T0[:3, :3] = rot_z(yaw)
        T0[:2, 3] = txy
        T = icp(src, tgt, T0)
        D = inv(true) @ T
        self.assertLess(np.linalg.norm(D[:3, 3]), 0.1)
        self.assertLess(np.degrees(rot_angle(D[:3, :3])), 0.3)
        ev = evaluate(src, tgt, T)
        self.assertGreater(ev["overlap_struct"], 0.5)
        self.assertGreater(ev["inlier_struct"], 0.8)
        del z


class GraphTest(unittest.TestCase):
    def test_chain_gnss_loop(self):
        pg = PoseGraph()
        lever = np.array([0.5, 0.0, -0.3])
        truth = [pose(float(k), 0.0, 0.0, 0.0) for k in range(10)]
        for k in range(10):
            Tk = truth[k].copy()
            Tk[:3, 3] += [0.3 * k / 10, 0.2, 0.0]  # drifted initial guess
            pg.insert(key(0, k), Tk)
            if k:
                pg.add_odometry(key(0, k - 1), key(0, k), inv(truth[k - 1]) @ truth[k], [0.001] * 3 + [0.01] * 3)
            pg.add_gnss(key(0, k), lever, transform(truth[k], lever[None])[0], [0.5, 0.5, 1.0])
            pg.add_attitude(key(0, k), np.array([0.0, 0.0, 1.0]), 0.02)
        pg.add_loop(key(0, 0), key(0, 9), inv(truth[0]) @ truth[9], [0.001] * 3 + [0.01] * 3)
        pg.optimize()
        for k in range(10):
            self.assertLess(np.linalg.norm(pg.pose(key(0, k))[:3, 3] - truth[k][:3, 3]), 0.05)
        res = pg.loop_residuals()
        self.assertEqual(len(res), 1)
        self.assertLess(res[0][1], 0.01)


class MapgenTest(unittest.TestCase):
    def test_pcd_roundtrip(self):
        d = tempfile.mkdtemp()
        try:
            p = os.path.join(d, "t.pcd")
            x = np.arange(5, dtype=np.float32)
            mapgen.write_pcd(p, [("x", x), ("y", x), ("z", x), ("count", np.arange(5, dtype=np.uint16)),
                                 ("sessions", np.ones(5, np.uint8))])
            r = mapgen.read_pcd(p)
            self.assertTrue(np.array_equal(r["x"], x))
            self.assertTrue(np.array_equal(r["count"], np.arange(5)))
        finally:
            shutil.rmtree(d)

    def test_dynamic_rule(self):
        p = mapgen.merged({})
        hit = np.array([[10, 0], [10, 0], [0, 1], [5, 5]], np.uint16)
        free = np.array([[0, 6], [0, 2], [4, 0], [1, 1]], np.uint16)
        m = mapgen.dynamic_mask(hit, free, p)
        # car seen in session 0 only, seen through 6 times in session 1 -> dynamic; 2 free -> kept; person -> dynamic
        self.assertEqual(m.tolist(), [True, False, True, False])

    def test_recent_days_win(self):
        p = mapgen.merged({})
        days = np.array([1, 5, 5, 9])
        seen, through, nothing = (9, 0), (0, 9), (0, 0)
        cases = [
            ([through, seen, seen, seen], False),          # new fence, seen on the last two days: stays
            ([through, seen, seen, through], True),        # it left: removed
            ([through, through, through, seen], True),     # only the last day: not confirmed yet
            ([through, seen, seen, nothing], True),        # two sessions of one day count once
            ([through, seen, through, seen], True),        # moved during day 5: that day does not confirm
            ([seen, through, nothing, seen], True),        # came back once
            ([seen, seen, nothing, (1, 0)], False),        # nobody saw through it
            ([seen, seen, seen, through], True),           # an old object that left
        ]
        hit = np.array([[v[0] for v in c] for c, _ in cases], np.uint16)
        free = np.array([[v[1] for v in c] for c, _ in cases], np.uint16)
        self.assertEqual(mapgen.dynamic_mask(hit, free, p, days).tolist(), [d for _, d in cases])
        # off, or without days: any session that saw through a voxel removes it
        old = mapgen.dynamic_mask(hit, free, p)
        self.assertEqual(old.tolist(), [True, True, True, True, True, True, False, True])
        self.assertTrue(np.array_equal(mapgen.dynamic_mask(hit, free, mapgen.merged({"confirm_days": 0}), days), old))

    def test_new_fence_enters_the_map(self):
        """A fence put up after the first run: in the tiles once two later days saw it, not with two runs of one day."""
        from umh_map_builder.sessions import SessionData
        tmp = tempfile.mkdtemp()
        try:
            boxes = W.make_world(0)
            fence = [(np.array([30.0, -4.2, 0.0]), np.array([36.0, -4.0, 1.5]))]
            T = W.gt_trajectory(1, seed=1, laps=0.2)

            def fence_voxels(t0s):
                S, P = [], []
                for i, t0 in enumerate(t0s):
                    path, gt, st = W.write_session(tmp, "f%d_%d" % (len(os.listdir(tmp)), i), T, boxes, t0, seed=i,
                                                   dynamic=fence if i else ())
                    S.append(SessionData(path))
                    P.append(gt[np.searchsorted(st, S[-1].stamps - 1e-6)])
                out = tempfile.mkdtemp(dir=tmp)
                _, stats, static, _ = mapgen.build_tiles(S, P, out, log=lambda *a: None)
                x, y, z = static[:, 0], static[:, 1], static[:, 2]
                return int(((x > 30) & (x < 36) & (np.abs(y + 4.1) < 0.3) & (z > 0.3) & (z < 1.6)).sum()), stats

            day, t = 86400.0, 1.8e9
            n, stats = fence_voxels([t, t + 4 * day, t + 8 * day])
            self.assertGreater(n, 60)
            self.assertGreater(stats["voxels_new_confirmed"], 60)
            n_same, _ = fence_voxels([t, t + 4 * day, t + 4 * day + 3600])
            self.assertLess(n_same, 0.1 * n)
        finally:
            shutil.rmtree(tmp)


class NarrowFovLoopTest(unittest.TestCase):
    """A loop between a full-FOV session and a narrow-FOV one (36 x 22 deg forward wedge, like the multispectral
    captures) is verified with the wedge as the source (loops.verify swaps the roles)."""

    @classmethod
    def setUpClass(cls):
        import yaml
        from umh_map_builder.sessions import SessionData
        cls.tmp = tempfile.mkdtemp()
        boxes = W.make_world(0)
        T = W.gt_trajectory(1, seed=1, laps=0.4)
        el = np.radians(np.linspace(-11, 11, 64))
        az = np.radians(np.linspace(-18, 18, 79))
        E, A = np.meshgrid(el, az, indexing="ij")
        wedge = np.stack([np.cos(E) * np.cos(A), np.cos(E) * np.sin(A), np.sin(E)], -1).reshape(-1, 3)
        pa, cls.gta, sta = W.write_session(cls.tmp, "dense", T, boxes, 1.8e9, seed=1, dirs=W.beam_dirs(16, 360))
        pb, cls.gtb, stb = W.write_session(cls.tmp, "wedge", T, boxes, 1.9e9, seed=2, dirs=wedge)
        with open(os.path.join(pb, "session.yaml")) as f:
            m = yaml.safe_load(f)
        m["sensor"] = {"lidar_fov_deg": [36.0, 22.0]}
        with open(os.path.join(pb, "session.yaml"), "w") as f:
            yaml.safe_dump(m, f, sort_keys=False)
        cls.sessions = [SessionData(pa), SessionData(pb)]
        cls.est = [cls.gta[np.searchsorted(sta, cls.sessions[0].stamps - 1e-6)],
                   cls.gtb[np.searchsorted(stb, cls.sessions[1].stamps - 1e-6)]]

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp)

    def test_narrow_flag(self):
        from umh_map_builder.sessions import narrow_fov
        self.assertEqual([s.narrow_fov for s in self.sessions], [False, True])
        self.assertFalse(narrow_fov({"sensor": {"lidar_fov_deg": [360.0, 45.0]}}))
        self.assertFalse(narrow_fov({}))
        self.assertFalse(narrow_fov({"sensor": {"lidar_fov_deg": None}}))

    def test_wedge_is_the_source(self):
        from umh_map_builder import loops as L
        A, B = self.sessions
        i = int(np.searchsorted(A.path_m, 95.0))         # before the first corner (a straight street is degenerate)
        j = int(np.argmin(np.linalg.norm(self.est[1][:, :2, 3] - self.est[0][i, :2, 3], axis=1)))
        p = L.merged({})
        loop, ev = L.verify(L.Candidate(0, i, 1, j, "proximity", np.nan, np.nan), self.sessions, self.est, p,
                            L.TargetCache(self.sessions, p))
        self.assertTrue(ev.get("roles_swapped"))
        self.assertIsNotNone(loop, ev.get("reject"))
        self.assertEqual((loop.sa, loop.i, loop.sb, loop.j), (1, j, 0, i))
        truth = inv(self.est[0][i]) @ self.est[1][j]          # wedge keyframe j in the dense keyframe i's frame
        D = inv(truth) @ loop.T_ji
        self.assertLess(np.linalg.norm(D[:3, 3]), 0.1)
        self.assertLess(np.degrees(rot_angle(D[:3, :3])), 0.5)
        # a candidate that already has the wedge as the source keeps its order
        loop2, ev2 = L.verify(L.Candidate(1, j, 0, i, "proximity", np.nan, np.nan), self.sessions, self.est, p,
                              L.TargetCache(self.sessions, p))
        self.assertNotIn("roles_swapped", ev2)


@unittest.skipUnless(os.environ.get("UMH_SLOW_TESTS"), "set UMH_SLOW_TESTS=1 for the end-to-end synthetic test")
class EndToEndTest(unittest.TestCase):
    """Two simulated runs around a block in opposite directions (drifting odometry, biased GNSS, a person and a car
    in the first run only): build, check inter-session consistency, ground truth and dynamic removal; then an
    incremental add of a run recorded elsewhere must be rejected."""

    def test_build_and_add(self):
        from umh_map_builder import pipeline
        tmp = tempfile.mkdtemp()
        try:
            boxes = W.make_world(0)
            person = [(np.array([40.0, -2.5, 0]), np.array([40.6, -1.9, 1.8]))]
            ok = {"scale": 1.002}
            pa, gta, sta = W.write_session(tmp, "simA", W.gt_trajectory(1, seed=1, laps=0.6), boxes, 1.8e9, seed=1,
                                           dynamic=person, odom_kw=ok)
            pb, gtb, stb = W.write_session(tmp, "simB", W.gt_trajectory(-1, seed=2, laps=0.6), boxes, 1.8e9 + 3600, seed=2,
                                           gnss_kw={"bias_offset": (2.0, -1.5)}, odom_kw=ok)
            root = os.path.join(tmp, "maps")
            quiet = lambda *a: None  # noqa: E731
            vdir, rep = pipeline.run([pa, pb], root, log=quiet)
            self.assertTrue(os.path.exists(os.path.join(vdir, "tiles", "index.yaml")))
            self.assertTrue(os.path.exists(os.path.join(vdir, "top_view.png")))
            self.assertGreater(rep["loops"]["inter"], 20)
            ov = rep["overlap"]["simA__simB"]["final"]["all"]["residual_correction_t_m"]
            self.assertLess(ov["median"], 0.05)
            # relative accuracy vs ground truth (after removing the unobservable GNSS bias)
            from map_session_logger.session_format import Session
            from umh_map_builder.geodesy import EnuFrame
            import yaml
            with open(os.path.join(vdir, "georef.yaml")) as f:
                geo = yaml.safe_load(f)
            E1, E2 = EnuFrame(*W.ORIGIN), EnuFrame.from_dict(geo["enu_origin"])
            Pe, Pg = [], []
            for name, gt, st in (("simA", gta, sta), ("simB", gtb, stb)):
                P = np.load(os.path.join(vdir, "graph", "poses_%s.npy" % name))
                s = Session(os.path.join(tmp, name))
                Pe.append(E1.to_enu(*E2.to_geodetic(P[:, :3, 3])))
                Pg.append(gt[np.searchsorted(st, s.stamps - 1e-6)][:, :3, 3])
            self.assertLess(ate(np.concatenate(Pe), np.concatenate(Pg))["median_m"], 0.3)
            self.assertGreater(rep["map"]["voxels_dynamic"], 20)
            # the simulated accelerometer bias (0.25, 0.01) m/s^2 is recovered from the odometry
            self.assertLess(abs(rep["sessions"]["simA"]["accel_bias_mps2"][0] - 0.25), 0.05)
            # a run in another place with GNSS claiming the same place must not be merged
            pc, _, _ = W.write_session(tmp, "simC", W.gt_trajectory(1, seed=3, laps=0.3), W.make_world(7, other_place=True),
                                       1.8e9 + 7200, seed=3, odom_kw=ok)
            vdir2, acc = pipeline.run([pc], root, parent="v0001", log=quiet, skip_overlap_metrics=True)
            self.assertIsNone(vdir2)
            self.assertEqual(acc["status"], "rejected")
        finally:
            shutil.rmtree(tmp)


if __name__ == "__main__":
    unittest.main()
