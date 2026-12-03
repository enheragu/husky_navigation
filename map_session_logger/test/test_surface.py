"""Close-range surface stream, fine voxels in zones, covered detector (no ROS)."""
import os
import shutil
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

from map_session_logger import surface as SU  # noqa: E402
from map_session_logger.geometry import pose_matrix  # noqa: E402
from map_session_logger.keyframes import RangeImage, covered_fraction  # noqa: E402
from map_session_logger.recorder import SessionRecorder  # noqa: E402
from map_session_logger.session_format import Session, decode_points  # noqa: E402
from map_session_logger.zones import OdomToMap, ZoneSet, points_in_polygon, zone_test  # noqa: E402

H0 = 0.96   # sensor height


def synthetic_scan(origin_xy=(0.0, 0.0), rough=None, bright=None, refl=6.0, curve=None, W=1024, rng_seed=0):
    """Organised scan (sensor frame = world frame shifted by origin, level) of a flat ground at -H0: rows = beams
    from -22 to -6 deg. rough: (x0, x1, y0, y1) world box with +-1.5 cm random height; bright: box where the true
    reflectivity is x2. Reflectivity = true * exp(g(range)) - 1 (the sensor artefact)."""
    rs = np.random.default_rng(rng_seed)
    el = np.radians(np.linspace(-22.0, -6.0, 40))
    az = 2 * np.pi * np.arange(W) / W
    E, A = np.meshgrid(el, az, indexing="ij")
    D = np.stack([np.cos(E) * np.cos(A), np.cos(E) * np.sin(A), np.sin(E)], -1)
    r = H0 / -np.sin(E)
    P = D * r[..., None]
    wx, wy = P[..., 0] + origin_xy[0], P[..., 1] + origin_xy[1]
    true = np.full(r.shape, refl)
    if rough is not None:
        m = (wx >= rough[0]) & (wx < rough[1]) & (wy >= rough[2]) & (wy < rough[3])
        P[..., 2] = np.where(m, P[..., 2] + rs.uniform(-0.015, 0.015, r.shape), P[..., 2])
    if bright is not None:
        m = (wx >= bright[0]) & (wx < bright[1]) & (wy >= bright[2]) & (wy < bright[3])
        true = np.where(m, true * 2.0, true)
    rng = np.linalg.norm(P, axis=-1)
    curve = curve or SU.RangeCurve.default()
    meas = np.expm1(np.log1p(true) + curve(rng))
    return P, rng, meas, np.ones(r.shape, bool)


class ScanCellsTest(unittest.TestCase):
    def test_band_texture_reflectivity(self):
        P, rng, refl, valid = synthetic_scan(rough=(2.0, 4.0, 2.0, 4.0))
        c = SU.scan_cells(P, rng, refl, valid, 0.0)
        self.assertGreater(len(c["key"]), 500)
        self.assertTrue(np.all((c["r"] >= 2.5) & (c["r"] <= 6.0)))
        i, j = SU.unpack_cells(c["key"])
        x, y = (i + 0.5) * 0.2, (j + 0.5) * 0.2
        rough = (x > 2.2) & (x < 3.8) & (y > 2.2) & (y < 3.8) & np.isfinite(c["ez"])
        flat = (np.hypot(x, y) < 5.0) & ((x < 1.5) | (y < 1.5)) & np.isfinite(c["ez"])
        self.assertGreater(rough.sum(), 10)
        self.assertGreater(np.median(c["ez"][rough]), 0.003)
        self.assertLess(np.median(c["ez"][flat]), 0.0005)
        # normalised by the same curve -> the true reflectivity
        ln = SU.RangeCurve.default().normalise_log(c["r"], c["lrefl"])
        self.assertAlmostEqual(float(np.median(np.expm1(ln))), 6.0, delta=0.3)

    def test_points_above_ground_band_are_not_ground(self):
        P, rng, refl, valid = synthetic_scan()
        # a 0.4 m high box face in one cell column: those points must not enter the ground band
        m = (P[..., 0] > 3.0) & (P[..., 0] < 3.2) & (P[..., 1] > -0.1) & (P[..., 1] < 0.1)
        P2 = P.copy()
        P2[..., 2] = np.where(m & (np.arange(P.shape[0])[:, None] % 2 == 0), P[..., 2] + 0.4, P[..., 2])
        c = SU.scan_cells(P2, np.linalg.norm(P2, axis=-1), refl, valid, 0.0)
        self.assertTrue(np.all(c["z"] < -H0 + 0.15))

    def test_deskew_columns_matches_points(self):
        from map_session_logger.geometry import Trajectory, deskew_points
        rs = np.random.default_rng(2)
        st = np.linspace(0.0, 0.2, 21)
        T = pose_matrix(np.c_[st * 1.0, st * 0.3, np.zeros(21)],
                        np.c_[np.zeros(21), np.zeros(21), np.sin(st * 0.5), np.cos(st * 0.5)])
        traj = Trajectory(st, T)
        xyz = rs.uniform(-5, 5, (4, 50, 3))
        t_col = np.linspace(0.0, 0.1, 50)
        A, ok = SU.deskew_columns(xyz, t_col, traj, 0.1)
        B, ok2 = deskew_points(xyz.reshape(-1, 3), np.tile(t_col, 4), traj, 0.1)
        self.assertTrue(ok and ok2)
        self.assertLess(np.max(np.abs(A.reshape(-1, 3) - B)), 1e-9)

    def test_ground_rows(self):
        rows = SU.ground_rows([-22, -15, -10, -5, 0, 10], sensor_height_m=0.96, r_max_m=6.0, margin_deg=0.0)
        self.assertEqual(list(rows), [0, 1, 2])


class CurveTest(unittest.TestCase):
    def test_fit_recovers_curve(self):
        rs = np.random.default_rng(1)
        true = SU.RangeCurve([2.75, 3.25, 3.75, 4.25, 4.75, 5.25, 5.75], [0.8, 0.7, 0.5, 0.3, 0.1, 0.0, -0.1])
        n = 20000
        cell = rs.integers(0, 400, n)
        a = rs.normal(1.8, 0.3, 400)
        r = rs.uniform(2.5, 6.0, n)
        y = a[cell] + true(r) + rs.normal(0, 0.2, n)
        fit, info = SU.RangeCurve.fit(r, y, cell)
        self.assertIsNotNone(fit)
        self.assertLess(np.max(np.abs(fit.g - true.g)), 0.05)
        self.assertIsNone(SU.RangeCurve.fit(r[:50], y[:50], cell[:50])[0])

    def test_medians_by_group(self):
        rs = np.random.default_rng(4)
        inv = rs.integers(0, 50, 2000)
        v = rs.normal(0, 1, 2000)
        v[rs.random(2000) < 0.1] = np.nan
        med, cnt = SU._medians_by_group(inv, 52, v)
        for g in range(52):
            x = v[(inv == g) & np.isfinite(v)]
            self.assertEqual(cnt[g], len(x))
            if len(x):
                self.assertAlmostEqual(med[g], float(np.median(x)), places=9)
            else:
                self.assertTrue(np.isnan(med[g]))

    def test_group_median_weighted(self):
        k = np.array([1, 1, 1, 2, 2])
        v = np.array([3.0, 1.0, 2.0, 5.0, 7.0])
        uq, med, cnt = SU._group_median(k, v)
        self.assertEqual(list(uq), [1, 2])
        self.assertEqual(list(med), [2.0, 6.0])
        _, wm, _ = SU._group_median(k, v, weights=np.array([1, 1, 10, 1, 3.0]))
        self.assertEqual(list(wm), [2.0, 7.0])


class AccumulatorTest(unittest.TestCase):
    def test_emit_and_codec(self):
        acc = SU.SurfaceAccumulator()
        for k in range(12):
            ox = 0.3 * k
            P, rng, refl, valid = synthetic_scan((ox, 0.0), bright=(4.0, 8.0, 2.0, 5.0), rng_seed=k)
            P = P.copy()
            P[..., 0] += ox
            acc.add(SU.scan_cells(P, rng, refl, valid, 0.0), path_m=ox, t=float(k))
            acc.add_pose((ox, 0.0))
        self.assertIsNone(acc.emit(3.3))          # everything seen within the last 4 m
        out = acc.emit(20.0)
        self.assertIsNotNone(out)
        self.assertEqual(len(acc), 0)
        bright = (out["x"] > 4.4) & (out["x"] < 7.6) & (out["y"] > 2.4) & (out["y"] < 4.6) & (out["n"] >= 4)
        dark = (out["y"] < -2.4) & (out["n"] >= 4)
        self.assertAlmostEqual(float(np.median(out["refl"][bright])), 12.0, delta=1.0)
        self.assertAlmostEqual(float(np.median(out["refl"][dark])), 6.0, delta=0.5)
        self.assertTrue(out["footprint"].any())
        self.assertGreater(len(out["cal_idx"]), 0)
        self.assertTrue(np.all(np.abs(out["y"][out["cal_idx"]]) <= 0.35))
        T = pose_matrix(np.array([1.0, 2.0, 0.5]), np.array([0, 0, np.sin(0.3), np.cos(0.3)]))
        enc = SU.encode_cells(out, np.linalg.inv(T))
        dec = SU.decode_cells(enc)
        back = dec["xyz"] @ T[:3, :3].T + T[:3, 3]
        self.assertLess(np.max(np.abs(back[:, 0] - out["x"])), 0.01)
        self.assertLess(np.max(np.abs(dec["refl"] - np.minimum(out["refl"], 25.4))), 0.051)
        self.assertEqual(len(dec["cal_idx"]), len(out["cal_idx"]))
        self.assertTrue(np.allclose(dec["cal_r"], out["cal_r"], atol=0.011))

    def test_forget(self):
        acc = SU.SurfaceAccumulator()
        P, rng, refl, valid = synthetic_scan()
        acc.add(SU.scan_cells(P, rng, refl, valid, 0.0))
        acc.forget(lambda x, y: x > 0)
        red = acc.reduce()
        self.assertTrue(np.all(red["x"] > -0.2))


def imu_feed(rec, t0, t1):
    for t in np.arange(t0, t1, 0.01):
        rec.add_imu(t, [0.0, 0.0, 9.81])


class RecorderTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def run_drive(self, cfg, zone=None, steps=60, z0=0.0):
        meta = {"robot": "test", "extrinsics": {"T_base_scan": [0, 0, 0.83, 0, 0, 0, 1]}}
        rec = SessionRecorder(self.tmp, meta, cfg, name="s1", zone_test=zone)
        imu_feed(rec, 0.0, 0.2 * steps + 1)
        for k in range(steps):
            t = 0.2 * k + 0.1
            x = 0.2 * k
            T = pose_matrix(np.array([x, 0.0, z0]), np.array([0, 0, 0, 1.0]))
            rec.add_odom(t, T)
            P, rng, refl, valid = synthetic_scan((x, 0.0), rough=(4.0, 6.0, 1.5, 3.5), rng_seed=k)
            if rec.wants_surface(t, T, is_keyframe=False):
                rec.add_surface_scan(t, T, P, rng, refl, valid)
            pts = P[valid]
            if rec.wants_keyframe(t, T):
                rec.add_scan(t, T, pts, {"intensity": np.ones(len(pts)), "reflectivity": np.ones(len(pts))})
        return rec.close()

    def test_surface_stream_roundtrip(self):
        path = self.run_drive({"surface": {"enable": True, "every_n_scans": 1}}, z0=5.0)
        s = Session(path)
        self.assertTrue(s.has_aux("surface"))
        recs = s.aux_records("surface")
        self.assertGreater(len(recs), 1)
        self.assertIn("surface", s.meta)
        self.assertGreater(s.meta["stats"]["surface"]["cells"], 100)
        kf_index = {int(k): i for i, k in enumerate(s.kf["kf_id"])}
        X, R, Tx = [], [], []
        for kf, _, arr in recs:
            d = SU.decode_cells(arr)
            T = s.poses[kf_index[kf]]
            X.append(d["xyz"] @ T[:3, :3].T + T[:3, 3])
            R.append(d["refl"])
            Tx.append(d["tex"])
        X, R, Tx = np.concatenate(X), np.concatenate(R), np.concatenate(Tx)
        self.assertLess(np.max(np.abs(X[:, 2] - (5.0 - H0))), 0.1)        # odometry-frame z of the ground
        self.assertEqual(s.meta["surface"]["cell_z"], "odom")
        self.assertAlmostEqual(float(np.median(R)), 6.0, delta=0.4)
        rough = (X[:, 0] > 4.3) & (X[:, 0] < 5.7) & (X[:, 1] > 1.8) & (X[:, 1] < 3.2) & np.isfinite(Tx)
        self.assertGreater(rough.sum(), 5)
        self.assertGreater(np.median(Tx[rough]), 0.003)
        # old readers: keyframe attributes untouched
        d = s.load(0)
        self.assertIsNone(d["fine_xyz"])
        self.assertEqual(sorted(k for k in d if k not in ("xyz", "rimg", "fine_xyz")), ["intensity", "reflectivity"])

    def test_disabled_by_default(self):
        path = self.run_drive({}, steps=10)
        s = Session(path)
        self.assertFalse(s.has_aux("surface"))
        self.assertNotIn("surface", s.meta)
        self.assertEqual(s.aux_records("surface"), [])

    def test_fine_voxels_in_zone(self):
        path = self.run_drive({"fine": {"enable": True, "voxel_m": 0.1}}, zone=lambda t, T: T[0, 3] < 4.0, steps=40)
        s = Session(path)
        n_fine = [len(s.load(i)["fine_xyz"]) if s.load(i)["fine_xyz"] is not None else 0 for i in range(len(s))]
        inside = s.poses[:, 0, 3] < 4.0
        self.assertTrue(all(n > 0 for n, z in zip(n_fine, inside) if z) or sum(n_fine) > 0)
        self.assertTrue(all(n == 0 for n, z in zip(n_fine, inside) if not z))
        self.assertGreater(s.meta["stats"]["fine"]["points"], 1000)
        self.assertEqual(s.meta["scan"]["fine"]["voxel_m"], 0.1)
        xyz, attrs = decode_points({"xyz": np.zeros((3, 4), np.int16), "fine_xyz": np.zeros((3, 9), np.int16),
                                    "reflectivity": np.zeros(4, np.uint8)}, 0.01)
        self.assertEqual(list(attrs), ["reflectivity"])


class CoveredTest(unittest.TestCase):
    def image(self, scene):
        ri = RangeImage()
        D = ri.directions()
        r = np.full(D.shape[:2], np.inf)
        if "ceiling" in scene:     # plane z = +2.0 above the sensor
            with np.errstate(divide="ignore"):
                rc = np.where(D[..., 2] > 0.01, 2.0 / D[..., 2], np.inf)
            r = np.minimum(r, rc)
        if "walls" in scene:       # y = +-1.5
            with np.errstate(divide="ignore"):
                rw = np.where(np.abs(D[..., 1]) > 1e-3, 1.5 / np.abs(D[..., 1]), np.inf)
            r = np.minimum(r, rw)
        if "canopy" in scene:
            rs = np.random.default_rng(3)
            with np.errstate(divide="ignore"):
                hh = rs.uniform(1.5, 6.0, r.shape)
                rc = np.where(D[..., 2] > 0.05, hh / D[..., 2], np.inf)
            rc[rs.random(r.shape) < 0.5] = np.inf
            r = np.minimum(r, rc)
        with np.errstate(divide="ignore"):
            rg = np.where(D[..., 2] < -0.01, 0.96 / -D[..., 2], np.inf)
        r = np.minimum(r, rg)
        P = D[np.isfinite(r)] * r[np.isfinite(r)][:, None]
        return ri.encode(P), ri

    def test_scenes(self):
        for scene, lo, hi in ((("ceiling", "walls"), 0.8, 1.0), (("ceiling",), 0.9, 1.0), ((), 0.0, 0.0),
                              (("canopy",), 0.0, 0.3)):
            code, ri = self.image(scene)
            f = covered_fraction(code, ri)
            self.assertTrue(lo <= f <= hi, "%s: %s" % (scene, f))


class ZonesTest(unittest.TestCase):
    def test_polygon_circle(self):
        sq = [[0, 0], [2, 0], [2, 2], [0, 2]]
        self.assertEqual(list(points_in_polygon([[1, 1], [3, 1], [-0.1, 1]], sq)), [True, False, False])
        zs = ZoneSet([sq], [(10, 10, 1.5)])
        self.assertEqual(list(zs.contains([[1, 1], [10.5, 11], [5, 5]])), [True, True, False])

    def test_load_and_odom_alignment(self):
        tmp = tempfile.mkdtemp()
        try:
            p = os.path.join(tmp, "zones.yaml")
            with open(p, "w") as f:
                f.write("frame: map\nzones:\n- {name: lab, kind: covered, polygon: [[9, -1], [11, -1], [11, 1], [9, 1]]}\n"
                        "- {name: door, kind: puerta, center: [0, 20], radius_m: 3}\n")
            zs = ZoneSet.load(p)
            self.assertEqual(len(zs), 2)
            # odometry frame = map shifted by -10 m in x
            from map_session_logger.geometry import Trajectory
            st = np.arange(0, 10, 1.0)
            To = pose_matrix(np.c_[st, np.zeros(10), np.zeros(10)], np.tile([0, 0, 0, 1.0], (10, 1)))
            tum = os.path.join(tmp, "map.tum")
            np.savetxt(tum, np.c_[st, st + 10.0, np.zeros(10), np.zeros(10), np.tile([0, 0, 0, 1.0], (10, 1))])
            test = zone_test(zs, OdomToMap(tum, Trajectory(st, To)))
            self.assertTrue(test(0.5, To[0]))
            self.assertFalse(test(5.0, To[5]))
        finally:
            shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
