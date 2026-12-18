"""Absolute anchoring and GNSS biases: UTM, Georef (map-frame vs absolute lat/lon), the GNSS bias factor, RTK
segmentation, the DTM vertical prior, the building and orthophoto fits and their acceptance rules, the open-sky test,
annotations following a new version. stdlib unittest, Python 3.8 (numpy, scipy, gtsam, Pillow, PyYAML).

  python -m unittest discover -s umh_map_builder/test -p 'test_anchoring.py'
"""
import json
import math
import os
import shutil
import sys
import tempfile
import unittest

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "map_session_logger", "src"))

from umh_map_builder import anchoring as AN  # noqa: E402
from umh_map_builder import annotations as A  # noqa: E402
from umh_map_builder.geodesy import EnuFrame, Georef, MapUtm, ll_to_utm, utm_to_ll  # noqa: E402
from umh_map_builder.sessions import rtk_segments  # noqa: E402

ORIGIN = (38.27674, -0.69018, 143.0)


def write_reference(d, enu, ortho=None, dtm_h=None, N=50.0):
    """Synthetic reference folder around the origin: ortho (uint8 image painted by ortho(E, N) -> 0..255) and a flat
    DTM at orthometric height dtm_h."""
    from PIL import Image
    mu = MapUtm(enu)
    E0, N0 = mu.map_to_utm(0.0, 0.0)
    e_min, n_max, px, W, H = float(np.floor(E0 - 200)), float(np.floor(N0 + 200)), 0.2, 2000, 2000
    meta = {"format": AN.REFERENCE_FORMAT, "utm_zone": 30}
    if ortho is not None:
        cols, rows = np.meshgrid(np.arange(W), np.arange(H))
        img = ortho(e_min + (cols + 0.5) * px, n_max - (rows + 0.5) * px).astype(np.uint8)
        os.makedirs(os.path.join(d, "ortho"), exist_ok=True)
        Image.fromarray(img).save(os.path.join(d, "ortho", "t.png"))
        meta["ortho"] = {"source": "synthetic", "flight_date": "2024-06", "pixel_m": px,
                         "tiles": [{"file": "ortho/t.png", "e_min": e_min, "n_max": n_max}]}
    if dtm_h is not None:
        os.makedirs(os.path.join(d, "dtm"), exist_ok=True)
        np.savez(os.path.join(d, "dtm", "d.npz"), dtm=np.full((400, 400), dtm_h, np.float32),
                 grid=np.array([e_min, n_max - 400, 1.0, 400, 400], float))
        meta["dtm"] = {"source": "synthetic", "file": "dtm/d.npz", "geoid_undulation_m": N}
    with open(os.path.join(d, "reference.yaml"), "w") as f:
        yaml.safe_dump(meta, f)
    return AN.Reference(d), mu


def path_network():
    """Map-frame polylines of a small 'campus': straight paths in several directions and a curve."""
    t = np.linspace(0, 1, 400)
    lines = [np.c_[-120 + 240 * t, 0 * t + 10], np.c_[0 * t - 40, -120 + 240 * t], np.c_[-100 + 200 * t, -80 + 160 * t],
             np.c_[60 + 40 * np.cos(2 * np.pi * t), -50 + 40 * np.sin(2 * np.pi * t)], np.c_[70 + 0 * t, -10 + 110 * t]]
    return lines


class UtmGeorefTest(unittest.TestCase):
    def test_utm(self):
        E, N = ll_to_utm(np.array([45.0, 0.0]), np.array([-3.0, -3.0]))
        self.assertAlmostEqual(float(N[0]), 4982950.400, places=2)    # GRS80 meridian arc at 45 deg x 0.9996
        self.assertAlmostEqual(float(E[0]), 500000.0, places=6)
        lat, lon = utm_to_ll(*ll_to_utm(38.2767, -0.6902))
        self.assertAlmostEqual(float(lat), 38.2767, places=8)          # < 1 mm
        self.assertAlmostEqual(float(lon), -0.6902, places=8)
        mu = MapUtm(EnuFrame(*ORIGIN))
        self.assertLess(mu.max_residual_m, 0.01)
        x, y = mu.utm_to_map(*mu.map_to_utm(123.0, -45.0))
        self.assertAlmostEqual(float(x), 123.0, places=6)
        self.assertAlmostEqual(float(y), -45.0, places=6)

    def test_georef(self):
        geo = {"enu_origin": {"lat0_deg": ORIGIN[0], "lon0_deg": ORIGIN[1], "alt0_m": ORIGIN[2]}}
        g0 = Georef(geo)
        P = np.array([[100.0, -50.0, 1.0]])
        self.assertTrue(np.allclose(np.r_[g0.map_to_etrs89(P)], np.r_[g0.map_to_latlon(P)]))   # no T: identity
        T = np.eye(4)
        T[:3, 3] = [1.2, 2.5, 1.0]
        geo["T_etrs89_map"] = {"accepted": True, "matrix": T.tolist()}
        g = Georef(geo)
        lat, lon, h = g.map_to_etrs89(P)
        lat0, lon0, h0 = g.map_to_latlon(P)                     # legacy map-frame API unchanged
        e = g.enu.to_enu(lat, lon, h) - g.enu.to_enu(lat0, lon0, h0)
        self.assertTrue(np.allclose(e, [[1.2, 2.5, 1.0]], atol=1e-6))
        q = g.etrs89_to_map(lat, lon, h)
        self.assertTrue(np.allclose(q, P, atol=1e-6))
        geo["T_etrs89_map"]["accepted"] = False
        self.assertFalse(Georef(geo).anchored)


class GnssBiasTest(unittest.TestCase):
    def test_factor_jacobian(self):
        import gtsam
        from umh_map_builder.graph import _gnss_bias_error, bias_key, key
        lever, z = np.array([0.5, 0.1, -0.3]), np.array([3.0, 4.0, 5.0])
        v = gtsam.Values()
        T = gtsam.Pose3(gtsam.Rot3.Ypr(0.3, -0.1, 0.05), np.array([1.0, 2.0, 0.5]))
        v.insert(key(0, 0), T)
        v.insert(bias_key(0), np.array([0.2, -0.4, 28.0]))

        class F(object):
            def keys(self):
                return [key(0, 0), bias_key(0)]
        H = [np.zeros((3, 6)), np.zeros((3, 3))]
        e0 = _gnss_bias_error(lever, z, F(), v, H)
        eps = 1e-6
        for i in range(6):
            d = np.zeros(6)
            d[i] = eps
            v2 = gtsam.Values()
            v2.insert(key(0, 0), T.retract(d))
            v2.insert(bias_key(0), np.array([0.2, -0.4, 28.0]))
            self.assertTrue(np.allclose((_gnss_bias_error(lever, z, F(), v2, None) - e0) / eps, H[0][:, i], atol=1e-4))
        self.assertTrue(np.allclose(H[1], np.eye(3)))

    def test_bias_recovered(self):
        """A chain with GNSS offset by (3, -2, 28) m: the bias variable takes the offset, the trajectory stays where its
        bias prior (vertical) and the other run put it."""
        from umh_map_builder.graph import PoseGraph, bias_key, key
        from map_session_logger.geometry import inv
        truth = [np.eye(4) for _ in range(20)]
        for k in range(20):
            truth[k][:3, 3] = [float(k), 0.5 * math.sin(k / 3.0), 0.0]
        off = np.array([3.0, -2.0, 28.0])
        pg = PoseGraph()
        pg.insert_bias(bias_key(0), np.zeros(3))
        pg.add_bias_prior(bias_key(0), [0.0, 0.0, 28.0], [5.0, 5.0, 0.3])
        for k in range(20):
            pg.insert(key(0, k), truth[k])
            if k:
                pg.add_odometry(key(0, k - 1), key(0, k), inv(truth[k - 1]) @ truth[k], [0.001] * 3 + [0.01] * 3)
            pg.add_gnss(key(0, k), np.zeros(3), truth[k][:3, 3] + off, [0.02, 0.02, 0.05], bias=bias_key(0))
            pg.add_attitude(key(0, k), np.array([0.0, 0.0, 1.0]), 0.02)
        pg.optimize()
        b = pg.bias(bias_key(0))
        self.assertAlmostEqual(b[2], 28.0, delta=0.05)
        # horizontal: prior 0 +- 5 m vs nothing else: the trajectory follows its GNSS minus the (shrunk) bias
        P = pg.pose(key(0, 10))[:3, 3]
        self.assertTrue(np.allclose(P + b, truth[10][:3, 3] + off, atol=0.05))

    def test_rtk_segments(self):
        t = np.arange(100.0)
        A = np.c_[0.5 * t, np.zeros(100), np.zeros(100)]               # antenna in the odometry frame
        R = np.array([[0.0, -1.0], [1.0, 0.0]])                        # map frame rotated 90 deg
        E = np.c_[A[:, :2] @ R.T + [10.0, 5.0], np.zeros(100)] + np.random.default_rng(0).normal(0, 0.01, (100, 3))
        seg, jumps = rtk_segments(t, E, A)
        self.assertEqual(seg.max(), 0)
        E[60:] += [2.0, -1.0, 0.5]                                     # RTK jump
        seg, jumps = rtk_segments(t, E, A)
        self.assertEqual(seg.tolist(), [0] * 60 + [1] * 40)
        self.assertAlmostEqual(jumps[0]["jump_m"], math.hypot(2.0, 1.0), delta=0.1)
        t2 = t.copy()
        t2[30:] += 500.0                                               # gap > 120 s
        seg, _ = rtk_segments(t2, E, A)
        self.assertEqual(seg.max(), 2)


class ReferenceTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp)

    def test_vertical_prior(self):
        enu = EnuFrame(*ORIGIN)
        ref, mu = write_reference(self.tmp, enu, dtm_h=92.0, N=50.0)
        P = np.c_[np.linspace(-50, 50, 200), np.zeros(200), np.zeros(200)]
        lat, lon, _ = enu.to_geodetic(P)
        alt = 92.0 + 50.0 + 0.8 + 28.4 + np.random.default_rng(1).normal(0, 0.05, 200)
        pr = AN.gnss_vertical_prior(ref, np.arange(200.0) * 5, lat, lon, alt, 0.8)
        self.assertAlmostEqual(pr["mean"], 28.4, delta=0.05)
        self.assertGreaterEqual(pr["sigma"], 0.3)
        self.assertIsNone(AN.gnss_vertical_prior(None, np.arange(3.0), lat[:3], lon[:3], alt[:3], 0.8))
        # skewed errors (as the 2026 receiver): with the observations' sigma the prior is their weighted mean (what
        # the graph's factors average), not the median
        err = np.r_[np.full(120, -1.0), np.full(80, 2.0)]
        pr = AN.gnss_vertical_prior(ref, np.arange(200.0) * 5, lat, lon, 92.0 + 50.0 + 0.8 + err, 0.8,
                                    sigma_u=np.full(200, 20.0))
        self.assertAlmostEqual(pr["median"], -1.0, delta=0.01)
        self.assertAlmostEqual(pr["mean"], 0.2, delta=0.01)

    def test_open_sky(self):
        P = np.array([[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]])
        S = np.array([[0.5, 0.2, 4.0], [10.0, 3.0, 6.0], [10.2, 0.0, 1.0]])     # roof over p0; wall 3 m from p1
        self.assertEqual(AN.open_sky(P, S).tolist(), [False, True])

    def test_ortho_fit(self):
        """Paths painted bright in the 'ortho' at their true position = map + (2.0, -1.5): the fit recovers the shift,
        a session whose own estimate is elsewhere makes it fail the agreement rule."""
        enu = EnuFrame(*ORIGIN)
        lines = path_network()
        true_shift = np.array([2.0, -1.5])
        mu0 = MapUtm(enu)
        from scipy.spatial import cKDTree
        pts = np.concatenate([L for L in lines]) + true_shift
        E, N = mu0.map_to_utm(pts[:, 0], pts[:, 1])
        tree = cKDTree(np.c_[E, N])
        rng = np.random.default_rng(3)

        def ortho(Eg, Ng):
            d, _ = tree.query(np.c_[Eg.ravel(), Ng.ravel()], distance_upper_bound=5.0)
            v = np.where(d < 1.2, 190.0, 80.0).reshape(Eg.shape)
            return np.clip(v + rng.normal(0, 25, Eg.shape), 0, 255)
        ref, mu = write_reference(self.tmp, enu, ortho=ortho, dtm_h=92.0, N=50.0)

        def traj(L, z=0.132):
            T = np.tile(np.eye(4), (len(L), 1, 1))
            T[:, :2, 3] = L
            T[:, 2, 3] = 92.0 + 50.0 - ORIGIN[2] + z      # ground on the DTM: dz ~ 0
            return T
        trajs = [("a", traj(np.concatenate(lines[:3]))), ("b", traj(np.concatenate(lines[3:])))]
        out = AN.estimate_T(ref, enu, trajs, np.zeros((0, 3)), [(0, 1)], {"bootstrap": 6, "min_session_points": 200},
                            log=lambda *a: None)
        self.assertTrue(out["accepted"], out["reasons"])
        self.assertAlmostEqual(out["dx_m"], 2.0, delta=0.25)
        self.assertAlmostEqual(out["dy_m"], -1.5, delta=0.25)
        self.assertAlmostEqual(out["dz_m"], 0.0, delta=0.1)
        self.assertGreater(out["checks"]["peak_ratio"], 1.1)
        # session b recorded 4 m off (its map position wrong): rejected by the agreement rule; with force: accepted
        bad = [("a", trajs[0][1]), ("b", traj(np.concatenate(lines[3:]) + [4.0, 0.0]))]
        out2 = AN.estimate_T(ref, enu, bad, np.zeros((0, 3)), [(0, 1)], {"bootstrap": 4, "min_session_points": 200},
                             log=lambda *a: None)
        self.assertFalse(out2["accepted"])
        out3 = AN.estimate_T(ref, enu, bad, np.zeros((0, 3)), [(0, 1)], {"bootstrap": 4, "min_session_points": 200,
                                                                          "accept": "force"}, log=lambda *a: None)
        self.assertTrue(out3["accepted"] and out3["forced"])
        # unlinked sessions: separate components, b only reported
        out4 = AN.estimate_T(ref, enu, bad, np.zeros((0, 3)), [], {"bootstrap": 4, "min_session_points": 200},
                             log=lambda *a: None)
        comp = [c for c in out4["checks"]["components"] if not c["main"]]
        self.assertEqual(len(comp), 1)
        self.assertAlmostEqual(comp[0]["dx_m"] - out4["dx_m"], -4.0, delta=0.5)


    def test_building_fit(self):
        """Buildings whose aerial outlines lie at map + (-1.5, -1.0): the facades the robots saw recover the shift on both
        axes although every path runs east-west, trees do not count as facades, and a session whose surroundings are
        4 m off makes the estimate fail."""
        enu = EnuFrame(*ORIGIN)
        ref, mu = write_reference(self.tmp, enu, dtm_h=92.0, N=50.0)
        shift, boxes = np.array([-1.5, -1.0]), [(-90, 10, -50, 35), (-20, 10, 15, 40), (50, 10, 95, 30), (-70, -45, -30, -12),
                                                (10, -40, 60, -12)]
        res, E0, N0 = 0.5, *[float(np.floor(v)) - 200 for v in mu.map_to_utm(0.0, 0.0)]
        EE, NN = np.meshgrid(E0 + (np.arange(800) + 0.5) * res, N0 + (np.arange(800) + 0.5) * res)
        X, Y = mu.utm_to_map(EE, NN)
        m = np.zeros(X.shape, bool)
        for x0, y0, x1, y1 in boxes:
            m |= (X > x0 + shift[0]) & (X < x1 + shift[0]) & (Y > y0 + shift[1]) & (Y < y1 + shift[1])
        np.savez(os.path.join(self.tmp, "b.npz"), buildings=m, grid=np.array([E0, N0, res, 800, 800]))
        ref.meta["buildings"] = {"source": "synthetic", "flight_date": "2023-08", "file": "b.npz"}
        gz, rng, t = 92.0 + 50.0 - ORIGIN[2], np.random.default_rng(5), np.arange(0, 1, 0.004)

        def world(move=(0.0, 0.0), only=slice(None)):
            P = []
            for x0, y0, x1, y1 in boxes[only]:
                for a, b in (((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))):
                    q = np.array(a) + t[:, None] * (np.array(b, float) - a) + move
                    P += [np.c_[q, np.full(len(q), gz + h)] for h in np.arange(0.2, 6.0, 0.2)]
            P = np.concatenate(P)
            return P + rng.normal(0, 0.03, P.shape)
        trees = np.concatenate([rng.normal((x, 2.5, gz + 4.5), (1.2, 1.2, 1.0), (1500, 3)) for x in range(-90, 100, 20)])
        self.assertLess(len(AN.facades(trees, np.c_[np.arange(-90.0, 100.0), np.zeros(190), np.full(190, gz)])), 20)

        def traj(y):
            T = np.tile(np.eye(4), (400, 1, 1))
            T[:, 0, 3], T[:, 1, 3], T[:, 2, 3] = np.linspace(-110, 110, 400), y, gz + 0.132
            return T
        prm, quiet = {"bootstrap": 6, "facade_radius_m": 10.0}, lambda *a: None
        trajs = [("north", traj(4.0)), ("south", traj(-6.0))]
        out = AN.estimate_T(ref, enu, trajs, np.r_[world(), trees], [(0, 1)], prm, log=quiet)
        self.assertTrue(out["accepted"], out["reasons"])
        self.assertIn("facade", out["method"])
        self.assertAlmostEqual(out["dx_m"], -1.5, delta=0.35)
        self.assertAlmostEqual(out["dy_m"], -1.0, delta=0.35)
        self.assertAlmostEqual(out["dz_m"], 0.0, delta=0.1)
        bad = np.r_[world(only=slice(0, 3)), world(move=(4.0, 0.0), only=slice(3, 5))]
        out = AN.estimate_T(ref, enu, trajs, bad, [(0, 1)], prm, log=quiet)
        self.assertFalse(out["accepted"])
        self.assertTrue(any("disagree" in r for r in out["reasons"]), out["reasons"])
        out = AN.estimate_T(ref, enu, trajs, trees, [(0, 1)], prm, log=quiet)       # no facades, no orthophoto
        self.assertFalse(out["accepted"])


class FollowVersionTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp)

    def test_follow(self):
        geo = {"enu_origin": {"lat0_deg": ORIGIN[0], "lon0_deg": ORIGIN[1], "alt0_m": ORIGIN[2]}}
        t = np.arange(0, 100.0)
        enu = EnuFrame(*ORIGIN)

        def version(name, shift, sessions):
            vd = os.path.join(self.tmp, name)
            os.makedirs(os.path.join(vd, "trajectories"))
            with open(os.path.join(vd, "georef.yaml"), "w") as f:
                yaml.safe_dump(geo, f)
            for s, y in sessions:
                with open(os.path.join(vd, "trajectories", s + ".tum"), "w") as f:
                    for k in range(len(t)):
                        f.write("%.6f %.4f %.4f 0 0 0 0 1\n" % (1000 + t[k], t[k] + shift[0], y + shift[1]))
            return vd
        version("v0001", (0.0, 0.0), [("s1", 0.0)])
        v2 = version("v0002", (1.5, -2.0), [("s1", 0.0), ("s2", 30.0)])
        ann = os.path.join(self.tmp, "annotations")
        lat, lon, _ = enu.to_geodetic(np.array([[50.0, 3.0, 0.0]]))
        poi = {"id": "lab", "kind": "home", "lat": float(lat[0]), "lon": float(lon[0]), "map_version": "v0001",
               "x": 50.0, "y": 3.0, "yaw_deg": 10.0, "edited": "2026-12-01T00:00:00Z",
               "anchors": A.anchor((50.0, 3.0), A.keyframes(os.path.join(self.tmp, "v0001")))}
        A.save(os.path.join(ann, "pois.json"), {"format": A.FORMAT, "pois": [poi]})
        os.makedirs(os.path.join(ann, "reference_routes"))
        la, lo, _ = enu.to_geodetic(np.array([[10.0, 1.0, 0.0], [90.0, 1.0, 0.0], [500.0, 500.0, 0.0]]))
        with open(os.path.join(ann, "reference_routes", "r.geojson"), "w") as f:
            json.dump({"type": "FeatureCollection", "features": [{"type": "Feature", "properties": {"kind": "route"},
                       "geometry": {"type": "LineString", "coordinates": [[float(b), float(a)] for a, b in zip(la, lo)]}}]}, f)
        def read(path):
            with open(path) as f:
                return f.read()
        before = read(os.path.join(ann, "pois.json"))
        rep = A.follow_version(self.tmp, v2, "v0001", log=lambda *a: None)
        self.assertEqual(read(os.path.join(ann, "pois.json")), before)      # shared file untouched
        d = A.load(os.path.join(v2, "annotations", "pois.json"))
        p = d["pois"][0]
        self.assertEqual(p["map_version"], "v0002")
        self.assertAlmostEqual(p["x"], 51.5, delta=0.01)
        self.assertAlmostEqual(p["y"], 1.0, delta=0.01)
        self.assertEqual(p["placed"]["how"], "keyframes")
        self.assertTrue(any(a["session"] == "s2" for a in p["anchors"]))      # new anchors on v0002's keyframes
        with open(os.path.join(v2, "annotations", "reference_routes", "r.geojson")) as f:
            r = json.load(f)
        c = r["features"][0]["geometry"]["coordinates"]
        xy = enu.to_enu(np.array([v[1] for v in c]), np.array([v[0] for v in c]), np.full(3, enu.h0))
        self.assertTrue(np.allclose(xy[:, :2], [[11.5, -1.0], [91.5, -1.0], [501.5, 498.0]], atol=0.02))
        self.assertEqual(r["reprojection"]["vertices_by"], {"keyframes": 2, "rigid": 1})
        self.assertEqual(rep["routes"][0]["file"], "r.geojson")


@unittest.skipUnless(os.environ.get("UMH_SLOW_TESTS"), "set UMH_SLOW_TESTS=1 for the synthetic linking-session test")
class LinkingSessionTest(unittest.TestCase):
    """The 2026-12-04 situation in the box world: run A (south side, plain GNSS) and run B (north side, RTK whose base
    is (-4, +1, +28) m off) built together (two unlinked components; B's height from the DTM prior), then run C around
    the whole block links them: the incremental add must be accepted (no --force); a run whose RTK track is warped
    (shape disagrees with its odometry and loops) must be rejected."""

    def test_link(self):
        sys.path.insert(0, HERE)
        import sim_world as W
        from umh_map_builder import pipeline
        tmp = tempfile.mkdtemp()
        try:
            enu = EnuFrame(*W.ORIGIN)
            root = os.path.join(tmp, "maps")
            write_reference(os.path.join(root, "cache", "reference"), enu, dtm_h=W.ORIGIN[2] - 50.0, N=50.0)
            boxes = W.make_world(0)
            gt = W.gt_trajectory(1, seed=11, laps=1.0)
            ok = {"scale": 1.002}
            rtk = {"sigma": 0.02, "bias_sigma": 0.0, "noise": 0.01, "noise_v": 0.02, "status": 2}
            runs = {}
            runs["simA"] = W.write_session(tmp, "simA", gt[0:800], boxes, 1.8e9, seed=1, odom_kw=ok)
            runs["simB"] = W.write_session(tmp, "simB", gt[1700:2500], boxes, 1.8e9 + 3600, seed=2, odom_kw=ok,
                                           gnss_kw=dict(rtk, bias_offset=(-4.0, 1.0, 28.0)))
            pa, pb = runs["simA"][0], runs["simB"][0]
            quiet = lambda *a: None  # noqa: E731
            prm = {"anchoring": {"base_height_m": 0.0}}
            v1, rep1 = pipeline.run([pa, pb], root, prm, log=quiet, skip_overlap_metrics=True)
            self.assertEqual(rep1["loops"]["inter"], 0)
            bb = {(b["session"], b["group"]): b for b in rep1["gnss_biases"]}
            self.assertAlmostEqual(bb[("simB", "rtk0")]["prior_mean_m"][2], 28.0, delta=0.2)     # from the DTM
            self.assertAlmostEqual(bb[("simB", "rtk0")]["estimate_m"][2], 28.0, delta=0.4)
            # B sits on the DTM ground (sensor 0.83 m above it), not 28 m above (A's plain GNSS height is +-2 m)
            PB = np.load(os.path.join(v1, "graph", "poses_simB.npy"))
            with open(os.path.join(v1, "georef.yaml")) as f:
                alt0 = yaml.safe_load(f)["enu_origin"]["alt0_m"]
            self.assertAlmostEqual(np.median(PB[:, 2, 3]) + alt0 - W.ORIGIN[2], W.SENSOR_H, delta=0.4)
            runs["simC"] = W.write_session(tmp, "simC", gt, boxes, 1.8e9 + 7200, seed=3, odom_kw=ok)
            pc = runs["simC"][0]
            v2, rep2 = pipeline.run([pc], root, prm, parent="v0001", log=quiet, skip_overlap_metrics=True)
            self.assertIsNotNone(v2, rep2)
            self.assertEqual(rep2["acceptance"]["status"], "accepted")
            bb = {(b["session"], b["group"]): np.array(b["estimate_m"]) for b in rep2["gnss_biases"]}
            self.assertAlmostEqual(bb[("simB", "rtk0")][2], 28.0, delta=0.4)
            # all three runs sit in one consistent map (B's 4 m base error went into its bias, not into the map):
            # after one rigid alignment of the whole map onto the ground truth (the map frame's own GNSS offset and
            # yaw are not observable better than the plain GNSS allows) every run fits
            from map_session_logger.geometry import transform
            from map_session_logger.session_format import Session
            from umh_map_builder.alignment import umeyama
            with open(os.path.join(v2, "georef.yaml")) as f:
                E2 = EnuFrame.from_dict(yaml.safe_load(f)["enu_origin"])
            Pm, Gm = {}, {}
            for name, (path, T_gt_scan, stamps) in runs.items():
                P = np.load(os.path.join(v2, "graph", "poses_%s.npy" % name))[:, :3, 3]
                Pm[name] = enu.to_enu(*E2.to_geodetic(P))
                Gm[name] = T_gt_scan[np.searchsorted(stamps, Session(path).stamps - 1e-6), :3, 3]
            Tr = umeyama(np.concatenate(list(Pm.values())), np.concatenate(list(Gm.values())))
            res = {n: float(np.median(np.linalg.norm(transform(Tr, Pm[n]) - Gm[n], axis=1))) for n in runs}
            self.assertLess(max(res.values()), 0.5, res)
            # an RTK run whose track is scaled / rotated against its odometry: rejected on the GNSS shape
            pd, _, _ = W.write_session(tmp, "simD", gt[0:1600], boxes, 1.8e9 + 9000, seed=4, odom_kw=ok,
                                       gnss_kw=dict(rtk, warp=(1.03, 2.0)))
            v3, acc = pipeline.run([pd], root, prm, parent="v0002", log=quiet, skip_overlap_metrics=True)
            self.assertIsNone(v3)
            self.assertTrue(any("disagrees with its GNSS" in r for r in acc["reasons"]), acc["reasons"])
        finally:
            shutil.rmtree(tmp)


if __name__ == "__main__":
    unittest.main()
