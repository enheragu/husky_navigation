"""Navigation grid (navgrid.py, aerial.py): confidence on synthetic ground: along a path nobody drove, across changes of
texture and height, walls, doors and gaps, passes in pieces, outside evidence and limits. stdlib unittest; Python 3.8 and
3.12; needs numpy, scipy, Pillow.

  python -m unittest discover -s umh_map_builder/test -p 'test_navgrid.py'
"""
import json
import os
import shutil
import sys
import tempfile
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src"))

from umh_map_builder import aerial as A  # noqa: E402
from umh_map_builder import navgrid as N  # noqa: E402
from umh_map_builder import products as PRD  # noqa: E402
from umh_map_builder import traversability as T  # noqa: E402
from umh_map_builder import webmap as W  # noqa: E402
from umh_map_builder.elevation import GridSpec  # noqa: E402
from umh_map_builder.geodesy import EnuFrame, Georef  # noqa: E402

ROBOT = {"length_m": 0.99, "width_m": 0.67}
GEO = {"enu_origin": {"lat0_deg": 38.27674, "lon0_deg": -0.69018, "alt0_m": 143.0}}


class World(object):
    """Flat paving, x 0..w, y 0..h, seen everywhere from close by (close=False: only by far voxels)."""

    def __init__(self, w=60.0, h=24.0, close=True):
        self.grid = GridSpec(0.0, 0.0, 0.2, int(round(w / 0.2)), int(round(h / 0.2)))
        s = self.grid.shape
        f = lambda v: np.full(s, v, np.float32)   # noqa: E731
        self.L = {"cls": np.full(s, T.FREE, np.uint8), "slope_deg": f(1.0), "rough_m": f(0.004), "step_m": f(0.01),
                  "step2_m": f(0.015), "refl": f(5.0), "n_ground": np.full(s, 4, np.uint16), "refl_close": f(5.0),
                  "tex_close": f(0.0014), "n_close": np.full(s, 20 if close else 0, np.uint16), "overhang_h": f(np.nan),
                  "cover": np.zeros(s, np.uint8)}
        if not close:
            self.L["refl_close"][:] = self.L["tex_close"][:] = np.nan
        self.X, self.Y = self.grid.centers()
        self.traj = {}

    def set(self, where, **layers):
        for k, v in layers.items():
            self.L[k][where] = v
        return self

    def lethal(self, where):
        return self.set(where, cls=T.LETHAL)

    def lawn(self, where):
        """Ground that is flat and not lethal, but looks like a lawn from close by."""
        return self.set(where, cls=T.COSTLY, refl_close=12.0, tex_close=0.004, refl=9.0)

    def drive(self, points, t0=0.0, name=None, speed=0.5):
        P = np.array(points, float)
        seg = np.hypot(*np.diff(P, axis=0).T)
        s = np.r_[0.0, np.cumsum(seg)]
        u = np.arange(0.0, s[-1] + 1e-9, 0.5)
        x, y = np.interp(u, s, P[:, 0]), np.interp(u, s, P[:, 1])
        yaw = np.arctan2(np.gradient(y), np.gradient(x))
        self.traj[name or "s%d" % len(self.traj)] = np.c_[t0 + u / speed, x, y, np.zeros_like(x), yaw]
        return self

    def build(self, params=None, **kw):
        self.out, self.info = N.build(self.grid, self.L, self.traj, ROBOT, params, log=lambda m: None, **kw)
        return self

    def at(self, x, y, layer="conf"):
        i, j, _ = self.grid.index(np.array([[x, y]]))
        return int(self.out[layer][j[0], i[0]])

    def column(self, x, layer="conf"):
        return self.out[layer][:, self.grid.index(np.array([[x, 0.1]]))[0][0]]


KNOWN, USE = N.NAVGRID_DEFAULTS["known_min"], N.NAVGRID_DEFAULTS["use_min"]


class ConfidenceTest(unittest.TestCase):
    def test_holds_along_a_path_nobody_drove(self):
        w = World()
        w.lethal((w.Y < 10) | (w.Y > 14)).drive([(1, 12), (12, 12)]).build()
        self.assertEqual((w.at(6, 12), w.at(6, 12, "kind")), (100, N.KIND_DRIVEN))
        far = [w.at(x, 12) for x in (35, 45, 55)]
        self.assertGreaterEqual(min(far), USE)
        self.assertLess(max(far), KNOWN)                                  # seen: it needs permission
        self.assertLessEqual(max(far) - min(far), 2)                      # and no further loss with the distance
        self.assertEqual(w.at(50, 12, "kind"), N.KIND_SEEN)
        self.assertEqual(w.at(14, 12, "kind"), N.KIND_KNOWN)              # just beyond the end of the pass

    def test_known_beside_the_track(self):
        w = World()
        w.drive([(1, 12), (59, 12)]).build()
        c = w.column(30)[60:90].astype(int)                                # from the track (y = 12) to y = 18
        self.assertGreaterEqual(w.at(30, 14), KNOWN)
        self.assertTrue(np.all(np.diff(c) <= 0))                           # decreasing sideways
        self.assertLess(c[-1], 100)

    def test_falls_across_a_change_of_texture(self):
        plain = World().drive([(1, 12), (59, 12)]).build()
        w = World()
        w.lawn(w.Y > 15).drive([(1, 12), (59, 12)]).build()
        self.assertGreaterEqual(w.at(30, 14), KNOWN)
        self.assertGreaterEqual(plain.at(30, 16.5), KNOWN)
        self.assertLess(w.at(30, 16.5), USE)                              # 1.5 m beyond the edge

    def test_falls_across_a_curb(self):
        """A curb under the step limit (not lethal): beyond it the same paving is no longer beside the track."""
        w = World()
        edge = np.abs(w.Y - 15) < 0.2
        w.set(edge, step_m=0.06, step2_m=0.07).drive([(1, 12), (59, 12)]).build()
        self.assertGreaterEqual(w.at(30, 14), KNOWN)
        self.assertLess(w.at(30, 16.5), KNOWN)
        self.assertGreaterEqual(World().drive([(1, 12), (59, 12)]).build().at(30, 16.5), KNOWN)

    def test_weakest_ground_on_the_way(self):
        w = World()
        w.lawn((w.X > 30) & (w.X < 33)).drive([(1, 12), (12, 12)]).build()
        self.assertGreaterEqual(w.at(28, 12), USE)
        self.assertLess(w.at(50, 12), USE)                                  # good paving behind a lawn strip
        self.assertLessEqual(w.at(50, 12), w.column(31.5).max() + 2)

    def test_never_through_walls_nor_unknown_ground(self):
        for cls in (T.LETHAL, T.UNKNOWN):
            w = World()
            w.set(np.abs(w.X - 30) < 0.3, cls=cls).drive([(1, 12), (20, 12)]).build()
            self.assertGreater(w.at(28, 12), 0)
            self.assertEqual(int(w.out["conf"][w.X > 30].max()), 0)

    def test_driven_ground_is_always_100(self):
        """Also where the classifier says lethal, and where the robot barely fits."""
        w = World()
        w.lethal((w.X > 20) & (w.X < 22)).lethal(np.abs(w.Y - 12) > 0.4).drive([(1, 12), (59, 12)]).build()
        _, track = N.driven_masks(w.traj, w.grid, 0.99, 0.67, N.merged())
        self.assertTrue((w.out["conf"][track] == 100).all())
        self.assertTrue((w.out["kind"][track] == N.KIND_DRIVEN).all())
        self.assertEqual(int(w.out["conf"][(w.X > 20) & (w.X < 22) & (np.abs(w.Y - 12) > 1)].max()), 0)

    def test_door(self):
        """An opening of 0.9 m that nobody crossed stays usable wherever it falls on the grid."""
        for off in (0.0, 0.05, 0.1, 0.15):
            w = World(w=30)
            lo, hi = 11.6 + off, 12.5 + off
            wall = (np.abs(w.X - 15) < 1.0) & ((w.Y - 0.1 < lo - 1e-6) | (w.Y + 0.1 > hi + 1e-6))
            w.lethal(wall).drive([(1, 12), (10, 12)]).build()
            self.assertGreaterEqual(w.at(20, 12), USE, "opening at %.2f" % lo)
            self.assertLessEqual(w.at(15, 12, "width"), 9)

    def test_does_not_fit(self):
        w = World(w=30)
        w.lethal((np.abs(w.X - 15) < 0.3) & (np.abs(w.Y - 12) > 0.15)).drive([(1, 12), (10, 12)]).build()
        self.assertEqual(w.at(20, 12), 0)                                   # two free cells: 0.4 m

    def test_indoors_texture_says_nothing(self):
        """The floor beside the track of a corridor with the texture of a lawn (joints, the operator walking beside)."""
        def corridor(cover):
            w = World()
            w.lethal(np.abs(w.Y - 12) > 1.5).set(w.Y > 12.4, tex_close=0.004).set(w.X > -1, cover=cover)
            return w.drive([(1, 12), (59, 12)]).build()
        self.assertGreaterEqual(corridor(2).at(30, 13), KNOWN)
        self.assertLess(corridor(0).at(30, 13), KNOWN)
        lawn = World()
        self.assertTrue(T.no_surface_test(np.array([2]), T.TRAV_DEFAULTS)[0])
        self.assertFalse(T.no_surface_test(lawn.L["cover"], T.TRAV_DEFAULTS).any())

    def test_thresholds_and_files(self):
        w = World().drive([(1, 12), (20, 12)]).build()
        c, k = w.out["conf"], w.out["kind"]
        self.assertTrue((k[c == 0] == 0).all() and (k[(c >= KNOWN) & (c < 100)] == N.KIND_KNOWN).all()
                        and (k[(c >= USE) & (c < KNOWN)] == N.KIND_SEEN).all())
        self.assertTrue(all(v.dtype == np.uint8 and v.shape == w.grid.shape for v in w.out.values()))
        tmp = tempfile.mkdtemp()
        try:
            N.write(tmp, w.grid, w.out, {"format": N.FORMAT, "known_min": KNOWN, "use_min": USE})
            g, L, meta = N.read(tmp)
            self.assertEqual(sorted(os.listdir(tmp)), ["navgrid.npz", "navgrid.yaml"])
            self.assertTrue(g == w.grid and all((L[q] == w.out[q]).all() for q in N.LAYERS))
            with np.load(os.path.join(tmp, "navgrid.npz")) as z:
                self.assertEqual((float(z["x0"]), float(z["y0"]), float(z["res"])), (0.0, 0.0, 0.2))
        finally:
            shutil.rmtree(tmp)


class PassesTest(unittest.TestCase):
    def test_restart_is_the_same_drive(self):
        w = World().drive([(1, 12), (25, 12)], name="a").drive([(29, 12), (55, 12)], t0=52.0, name="b")
        self.assertEqual([n for n, _ in N.passes(w.traj)], [["a", "b"]])
        w.build()
        self.assertTrue(all(w.at(x, 12) == 100 for x in np.arange(1, 55, 0.4)))
        self.assertEqual(int(N.connected(w.out["conf"], 100).sum()), int((w.out["conf"] == 100).sum()))

    def test_another_drive_is_not(self):
        for start, t0 in ((29, 1000.0), (45, 52.0)):                       # minutes later; too far
            w = World().drive([(1, 12), (25, 12)], name="a").drive([(start, 12), (55, 12)], t0=t0, name="b").build()
            self.assertEqual(len(N.passes(w.traj)), 2)
            self.assertLess(w.at(27, 12), 100)


class GeometryTest(unittest.TestCase):
    def test_width(self):
        for cells in (3, 5, 9, 41):
            ok = np.zeros((120, 120), bool)
            ok[20:20 + cells] = True
            from scipy import ndimage
            D = (ndimage.distance_transform_edt(ok) * 0.2).astype(np.float32)
            got = N.free_width(D, 0.2)[20:20 + cells, 60]
            want = 2 * D[20 + cells // 2, 60]
            self.assertTrue(np.all(np.abs(got - want) <= (0.01 if want <= 2 else 0.15 * want)), (cells, got, want))
        self.assertEqual(float(N.free_width(D, 0.2)[0, 0]), 0.0)

    def test_weakest_link(self):
        k = np.array([[100, 80, 30, 90, 0, 90]], np.uint8)
        self.assertEqual(N.weakest_link(k, np.array([[True] + [False] * 5])).tolist(), [[100, 80, 30, 30, 0, 0]])

    def test_every_threshold_joins_the_driven_ground(self):
        from scipy import ndimage
        rng = np.random.RandomState(3)
        w = World()
        noise = ndimage.gaussian_filter(rng.normal(0, 1, w.grid.shape), 4)
        w.set(slice(None), refl_close=(6.0 + 12 * noise).astype(np.float32)).drive([(1, 12), (20, 12)]).build()
        c = w.out["conf"]
        self.assertGreater(len(np.unique(c)), 10)
        for v in np.unique(c[c > 0]):
            lab, n = ndimage.label(c >= v, np.ones((3, 3)))
            self.assertEqual(len(np.unique(lab[c == 100])), n, v)

    def test_perimeter(self):
        """Outside the limits the robot does not go, not even where it drove; `kind` still says that it drove there."""
        ring = [np.array([[0.0, 0.0], [40.0, 0.0], [40.0, 24.0], [0.0, 24.0]])]
        w = World().drive([(5, 12), (55, 12)])
        w.build(perimeter=ring)
        self.assertEqual((w.at(30, 12), w.at(30, 12, "kind")), (100, N.KIND_DRIVEN))
        self.assertEqual((w.at(50, 12), w.at(50, 12, "kind")), (0, N.KIND_DRIVEN))
        self.assertEqual(int(w.out["conf"][w.X > 40 - 1.4].max()), 0)          # margin of 1.5 m towards the inside
        self.assertEqual(w.at(38, 12), 100)
        self.assertGreater(w.info["driven_outside_m2"], 5)
        self.assertEqual(w.build({"perimeter_limit": False}, perimeter=ring).at(50, 12), 100)
        self.assertEqual(w.build().at(50, 12), 100)


class OutsideEvidenceTest(unittest.TestCase):
    def world(self):
        w = World(close=False).drive([(1, 12), (12, 12)])
        return w.lethal(np.abs(w.Y - 18) < 0.3)

    def osm(self, w, way, green):
        o = np.zeros(w.grid.shape, np.float32)
        o[green], o[way] = -1.0, 1.0
        return o

    def test_lifts_and_lowers_seen_ground(self):
        w = self.world()
        alone = w.build().at(50, 12)
        o = self.osm(w, np.abs(w.Y - 12) < 2, np.abs(w.Y - 12) > 3)
        w.build(osm=o)
        self.assertGreater(w.at(50, 12), alone)
        self.assertGreaterEqual(w.at(50, 12), USE)
        self.assertLess(w.at(50, 5), USE)
        self.assertLess(w.at(50, 5), alone)

    def test_never_known_nor_open_ground(self):
        """Nothing from outside turns seen ground into known, nor opens a wall or what lies behind it."""
        w = self.world()
        strong = {"above_weight": [5.0, 5.0], "near_weight": 0.0}
        w.build({"near_weight": 0.0})
        before = w.out["conf"].copy()
        w.build(strong, osm=np.ones(w.grid.shape, np.float32))
        after = w.out["conf"]
        self.assertFalse(((after >= KNOWN) & (before < KNOWN)).any())
        self.assertTrue((after[before == 0] == 0).all())
        self.assertEqual(int(after[w.Y > 18].max()), 0)
        self.assertEqual(w.at(6, 12), 100)

    def test_photo_classifier(self):
        """Grey paving against green and brown ground; under a crown and in the shadow the photo says nothing."""
        rng = np.random.RandomState(1)
        w = World(w=60, h=40)
        path = np.abs(w.Y - 12) < 2
        img = np.where(path[..., None], (190, 188, 184), np.where((w.Y > 25)[..., None], (80, 110, 60), (190, 160, 125)))
        img = np.clip(img + rng.normal(0, 8, w.grid.shape + (1,)) * np.where(path, 1, 2)[..., None], 1, 255).astype(np.uint8)
        dark = (w.X > 40) & (w.X < 44)
        img[dark] = 20
        crown = (w.X > 50) & (w.X < 54)
        driven = path & (w.X < 25) & (np.abs(w.Y - 12) < 1)
        other = ~path & (w.X < 25)
        p = dict(A.AERIAL_DEFAULTS, photo_min_samples=200)
        lay, info = A.photo_layer(img, 0.2, np.ones(w.grid.shape, bool), crown, driven, other, p)
        self.assertTrue(info["used"])
        at = lambda x, y: lay[int(y / 0.2), int(x / 0.2)]   # noqa: E731
        self.assertGreater(at(35, 12), p["photo_class"])
        self.assertLess(at(35, 30), -p["photo_class"])
        self.assertLess(at(35, 18), -p["photo_class"])
        self.assertEqual((at(42, 12), at(52, 12)), (0.0, 0.0))
        lay, info = A.photo_layer(img, 0.2, np.ones(w.grid.shape, bool), crown, driven, other & (w.X < 0.3), p)
        self.assertFalse(info["used"] or lay.any())                          # too little to learn from

    def test_table(self):
        """Photo and OSM are looked up together; a missing source is its own row or column."""
        w = World(close=False)
        ok = np.ones(w.grid.shape, bool)
        driven = np.zeros_like(ok)
        o = self.osm(w, w.Y < 8, w.Y > 16)
        e, info = A.evidence(w.L, ok, driven, np.zeros_like(ok), 0.2, None, o, A.AERIAL_DEFAULTS)
        t = np.array(A.AERIAL_DEFAULTS["table"])
        want = np.log(t[4] / (1 - t[4]))
        np.testing.assert_allclose([e[10, 10], e[60, 10], e[110, 10]], want[:3], atol=1e-5)
        self.assertEqual(t.shape, (5, 4))

    def test_osm_layer(self):
        enu = EnuFrame.from_dict(GEO["enu_origin"])

        def way(xy, **tags):
            lat, lon, _ = enu.to_geodetic(np.c_[np.array(xy, float), np.zeros(len(xy))])
            return {"type": "way", "id": 1, "tags": tags, "geometry": [{"lat": a, "lon": b} for a, b in zip(lat, lon)]}
        g = GridSpec(0.0, 0.0, 0.2, 300, 200)
        doc = {"elements": [way([(0, 0), (60, 0), (60, 40), (0, 40), (0, 0)], leisure="garden"),
                            way([(0, 20), (60, 20)], highway="footway"), way([(30, 20), (30, 35)], highway="steps"),
                            way([(40, 2), (50, 2), (50, 10), (40, 10), (40, 2)], building="yes")]}
        o = A.osm_layer(doc, Georef(GEO), g, dict(A.AERIAL_DEFAULTS, osm_shift_m=[0.0, 0.0]))
        at = lambda x, y: float(o[int(y / 0.2), int(x / 0.2)])   # noqa: E731
        self.assertAlmostEqual(at(10, 20), 1.0, places=3)
        self.assertAlmostEqual(at(10, 10), -1.0, places=3)
        self.assertTrue(-1 < at(10, 22.5) < 1)                               # drawn by hand: soft edges
        self.assertAlmostEqual(at(30, 30), -1.0, places=3)                   # stairs
        self.assertAlmostEqual(at(45, 6), -1.0, places=3)                    # a building says nothing by itself


class WebTest(unittest.TestCase):
    def test_goals_and_coverage(self):
        """A building beside driven ground, one that only seen ground reaches, one behind a wall."""
        enu = EnuFrame.from_dict(GEO["enu_origin"])
        w = World(w=200, h=60)
        w.lethal((w.Y > 20) & (w.X < 150)).lethal(np.abs(w.X - 170) < 0.3).drive([(5, 12), (40, 12)]).build()
        g = W.Ground.from_navgrid(w.grid, w.out, KNOWN, USE, W.merged(None))

        def house(x, y):
            return np.array([(x, y), (x + 8, y), (x + 8, y + 6), (x, y + 6), (x, y)], float)
        near = W.building_goal(house(20, 22), g, enu, 15.0)
        self.assertTrue(near["reachable"] and not near["allow_inferred"])
        self.assertLess(near["dist_m"], 4.0)
        seen = W.building_goal(house(120, 22), g, enu, 15.0)
        self.assertTrue(seen["reachable"] and seen["allow_inferred"])
        i, j, _ = w.grid.index(np.array([[seen["x"], seen["y"]]]))
        self.assertGreaterEqual(w.out["clear"][j[0], i[0]], 8)                # not hugging the wall
        self.assertFalse(W.building_goal(house(185, 22), g, enu, 10.0)["reachable"])
        d, u = g.near(np.array([[20.0, 12.0], [100.0, 12.0], [190.0, 12.0]]))
        self.assertEqual([bool(v < 3) for v in d], [True, False, False])
        self.assertEqual([bool(v < 3) for v in u], [True, True, False])

    def test_palette(self):
        pal, stops = W.conf_palette(60, 40)
        self.assertEqual((len(pal), pal[0][3], [s[0] for s in stops]), (101, 0, [0, 40, 50, 60, 100]))
        self.assertGreater(pal[100][1], pal[100][0])                           # green
        self.assertGreater(pal[10][0], pal[10][1])                             # red

    def test_perimeter_file(self):
        tmp = tempfile.mkdtemp()
        try:
            self.assertEqual(A.read_perimeter(tmp, Georef(GEO)), (None, []))
            geo = dict(GEO, T_etrs89_map={"accepted": True, "matrix": [[1, 0, 0, -2.0], [0, 1, 0, 1.0], [0, 0, 1, 0],
                                                                       [0, 0, 0, 1]]})
            enu = EnuFrame.from_dict(GEO["enu_origin"])
            lat, lon, _ = enu.to_geodetic(np.array([[0, 0, 0], [50, 0, 0], [50, 30, 0], [0, 0, 0]], float))
            ring = [[float(a), float(b)] for a, b in zip(lon, lat)]
            with open(os.path.join(tmp, A.PERIMETER), "w") as f:
                json.dump({"type": "FeatureCollection", "frame": "ETRS89", "source": "cadastre", "features": [
                    {"type": "Feature", "properties": {"kind": "perimeter"},
                     "geometry": {"type": "Polygon", "coordinates": [ring]}}]}, f)
            doc, rings = A.read_perimeter(tmp, Georef(geo))
            np.testing.assert_allclose(rings[0][1], [52.0, -1.0], atol=1e-3)      # ETRS89 -> map
            q = np.array(doc["features"][0]["geometry"]["coordinates"][0])
            np.testing.assert_allclose(enu.to_enu(q[1, 1], q[1, 0], 143.0)[:2], [52.0, -1.0], atol=0.02)
            self.assertEqual((doc["frame"], doc["source"]), ("map-frame lat/lon", "cadastre"))
        finally:
            shutil.rmtree(tmp)


class ProductStepTest(unittest.TestCase):
    """products.rebuild_navgrid on a version folder: from the product tiles, with and without reference data."""

    def setUp(self):
        self.root = tempfile.mkdtemp()
        self.vdir = os.path.join(self.root, "v0001")
        w = World(w=100, h=50).drive([(2, 12), (90, 12)], name="a")
        w.L["refl_close"][:, 300:] = np.nan                                     # seen only from afar from x = 60 m
        pdir = os.path.join(self.vdir, "products")
        for kind, spec, names in (("traversability", PRD.TRAV_LAYERS, N.INPUTS["traversability"][:-1]),    # no cover layer
                                  ("elevation", dict(PRD.ELEV_LAYERS, **PRD.SURFACE_LAYERS), N.INPUTS["elevation"])):
            os.makedirs(os.path.join(pdir, kind))
            tiles = []
            for ix in range(2):
                PRD.write_tile_npz(os.path.join(pdir, kind, "t_%d.npz" % ix), {
                    k: w.L[k][:, 250 * ix:250 * (ix + 1)] for k in names}, {k: spec[k] for k in names})
                tiles.append({"file": "t_%d.npz" % ix, "ix": ix, "iy": 0})
            self.dump(os.path.join(pdir, kind, "index.yaml"), {
                "res_m": 0.2, "tile_m": 50.0, "tile_cells": 250, "tiles": tiles,
                "layers": {k: {"dtype": spec[k][0]} for k in names}})
        self.dump(os.path.join(pdir, "manifest.yaml"), {"summary": {}, "params": {}, "timings_s": {}, "sizes_bytes": {}})
        self.dump(os.path.join(self.vdir, "manifest.yaml"), {"sessions": [{"name": "a"}]})
        self.dump(os.path.join(self.vdir, "georef.yaml"), GEO)
        os.makedirs(os.path.join(self.vdir, "tiles"))
        self.dump(os.path.join(self.vdir, "tiles", "index.yaml"), {"tiles": []})
        os.makedirs(os.path.join(self.vdir, "trajectories"))
        with open(os.path.join(self.vdir, "trajectories", "a_base_link.csv"), "w") as f:
            f.write("stamp,x,y,z,yaw_deg\n")
            f.writelines("%.3f,%.3f,%.3f,%.3f,%.3f\n" % (t, x, y, z, np.degrees(a)) for t, x, y, z, a in w.traj["a"])

    def tearDown(self):
        shutil.rmtree(self.root)

    @staticmethod
    def dump(path, doc):
        import yaml
        with open(path, "w") as f:
            yaml.safe_dump(doc, f)

    def rebuild(self, **nav):
        PRD.rebuild_navgrid(self.vdir, {"web": {"enable": False}, "navgrid": nav}, log=lambda m: None)
        return N.read(os.path.join(self.vdir, "products", "navgrid"))

    def test_step(self):
        import yaml
        g, L, meta = self.rebuild()
        self.assertEqual((g.nx, g.ny, meta["map_version"], meta["georef"]), (500, 250, "v0001", GEO["enu_origin"]))
        self.assertEqual((meta["perimeter"]["limit"], meta["evidence"]), (False, {"photo": None, "osm": None}))
        self.assertEqual(int(L["conf"][60, 440]), 100)
        with open(os.path.join(self.vdir, "products", "manifest.yaml")) as f:
            man = yaml.safe_load(f)
        self.assertEqual(man["summary"]["navgrid"]["driven_m2"], meta["summary"]["driven_m2"])
        self.assertIn("navgrid", man["sizes_bytes"])
        # limits of the campus: x < 80 m
        enu = EnuFrame.from_dict(GEO["enu_origin"])
        lat, lon, _ = enu.to_geodetic(np.array([[-9, -9, 0], [80, -9, 0], [80, 70, 0], [-9, 70, 0], [-9, -9, 0]], float))
        ref = os.path.join(self.root, "cache", "reference")
        os.makedirs(ref)
        with open(os.path.join(ref, A.PERIMETER), "w") as f:
            json.dump({"type": "FeatureCollection", "source": "cadastre", "features": [{
                "type": "Feature", "properties": {}, "geometry": {"type": "Polygon", "coordinates": [
                    [[float(a), float(b)] for a, b in zip(lon, lat)]]}}]}, f)
        _, L, meta = self.rebuild()
        self.assertEqual(meta["perimeter"], {"limit": True, "margin_m": 1.5, "source": "cadastre"})
        self.assertEqual((int(L["conf"][60, 440]), int(L["kind"][60, 440]), int(L["conf"][60, 300])), (0, 1, 100))
        self.assertFalse(self.rebuild(perimeter_limit=False)[2]["perimeter"]["limit"])


if __name__ == "__main__":
    unittest.main()
