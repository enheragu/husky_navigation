"""Surface v2 (close-range rule), semi-static driven cells, driven-edge conflicts, covered layer and zones on synthetic
scenes (stdlib unittest; no ROS).

  python -m unittest discover -s umh_map_builder/test -p 'test_surface_cover.py'
"""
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

from umh_map_builder import covered as CV  # noqa: E402
from umh_map_builder import elevation as E  # noqa: E402
from umh_map_builder import pathgraph as PG  # noqa: E402
from umh_map_builder import products as PR  # noqa: E402
from umh_map_builder import surface_map as SM  # noqa: E402
from umh_map_builder import traversability as T  # noqa: E402
import terrain_scenes as S  # noqa: E402

RES = 0.2


def elevation(pts, poses):
    xyz, kw = PR.elevation_inputs(pts)
    grid = E.GridSpec.covering(xyz[:, :2].min(0) - 1, xyz[:, :2].max(0) + 1, RES)
    hs, hc = np.zeros(grid.shape), np.zeros(grid.shape)
    driven = {}
    for nm, P in poses.items():
        driven[nm] = T.sweep_footprint(P[:, :3], grid, 0.99, 0.67)
        _, hz = T.sweep_footprint(P[:, :3], grid, 0.99, 0.67, margin=0.1, values=P[:, 3] - S.BASE_H)
        ok = np.isfinite(hz)
        hs[ok] += hz[ok]
        hc[ok] += 1
    el = E.elevation_layers(xyz, grid, None, ground_hint=np.where(hc > 0, hs / np.maximum(hc, 1), np.nan), **kw)
    el.pop("hint_shift_m", None)
    return grid, el, driven


def at(grid, a, x, y):
    i, j, _ = grid.index(np.array([[x, y]]))
    return a[j[0], i[0]]


def lawn_scene(seed=0):
    """30 x 20 m flat ground: paved path y in [8, 12] driven along x; a lawn north (y > 12) and a planted bed south
    (y < 8, x < 15) that are smooth in the map voxels and have the SAME voxel-mean reflectivity as the paving (mixed
    observation ranges), and a bright-paving patch (x 20..26, y 12..16) next to the path."""
    rng = np.random.default_rng(seed)
    g = S._grid_pts(0, 30, 0, 20, 0.1, rng, 0.03)
    pts = S._rec(np.c_[g, rng.normal(0, 0.004, len(g))], 6.0 + rng.normal(0, 0.5, len(g)))
    poses = S.path_poses([(1, 10, 0), (29, 10, 0)])
    return pts, {"run": poses}


def close_layers(grid, seed=1):
    """Close-range layers of lawn_scene: paving 6 / 1.4 mm (the driven strip 8.0), lawn 13 / 2 mm, bed 7 / 8 mm,
    bright paving 9.3 / 1.4 mm next to the driven strip (soil / bright-paving band: joins by contrast)."""
    rng = np.random.default_rng(seed)
    X, Y = grid.centers()
    refl = np.full(grid.shape, 6.0) + rng.normal(0, 0.4, grid.shape)
    tex = np.full(grid.shape, 0.0014) + rng.normal(0, 0.0002, grid.shape)
    lawn = (Y > 12) & ~((X >= 20) & (X < 26) & (Y < 16))
    bed = (Y < 8) & (X < 15)
    bright = (X >= 20) & (X < 26) & (Y >= 12) & (Y < 16)
    refl[lawn] = 13.0 + rng.normal(0, 0.8, lawn.sum())
    tex[lawn] = 0.002
    refl[bed] = 7.0
    tex[bed] = 0.008
    refl[(Y >= 8) & (Y < 12)] = 8.0
    refl[bright] = 9.3
    return {"refl_close": refl.astype(np.float32), "tex_close": tex.astype(np.float32),
            "n_close": np.full(grid.shape, 20.0, np.float32)}


class CloseRuleTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        pts, cls.poses = lawn_scene()
        cls.grid, cls.el, cls.driven = elevation(pts, cls.poses)
        cls.el.update(close_layers(cls.grid))
        cls.drv = cls.driven["run"]

    def test_today_rule_leaks(self):
        tr = T.classify(self.el, RES, {"surface_close_enable": False}, driven=self.drv)
        self.assertEqual(int(at(self.grid, tr["surface"], 5.1, 16.1)), T.SURF_PAVED)    # lawn grown as paved

    def test_close_rule(self):
        tp = {"surface_close_enable": True}
        tr = T.classify(self.el, RES, tp, driven=self.drv)
        s, c, r = tr["surface"], tr["cls"], tr["reasons"]
        self.assertEqual(int(at(self.grid, s, 5.1, 10.1)), T.SURF_PAVED)                 # driven path
        for x, y in ((5.1, 16.1), (12.1, 18.1), (5.1, 3.1)):                             # lawn, lawn, bed
            self.assertEqual(int(at(self.grid, s, x, y)), T.SURF_UNPAVED, (x, y))
            self.assertEqual(int(at(self.grid, c, x, y)), T.LETHAL)
            self.assertTrue(int(at(self.grid, r, x, y)) & T.R_SURF_CLOSE)
        self.assertEqual(int(at(self.grid, s, 20.1, 3.1)), T.SURF_PAVED)                 # paving south-east
        self.assertEqual(int(at(self.grid, s, 23.1, 14.1)), T.SURF_PAVED)                # bright paving: contrast
        # without close data the voxel-mean rule applies (cells with < min_obs)
        el2 = dict(self.el, n_close=np.where(self.grid.centers()[1] > 12, 2.0, 20.0).astype(np.float32))
        tr2 = T.classify(el2, RES, tp, driven=self.drv)
        self.assertEqual(int(at(self.grid, tr2["surface"], 5.1, 16.1)), T.SURF_PAVED)

    def test_isolated_flag_is_not_unpaved(self):
        el = dict(self.el)
        tc = el["tex_close"].copy()
        i, j, _ = self.grid.index(np.array([[20.1, 3.1]]))
        tc[j[0], i[0]] = 0.006                      # one rough cell on the paving (a joint, a passer-by)
        el["tex_close"] = tc
        tr = T.classify(el, RES, {"surface_close_enable": True}, driven=self.drv)
        self.assertNotEqual(int(at(self.grid, tr["surface"], 20.1, 3.1)), T.SURF_UNPAVED)
        tr1 = T.classify(el, RES, {"surface_close_enable": True, "surface_close_min_cluster": 1}, driven=self.drv)
        self.assertEqual(int(at(self.grid, tr1["surface"], 20.1, 3.1)), T.SURF_UNPAVED)

    def test_band_not_connected_stays_uncertain(self):
        el = dict(self.el)
        rc = el["refl_close"].copy()
        X, Y = self.grid.centers()
        rc[(X >= 20) & (X < 26) & (Y >= 12) & (Y < 16)] = 10.3        # 10.3 vs paving 6: contrast too large
        el["refl_close"] = rc
        tr = T.classify(el, RES, {"surface_close_enable": True}, driven=self.drv)
        self.assertEqual(int(at(self.grid, tr["surface"], 23.1, 14.1)), T.SURF_UNCERTAIN)

    def test_absolute_only(self):
        tr = T.classify(self.el, RES, {"surface_close_enable": True, "surface_close_absolute_only": True},
                        driven=self.drv)
        self.assertEqual(int(at(self.grid, tr["surface"], 5.1, 16.1)), T.SURF_UNPAVED)
        self.assertEqual(int(at(self.grid, tr["surface"], 20.1, 3.1)), T.SURF_PAVED)

    def test_session_cells(self):
        """A recorded surface stream (synthetic drive, odometry at z = 5 m) placed with map poses shifted by
        (+100, -50, -3) m: the cells land on the map ground; g(r) refit ~ the logger's curve."""
        try:
            from map_session_logger import surface as SU
        except ImportError:
            self.skipTest("map_session_logger.surface not installed")
        sys.path.insert(0, os.path.join(HERE, "..", "..", "map_session_logger", "test"))
        from test_surface import synthetic_scan
        from map_session_logger.geometry import pose_matrix
        from map_session_logger.recorder import SessionRecorder
        from umh_map_builder.sessions import SessionData
        tmp = tempfile.mkdtemp()
        try:
            rec = SessionRecorder(tmp, {"robot": "t", "extrinsics": {"T_base_scan": [0, 0, 0.83, 0, 0, 0, 1]}},
                                  {"surface": {"enable": True, "every_n_scans": 1}}, name="s")
            for t in np.arange(0, 20, 0.01):
                rec.add_imu(t, [0.0, 0.0, 9.81])
            for k in range(60):
                t, x = 0.2 * k + 0.1, 0.25 * k
                T = pose_matrix(np.array([x, 0.0, 5.0]), np.array([0, 0, 0, 1.0]))
                rec.add_odom(t, T)
                P, rng, refl, valid = synthetic_scan((x, 0.0), rng_seed=k)
                P = P + np.array([x, 0.0, 5.0])
                if rec.wants_surface(t, T):
                    rec.add_surface_scan(t, T, P - np.array([x, 0.0, 5.0]), rng, refl, valid)
                if rec.wants_keyframe(t, T):
                    pts = (P - np.array([x, 0.0, 5.0]))[valid]
                    rec.add_scan(t, T, pts, {"intensity": np.ones(len(pts)), "reflectivity": np.ones(len(pts))})
            sd = SessionData(rec.close())
            shift = np.eye(4)
            shift[:3, 3] = [100.0, -50.0, -3.0]
            cells, info = SM.session_cells(sd, shift[None] @ sd.T_odom)
            self.assertGreater(len(cells["x"]), 500)
            self.assertLess(np.max(np.abs(cells["z"] - (5.0 - 0.96 - 3.0))), 0.1)
            self.assertTrue(np.all(cells["x"] > 90.0))
            self.assertAlmostEqual(float(np.median(cells["refl"])), 6.0, delta=0.5)
            self.assertTrue(info.get("refit_applied"))
            self.assertLess(max(abs(v) for v in info["refit_delta_log"]), 0.1)
        finally:
            shutil.rmtree(tmp)

    def test_rasterise(self):
        try:
            from map_session_logger import surface  # noqa: F401
        except ImportError:
            self.skipTest("map_session_logger.surface not installed")
        g = E.GridSpec(0.0, 0.0, 0.2, 10, 10)
        cells = {"x": np.array([0.1, 0.12, 0.15, 1.1]), "y": np.array([0.1, 0.1, 0.1, 1.1]),
                 "z": np.array([0.0, 0.0, 0.5, 0.0]), "n": np.array([10, 5, 9, 3]),
                 "refl": np.array([6.0, 12.0, 20.0, 7.0]), "tex": np.array([0.001, np.nan, 0.01, 0.002]),
                 "n_tex": np.array([10, 0, 9, 3])}
        G = np.zeros(g.shape)
        out = SM.rasterise(cells, g, G)
        self.assertEqual(out["n_close"][0, 0], 15)            # the cell 0.5 m above the ground is dropped
        self.assertEqual(out["refl_close"][0, 0], 6.0)        # weighted median (10 vs 5 observations)
        self.assertAlmostEqual(float(out["tex_close"][0, 0]), 0.001, places=6)
        self.assertEqual(out["refl_close"][5, 5], 7.0)
        self.assertAlmostEqual(float(out["z_close"][0, 0]), 0.0, places=6)
        self.assertTrue(np.isnan(out["z_close"][9, 9]))
        self.assertTrue(np.isnan(out["refl_close"][9, 9]))


class CloseStepTest(unittest.TestCase):
    """Ground whose voxels carry a false 0.10 m layer (x 8..10) and a real 0.15 m curb (x >= 20), both along y."""

    def setUp(self):
        pts, poses = lawn_scene()
        self.grid, self.el, _ = elevation(pts, poses)
        X, self.Y = self.grid.centers()
        curb = np.where(X >= 20, 0.15, 0.0)
        self.el["ground_z"] = (curb + np.where((X >= 8) & (X < 10), 0.10, 0.0)).astype(np.float32)
        rng = np.random.default_rng(2)
        self.el["z_close"] = (curb + rng.normal(0, 0.008, X.shape)).astype(np.float32)
        self.el["n_close"] = np.full(X.shape, 20.0, np.float32)

    def steps(self, **kw):
        return (T.classify(self.el, RES, dict(surface_enable=False, **kw))["reasons"] & T.R_STEP) > 0

    def test_false_layer_removed_curb_kept(self):
        off, on = self.steps(step_close_enable=False), self.steps(step_close_enable=True)
        for x in (7.9, 8.1, 9.9, 10.1):
            self.assertTrue(at(self.grid, off, x, 10.0))
            self.assertFalse(at(self.grid, on, x, 10.0))
        rows = (self.Y[:, 0] > 2) & (self.Y[:, 0] < 18)
        for x in (19.9, 20.1):
            i = self.grid.index(np.array([[x, 10.0]]))[0][0]
            self.assertTrue(off[rows, i].all() and on[rows, i].all())

    def test_ramp(self):
        """A 13 deg ramp has no steps, although its layered voxels do; a 0.10 m curb across it has."""
        X, Y = self.grid.centers()
        ramp = 0.163 * (X + Y)
        for curb, steps in ((0.0, False), (0.10, True)):
            z = ramp + np.where(X >= 15, curb, 0.0)
            rng = np.random.default_rng(3)
            self.el["ground_z"] = (z + rng.normal(0, 0.02, X.shape)).astype(np.float32)       # layered voxels
            self.el["z_close"] = (z + rng.normal(0, 0.005, X.shape)).astype(np.float32)
            off, on = self.steps(step_close_enable=False), self.steps(step_close_enable=True)
            inner = (X > 3) & (X < 27) & (Y > 3) & (Y < 17)
            self.assertTrue(off[inner].any())
            self.assertFalse((on & inner & (np.abs(X - 15) > 0.6)).any())
            edge = inner & (np.abs(X - 15) < 0.2)
            self.assertEqual(bool(on[edge].all()), steps)
            self.assertEqual(bool(on[edge].any()), steps)

    def test_never_adds_a_step(self):
        """Somebody's legs in the close-range ground (0.12 m, x 14..15) are not a step."""
        X, _ = self.grid.centers()
        self.el["z_close"][(X >= 14) & (X < 15)] += 0.12
        off, on = self.steps(step_close_enable=False), self.steps(step_close_enable=True)
        self.assertFalse((on & ~off).any())

    def test_voxels_decide_without_close_ground(self):
        for layer, v in (("n_close", 1.0), ("z_close", np.nan)):
            keep = self.el[layer].copy()
            self.el[layer][self.Y > 12] = v
            on = self.steps(step_close_enable=True)
            self.assertFalse(at(self.grid, on, 9.9, 10.0))
            self.assertTrue(at(self.grid, on, 9.9, 15.0))
            self.el[layer] = keep


class CloseSlopeTest(unittest.TestCase):
    """lawn_scene whose voxel ground misses its level in a strip of paving beside the path (x 16..22, y 6.4..6.8: a
    ghost layer 0.2 m low, as the v0007 voxels at (177, 101)), with a flat close-range ground."""

    def setUp(self):
        pts, poses = lawn_scene()
        self.grid, self.el, driven = elevation(pts, poses)
        self.drv = driven["run"]
        self.el.update(close_layers(self.grid))
        self.X, self.Y = self.grid.centers()
        self.ghost = (self.X >= 16) & (self.X < 22) & (self.Y >= 5.6) & (self.Y < 7.6)
        strip = (self.X >= 16) & (self.X < 22) & (self.Y >= 6.4) & (self.Y < 6.8)
        self.el["ground_z"] = np.where(strip, -0.2, 0.0).astype(np.float32)
        rng = np.random.default_rng(4)
        self.el["z_close"] = rng.normal(0, 0.008, self.X.shape).astype(np.float32)

    def run_(self, on):
        return T.classify(self.el, RES, {"slope_close_enable": on}, driven=self.drv)

    def test_ghost_layer_cleared(self):
        off, on = self.run_(False), self.run_(True)
        for b in (T.R_SLOPE, T.R_ROUGH, T.R_NONPAVED):
            self.assertTrue(((off["reasons"] & b) > 0)[self.ghost].any())
        self.assertFalse((on["cls"][self.ghost] == T.LETHAL).any())
        self.assertTrue((on["surface"][self.ghost] == T.SURF_PAVED).all())

    def test_real_slope_kept(self):
        """A 20 deg ramp in both grounds stays lethal for its slope."""
        ramp = (self.X >= 16) & (self.X < 24) & (self.Y >= 2) & (self.Y < 7)
        z = np.where(ramp, np.tan(np.radians(20.0)) * (self.X - 16), 0.0)
        z = np.where(self.X >= 24, np.tan(np.radians(20.0)) * 8, z) * (self.Y < 7)
        self.el["ground_z"] = z.astype(np.float32)
        self.el["z_close"] = (z + np.random.default_rng(5).normal(0, 0.005, z.shape)).astype(np.float32)
        off, on = self.run_(False), self.run_(True)
        inner = ramp & (self.X > 16.6) & (self.X < 23.4) & (self.Y > 2.6) & (self.Y < 6.0)
        self.assertTrue(((off["reasons"] & T.R_SLOPE) > 0)[inner].all())
        self.assertTrue(((on["reasons"] & T.R_SLOPE) > 0)[inner].all())

    def test_never_raises(self):
        """Somebody's legs in the close-range ground (0.3 m, x 5..6) over a flat voxel ground add nothing."""
        self.el["ground_z"] = np.zeros(self.X.shape, np.float32)
        self.el["z_close"][(self.X >= 5) & (self.X < 6)] += 0.3
        off, on = self.run_(False), self.run_(True)
        geo = T.R_SLOPE | T.R_ROUGH | T.R_SOFT_SLOPE | T.R_SOFT_ROUGH
        self.assertFalse(((on["reasons"] & geo) & ~(off["reasons"] & geo)).any())
        both = np.isfinite(off["slope_deg"]) & np.isfinite(on["slope_deg"])
        self.assertTrue((on["slope_deg"][both] <= off["slope_deg"][both]).all())
        self.assertTrue((np.isfinite(on["slope_deg"]) <= np.isfinite(off["slope_deg"])).all())

    def test_voxels_decide_without_close_ground(self):
        for layer, v in (("n_close", 1.0), ("z_close", np.nan)):
            keep = self.el[layer].copy()
            self.el[layer][self.Y < 9] = v
            off, on = self.run_(False), self.run_(True)
            np.testing.assert_array_equal(on["reasons"][self.ghost], off["reasons"][self.ghost])
            self.el[layer] = keep

    def test_lawn_stays_unpaved(self):
        """A ghost strip on the lawn (refl_close 13): the lowered roughness does not pave it."""
        lawn = (self.X >= 4) & (self.X < 10) & (self.Y >= 14.4) & (self.Y < 14.8)
        self.el["ground_z"] = np.where(lawn, -0.2, 0.0).astype(np.float32)
        on = self.run_(True)
        cells = (self.X >= 4) & (self.X < 10) & (self.Y >= 13.6) & (self.Y < 15.6)
        self.assertFalse((on["surface"][cells] == T.SURF_PAVED).any())


class IndoorCloseRuleTest(unittest.TestCase):
    """Indoor corridor (mirror_scene: walls, ceiling, interior cover) whose floor has a textured strip beside the
    path (a joint / grate / mat: 4.5 mm ring texture, paving reflectivity), as the lab corridor of v0005 at (99.8,
    -111): the close-range rule (validated outdoors) must not make it unpaved inside buildings."""

    @classmethod
    def setUpClass(cls):
        pts, poses = S.mirror_scene()
        cls.grid, cls.el, driven = elevation(pts, {"s": poses})
        cls.drv = driven["s"]
        X, Y = cls.grid.centers()
        tex = np.full(cls.grid.shape, 0.0015, np.float32)
        cls.strip = (Y >= 0.5) & (Y < 0.9) & (X > 2) & (X < 18)
        tex[cls.strip] = 0.0045
        cls.el.update({"refl_close": np.full(cls.grid.shape, 3.0, np.float32), "tex_close": tex,
                       "n_close": np.full(cls.grid.shape, 60.0, np.float32)})
        cls.cover = CV.cover_layer(cls.grid, cls.el, {"min_area_m2": 2.0})

    def classes(self, params, cover):
        tr = T.classify(self.el, RES, dict({"surface_close_enable": True}, **params), driven=self.drv, cover=cover)
        return [int(at(self.grid, tr[k], 10.1, 0.7)) for k in ("surface", "cls", "reasons")]

    def test_interior_keeps_base_rule(self):
        self.assertEqual(int(at(self.grid, self.cover, 10.1, 0.7)), CV.COVER_INTERIOR)
        s, c, r = self.classes({}, self.cover)
        self.assertEqual(s, T.SURF_PAVED)              # base rule: grown from the driven cells
        self.assertNotEqual(c, T.LETHAL)
        self.assertFalse(r & (T.R_SURF_CLOSE | T.R_NONPAVED))
        # paved-like close evidence still counts indoors (the floor beside the path joins without the contrast test)
        tr = T.classify(self.el, RES, {"surface_close_enable": True}, driven=self.drv, cover=self.cover)
        self.assertEqual(int(at(self.grid, tr["surface"], 10.1, 2.5)), T.SURF_PAVED)
        self.assertTrue(int(at(self.grid, tr["reasons"], 10.1, 2.5)) & T.R_SURF_CLOSE)

    def test_old_behaviour_and_scope(self):
        for params, cover in (({"surface_close_unpaved_max_cover": 2}, self.cover),   # the old behaviour
                              ({}, None),                                               # no cover layer (live window)
                              ({}, np.minimum(self.cover, CV.COVER_COVERED))):         # cubierto (arcades) keep the rule
            s, c, r = self.classes(params, cover)
            self.assertEqual(s, T.SURF_UNPAVED, params)
            self.assertEqual(c, T.LETHAL)
            self.assertTrue(r & T.R_SURF_CLOSE)
        s, _, _ = self.classes({"surface_close_absolute_only": True}, self.cover)
        self.assertEqual(s, T.SURF_UNCERTAIN)
        s, _, _ = self.classes({"surface_close_absolute_only": True, "surface_close_unpaved_max_cover": 2}, self.cover)
        self.assertEqual(s, T.SURF_UNPAVED)

    def test_driven_cells_never_surface_lethal(self):
        el = dict(self.el)
        X, Y = self.grid.centers()
        tex = el["tex_close"].copy()
        tex[(Y >= 1.3) & (Y < 1.7)] = 0.0045           # the same texture on the path itself
        el["tex_close"] = tex
        tr = T.classify(el, RES, {"surface_close_enable": True, "surface_close_unpaved_max_cover": 2}, driven=self.drv,
                        cover=self.cover)
        d = self.drv & (el["ground_src"] > 0)
        self.assertGreater(int(d.sum()), 100)
        self.assertTrue(np.all(tr["surface"][d] == T.SURF_PAVED))
        self.assertFalse(np.any(tr["reasons"][d] & T.R_NONPAVED))


def two_session_scene(seed=0):
    """A 2.4 m wide path between walls; session A drove its first 7 m and saw a 0.6 x 0.5 x 0.8 m box standing on
    the centre line at x = 10 (present only during A); session B later drove the whole path through that place."""
    rng = np.random.default_rng(seed)
    g = S._grid_pts(0, 20, 0.8, 3.2, 0.1, rng, 0.03)
    parts = [S._rec(np.c_[g, rng.normal(0, 0.004, len(g))], 6.0)]
    parts.append(S._rec(S._box_surface((9.7, 1.75, 0.0), (10.3, 2.25, 0.8)), 15.0))
    parts.append(S._rec(S._box_surface((0, 0.6, 0.0), (20, 0.8, 1.5)), 20.0))
    parts.append(S._rec(S._box_surface((0, 3.2, 0.0), (20, 3.4, 1.5)), 20.0))
    A = S.path_poses([(1, 2.0, 0), (8, 2.0, 0)])
    B = S.path_poses([(1, 2.0, 0), (19, 2.0, 0)])
    return np.concatenate(parts), {"A": A, "B": B}


class SemiStaticTest(unittest.TestCase):
    def test_footprint_evidence(self):
        pts, poses = two_session_scene()
        grid, el, driven = elevation(pts, poses)
        drv = driven["A"] | driven["B"]
        free = np.zeros(grid.shape, bool)
        for P in poses.values():
            free |= T.sweep_footprint(P[:, :3], grid, 0.99, 0.67)
        base = T.classify(el, RES, {"driven_semistatic": False}, driven=drv, free_evidence=free)
        self.assertEqual(int(at(grid, base["cls"], 10.0, 2.0)), T.LETHAL)     # off: unchanged
        tr = T.classify(el, RES, {"driven_semistatic": True}, driven=drv, free_evidence=free)
        c, r = int(at(grid, tr["cls"], 10.0, 2.0)), int(at(grid, tr["reasons"], 10.0, 2.0))
        self.assertEqual(c, T.COSTLY)
        self.assertTrue(r & T.R_SEMISTATIC)
        self.assertFalse(r & T.R_OBSTACLE)
        self.assertGreaterEqual(int(at(grid, tr["cost"], 10.0, 2.0)), 50)
        # the walls (never driven) stay lethal
        self.assertEqual(int(at(grid, tr["cls"], 10.0, 0.7)), T.LETHAL)
        # driven edge conflicts: the default classes show the box on B's path; with semi-static it is gone
        L = dict(el)
        L.update(base)
        L["clearance_m"] = T.clearance(base["cls"] == T.LETHAL, RES)
        G = PG.build_graph(grid, L, driven, {k: v for k, v in poses.items()}, {}, log=lambda m: None)
        rep = PR.driven_conflicts(grid, L, G)
        L2 = dict(el)
        L2.update(tr)
        L2["clearance_m"] = T.clearance(tr["cls"] == T.LETHAL, RES)
        G2 = PG.build_graph(grid, L2, driven, {k: v for k, v in poses.items()}, {}, log=lambda m: None)
        rep2 = PR.driven_conflicts(grid, L2, G2)
        self.assertGreater(rep["lethal_cells"], 0)
        self.assertEqual(rep2["lethal_cells"], 0)
        tmp = tempfile.mkdtemp()
        try:
            PR.driven_conflicts(grid, L, G, out=tmp)
            self.assertTrue(os.path.exists(os.path.join(tmp, "driven_conflicts.json")))
        finally:
            shutil.rmtree(tmp)


class CoverTest(unittest.TestCase):
    def test_corridor_and_canopy(self):
        pts, poses = S.mirror_scene()
        grid, el, _ = elevation(pts, {"s": poses})
        cover = CV.cover_layer(grid, el, {"min_area_m2": 2.0})
        self.assertGreater(np.mean(cover[(el["ground_src"] > 0)] > 0), 0.5)
        self.assertEqual(int(at(grid, cover, 10.0, 1.5)), CV.COVER_INTERIOR)
        pts, poses = S.campus_scene()
        grid, el, _ = elevation(pts, poses)
        cover = CV.cover_layer(grid, el)
        self.assertEqual(int(at(grid, cover, 30.0, 12.0)), CV.COVER_EXTERIOR)   # under the tree canopy
        self.assertEqual(int((cover > 0).sum()), 0)

    def test_zones_and_geojson(self):
        g = E.GridSpec(0.0, 0.0, 0.2, 200, 100)
        cover = np.zeros(g.shape, np.uint8)
        cover[20:60, 20:120] = CV.COVER_COVERED
        cover[30:50, 40:80] = CV.COVER_INTERIOR
        zs = CV.zones(g, cover, [{"kind": "home", "x": 30.0, "y": 15.0, "name": "lab"},
                                 {"kind": "other", "x": 1.0, "y": 1.0}])
        kinds = sorted(z["kind"] for z in zs)
        self.assertEqual(kinds, ["covered", "home"])
        poly = np.array([z for z in zs if z["kind"] == "covered"][0]["polygon"])
        try:
            from map_session_logger.zones import ZoneSet
        except ImportError:
            self.skipTest("map_session_logger.zones not installed")
        zset = ZoneSet([poly], [(30.0, 15.0, 10.0)])
        self.assertEqual(list(zset.contains([[10.0, 8.0], [3.6, 8.0], [39.0, 2.0], [30.0, 19.0]])),
                         [True, True, False, True])
        from umh_map_builder.geodesy import EnuFrame
        gj = CV.cover_geojson(g, cover, EnuFrame(38.27, -0.69, 100.0), "vtest")
        classes = sorted(f["properties"]["cover_class"] for f in gj["features"])
        self.assertEqual(classes, ["cubierto", "interior"])
        ec = CV.edge_cover(cover, np.array([[40, c] for c in range(10, 110)]))
        self.assertEqual(ec["cover_class"], "cubierto")


if __name__ == "__main__":
    unittest.main()
