"""Tests of the map products (elevation, traversability, surface, path graph, routing, exports) on synthetic scenes
(stdlib unittest; Python 3.8 venv and 3.12 RoboStack; numpy, scipy, PyYAML, Pillow).

  python -m unittest discover -s umh_map_builder/test -p 'test_products.py'      (~30 s)
"""
import json
import os
import shutil
import sys
import tempfile
import unittest

import numpy as np
from scipy.spatial import cKDTree
from scipy import ndimage

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "map_session_logger", "src"))
sys.path.insert(0, HERE)

from umh_map_builder import elevation as E  # noqa: E402
from umh_map_builder import pathgraph as PG  # noqa: E402
from umh_map_builder import products as PR  # noqa: E402
from umh_map_builder import routing as RT  # noqa: E402
from umh_map_builder import traversability as T  # noqa: E402
from umh_map_builder.geodesy import EnuFrame  # noqa: E402
import terrain_scenes as S  # noqa: E402

RES = 0.2


def run_scene(pts, poses, eparams=None, tparams=None, hints=True):
    xyz, kw = PR.elevation_inputs(pts)
    grid = E.GridSpec.covering(xyz[:, :2].min(0) - 1, xyz[:, :2].max(0) + 1, RES)
    driven = {}
    hs, hc = np.zeros(grid.shape), np.zeros(grid.shape)
    for nm, P in poses.items():
        driven[nm] = T.sweep_footprint(P[:, :3], grid, 0.99, 0.67)
        _, hz = T.sweep_footprint(P[:, :3], grid, 0.99, 0.67, margin=0.1, values=P[:, 3] - S.BASE_H)
        ok = np.isfinite(hz)
        hs[ok] += hz[ok]
        hc[ok] += 1
    hint = np.where(hc > 0, hs / np.maximum(hc, 1), np.nan) if hints else None
    el = E.elevation_layers(xyz, grid, eparams, ground_hint=hint, **kw)
    el.pop("hint_shift_m", None)
    drv = np.any(np.stack(list(driven.values())), 0)
    tr = T.classify(el, RES, tparams, driven=drv)
    L = dict(el)
    L.update(tr)
    L["clearance_m"] = T.clearance(tr["cls"] == T.LETHAL, RES)
    return grid, L, driven


def at(grid, a, x, y):
    i, j, _ = grid.index(np.array([[x, y]]))
    return a[j[0], i[0]]


class CampusSceneTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.pts, cls.poses = S.campus_scene()
        cls.grid, cls.L, cls.driven = run_scene(cls.pts, cls.poses)

    def cls_at(self, x, y):
        return int(at(self.grid, self.L["cls"], x, y))

    def reasons_at(self, x, y):
        return int(at(self.grid, self.L["reasons"], x, y))

    def test_driven_cells_traversable(self):
        drv = np.any(np.stack(list(self.driven.values())), 0)
        c = self.L["cls"][drv]
        self.assertGreater(drv.sum(), 800)
        self.assertLess(np.mean((c == T.LETHAL) | (c == T.UNKNOWN)), 0.01)

    def test_ground_height(self):
        self.assertAlmostEqual(float(at(self.grid, self.L["ground_z"], 10, 15)), 0.0, delta=0.03)
        self.assertAlmostEqual(float(at(self.grid, self.L["ground_z"], 10, 8)), 0.12, delta=0.05)

    def test_curb_blocked(self):
        for x in (5.1, 12.3, 25.7):
            r = [self.reasons_at(x, y) for y in (12.9, 13.1)]
            self.assertTrue(any(v & T.R_STEP for v in r), "curb at x=%.1f not a step: %s" % (x, r))
            self.assertEqual(self.cls_at(x, 13.1 if r[1] & T.R_STEP else 12.9), T.LETHAL)
        self.assertIn(self.cls_at(5.1, 14.5), (T.FREE, T.COSTLY))

    def test_wall_blocked_lintel_not(self):
        self.assertEqual(self.cls_at(5.1, 17.1), T.LETHAL)
        self.assertTrue(self.reasons_at(5.1, 17.1) & T.R_OBSTACLE)
        self.assertIn(self.cls_at(20.1, 17.1), (T.FREE, T.COSTLY))       # door opening under the lintel
        ov = float(at(self.grid, self.L["overhang_h"], 20.1, 17.1))
        self.assertAlmostEqual(ov, 2.1, delta=0.2)

    def test_tree_trunk_and_canopy(self):
        self.assertEqual(self.cls_at(30.0, 10.5), T.LETHAL)
        self.assertTrue(self.reasons_at(30.0, 10.5) & T.R_OBSTACLE)
        # corridor under the canopy: overhang, not an obstacle
        self.assertIn(self.cls_at(30.1, 13.9), (T.FREE, T.COSTLY))
        self.assertGreater(float(at(self.grid, self.L["overhang_h"], 30.1, 13.9)), 2.3)
        self.assertFalse(self.reasons_at(30.1, 13.9) & T.R_OBSTACLE)

    def test_bench_blocked(self):
        self.assertEqual(self.cls_at(8.0, 16.45), T.LETHAL)

    def test_grass_not_free(self):
        self.assertEqual(int(at(self.grid, self.L["surface"], 10.1, 15.1)), T.SURF_PAVED)
        for x, y in ((10.1, 8.1), (5.1, 25.1), (35.1, 25.1)):
            self.assertNotEqual(int(at(self.grid, self.L["surface"], x, y)), T.SURF_PAVED)
            self.assertNotEqual(self.cls_at(x, y), T.FREE)
        # the undriven paved arm end is paved (grown from the driven part)
        self.assertEqual(int(at(self.grid, self.L["surface"], 20.1, 28.1)), T.SURF_PAVED)

    def test_graph_and_route(self):
        G = PG.build_graph(self.grid, self.L, self.driven, self.poses, {}, log=lambda m: None)
        J = [n for n in G["nodes"] if n["kind"] == "junction"]
        self.assertTrue(J)
        dj = min(np.hypot(n["x"] - 20, n["y"] - 15) for n in J)
        self.assertLess(dj, 2.0)
        self.assertGreaterEqual(len(G["edges"]), 3)
        arm = [e for e in G["edges"] if np.mean(e["points"][:, 1]) > 20]
        self.assertTrue(arm)
        self.assertFalse(arm[0]["driven"])              # half driven only -> inferred extension
        main = [e for e in G["edges"] if np.mean(np.abs(e["points"][:, 1] - 15)) < 1.0]
        self.assertTrue(main and all(e["driven"] for e in main))
        for e in main:
            self.assertGreater(e["width_median_m"], 2.5)
            self.assertLess(e["width_median_m"], 4.3)
        rp = RT.RoutePlanner(G)
        r = rp.route([2.0, 15.0], [20.0, 27.0])
        self.assertAlmostEqual(r["length_m"], 30.0, delta=4.0)
        self.assertGreater(r["inferred_length_m"], 1.0)
        self.assertGreater(np.min(r["corridor_width_m"]), 0.9)
        d = RT.path_to_dict(r)
        self.assertEqual(d["header"]["frame_id"], "map")
        self.assertEqual(len(d["poses"]), len(d["corridor_width_m"]))
        q = d["poses"][len(d["poses"]) // 4]["orientation"]
        self.assertAlmostEqual(q["z"] ** 2 + q["w"] ** 2, 1.0, places=4)
        # exports
        tmp = tempfile.mkdtemp()
        try:
            enu = EnuFrame(38.27674, -0.69018, 143.0)
            meta = {"map_version": "test", "georef": enu.as_dict(), "sessions": list(self.driven)}
            PG.write_geojson(os.path.join(tmp, "g.geojson"), G, enu, meta)
            PG.write_yaml(os.path.join(tmp, "g.yaml"), G, meta)
            with open(os.path.join(tmp, "g.geojson")) as f:
                gj = json.load(f)
            self.assertEqual(gj["type"], "FeatureCollection")
            lines = [f for f in gj["features"] if f["geometry"]["type"] == "LineString"]
            self.assertEqual(len(lines), len(G["edges"]))
            lon, lat = lines[0]["geometry"]["coordinates"][0]
            self.assertAlmostEqual(lat, 38.27674, delta=0.001)
            self.assertAlmostEqual(lon, -0.69018, delta=0.001)
            G2 = PG.load_yaml(os.path.join(tmp, "g.yaml"))
            r2 = RT.RoutePlanner(G2).route([2.0, 15.0], [20.0, 27.0])
            self.assertAlmostEqual(r2["length_m"], r["length_m"], delta=0.5)
            PR.write_costmap(tmp, self.grid, self.L["cost"])
            from PIL import Image
            img = np.array(Image.open(os.path.join(tmp, "global_costmap.png")))
            self.assertEqual(img.shape, self.grid.shape)
            self.assertTrue(set(np.unique(img)).issubset(set(range(100)) | {100, 255}))
            self.assertEqual(img[-1 - 0, 0], np.flipud(self.L["cost"])[-1, 0])
            tri = np.array(Image.open(os.path.join(tmp, "global_occupancy.png")))
            self.assertTrue(set(np.unique(tri)).issubset({0, 205, 254}))
        finally:
            shutil.rmtree(tmp)


class RampTest(unittest.TestCase):
    def test_ramps(self):
        for ang, lethal in ((8.0, False), (20.0, True)):
            pts, poses = S.ramp_scene(ang)
            grid, L, _ = run_scene(pts, {"s": poses})
            sl = float(at(grid, L["slope_deg"], 11.5, 3.0))
            self.assertAlmostEqual(sl, ang, delta=2.0)
            c = int(at(grid, L["cls"], 11.5, 3.0))
            r = int(at(grid, L["reasons"], 11.5, 3.0))
            if lethal:
                self.assertEqual(c, T.LETHAL)
                self.assertTrue(r & T.R_SLOPE)
            else:
                self.assertIn(c, (T.FREE, T.COSTLY))


class MirrorFloorTest(unittest.TestCase):
    def test_ground_traced_from_footprint(self):
        pts, poses = S.mirror_scene()
        grid, L, driven = run_scene(pts, {"s": poses})
        for x in (3.0, 10.0, 17.0):
            for y in (0.7, 1.5, 2.3):
                self.assertAlmostEqual(float(at(grid, L["ground_z"], x, y)), 0.0, delta=0.05)
        c = L["cls"][driven["s"]]
        self.assertLess(np.mean(c == T.LETHAL), 0.02)
        # without the footprint hint the mirror images win (documents why the hint exists)
        grid2, L2, _ = run_scene(pts, {"s": poses}, hints=False)
        self.assertLess(float(np.nanmedian(L2["ground_z"][driven["s"]])), -0.5)


class GeometryTest(unittest.TestCase):
    def test_footprint_area(self):
        g = E.GridSpec(-5, -5, 0.1, 100, 100)
        m = T.sweep_footprint(np.array([[0.0, 0.0, 0.3]]), g, 0.99, 0.67)
        self.assertAlmostEqual(m.sum() * 0.01, 0.99 * 0.67, delta=0.05)
        P = T.densify_poses(np.array([0.0, 2.0]), np.array([0.0, 0.0]), np.array([0.0, 0.0]), step=0.1,
                            z=np.array([1.0, 1.2]))
        self.assertEqual(P.shape[1], 4)
        self.assertAlmostEqual(P[-1, 3], 1.2)
        m2 = T.sweep_footprint(P[:, :3], g, 0.99, 0.67)
        self.assertAlmostEqual(m2.sum() * 0.01, (2.0 + 0.99) * 0.67, delta=0.25)   # 0.1 m cells

    def test_grid_crop(self):
        g = E.GridSpec.covering((-1.03, 2.0), (3.0, 4.01), 0.2)
        self.assertAlmostEqual(g.x0, -1.2)
        sub = E.GridSpec(0.0, 2.4, 0.2, 5, 5)
        a = np.arange(g.nx * g.ny, dtype=float).reshape(g.shape)
        c = sub.crop_from(g, a, np.nan)
        di, dj = sub.offset_of(g)
        self.assertEqual(c[0, 0], a[dj, di])

    def bin_scene(self, half_width_m, track_y):
        """30 m paved corridor along x with a 0.6 m bin in the middle; the robot drives at y = track_y(x)."""
        g = E.GridSpec(0.0, -5.0, 0.2, 150, 50)
        y, x = np.mgrid[0:50, 0:150] * 0.2 + 0.1
        y -= 5.0
        walk = np.abs(y) < half_width_m
        obj = (np.abs(x - 15.1) < 0.35) & (np.abs(y - 0.1) < 0.35)
        cls = np.where(walk & ~obj, T.FREE, T.LETHAL).astype(np.uint8)
        L = {"cls": cls, "surface": np.where(walk, T.SURF_PAVED, T.SURF_UNPAVED).astype(np.uint8),
             "reasons": np.where(obj, T.R_OBSTACLE, 0).astype(np.uint16), "ground_z": np.zeros(g.shape, np.float32),
             "slope_deg": np.zeros(g.shape, np.float32), "overhang_h": np.full(g.shape, np.nan, np.float32),
             "clearance_m": ndimage.distance_transform_edt(cls != T.LETHAL).astype(np.float32) * 0.2}
        px = np.arange(1.0, 29.0, 0.1)
        ty = np.array([track_y(v) for v in px])
        keep = np.isfinite(ty)
        P = np.c_[px, ty, np.arctan2(np.gradient(ty), np.gradient(px))][keep]
        return g, L, {"s": P}, {"s": T.sweep_footprint(P, g, 0.99, 0.67)}, np.c_[x[obj], y[obj]]

    def test_centreline_goes_around_a_bin(self):
        def to_bin(G, obj):
            out = []
            for e in G["edges"]:
                P = np.asarray(e["points"])[:, :2]
                Q = np.concatenate([a + (b - a) * np.linspace(0, 1, 50)[:, None] for a, b in zip(P[:-1], P[1:])])
                out.append(np.c_[np.hypot(Q[:, None, 0] - obj[None, :, 0], Q[:, None, 1] - obj[None, :, 1]).min(1), Q])
            return np.concatenate(out)

        log = []
        for side in (1.0, -1.0):        # the robot passed the bin at 1.5 m, on either side
            g, L, poses, drv, obj = self.bin_scene(3.0, lambda x: side * 1.5 * np.exp(-((x - 15.0) / 3.0) ** 2))
            before = PG.build_graph(g, L, drv, poses, {"detour_enable": False, "force_track": "narrow"}, log=log.append)
            after = PG.build_graph(g, L, drv, poses, {"force_track": "narrow"}, log=log.append)
            self.assertLess(to_bin(before, obj)[:, 0].min(), 0.2)           # over the bin
            d = to_bin(after, obj)
            self.assertGreater(d[:, 0].min(), 0.4)
            at = d[np.abs(d[:, 1] - 15.1) < 0.3]
            self.assertTrue((at[:, 2] * side > 0.5).all())                  # on the side the robot drove
            self.assertEqual((len(after["nodes"]), len(after["edges"])), (len(before["nodes"]), len(before["edges"])))
            self.assertEqual([e["driven"] for e in after["edges"]], [e["driven"] for e in before["edges"]])
            self.assertLess(min(e["width_min_m"] for e in after["edges"]), min(e["width_min_m"] for e in before["edges"]))
        # no room on either side (0.5 m): the centreline stays and the log says so
        g, L, poses, drv, obj = self.bin_scene(0.8, lambda x: 0.0 if x < 13.0 else np.nan)
        G = PG.build_graph(g, L, drv, poses, {"force_track": "narrow", "min_width_m": 0.0}, log=log.append)
        self.assertLess(to_bin(G, obj)[:, 0].min(), 0.2)
        self.assertTrue(any("1 without room" in m for m in log))

    def test_junction_on_an_object(self):
        """Driven edges a and b and a not driven edge c meet on a post inside a filled hole, and the pixel chain of b jumps
        over a second post. The track passes 1.6 m south: the junction moves to that side although c, walled in, cannot
        follow it, and a and b keep the robot clear of both posts."""
        res = 0.2
        y, x = (np.mgrid[0:100, 0:150] + 0.5) * res
        g = E.GridSpec(0.0, 0.0, res, 150, 100)
        W = ~((np.abs(np.abs(x - 10.1) - 0.5) < 0.15) & (y > 10.6))         # c runs between two walls 0.7 m apart
        posts = [(10.1, 10.1), (20.1, 10.1)]
        cls = np.where(np.min([np.hypot(x - a, y - b) for a, b in posts], 0) < 0.25, T.LETHAL, T.FREE)
        driven = (np.abs(y - 8.5) < 0.35)
        track = np.abs(y - 8.5) < 0.25

        def line(j0, i0, j1, i1):
            n = max(abs(j1 - j0), abs(i1 - i0))
            return np.round(np.c_[np.linspace(j0, j1, n + 1), np.linspace(i0, i1, n + 1)]).astype(int)
        b = line(50, 51, 50, 140)
        b = b[(b[:, 1] < 95) | (b[:, 1] > 105)]
        G = PG.Graph([np.array([q]) for q in ((50, 5), (50, 50), (50, 140), (90, 50))],
                     [(0, 1, line(50, 5, 50, 49)), (1, 2, b), (1, 3, line(51, 50, 90, 50))])
        for k, e in G.edges.items():
            e["driven"] = k < 2
        D = ndimage.distance_transform_edt(W) * res
        self.assertEqual(PG.detour_objects(G, W, D, cls, driven, track, PG.merged({}), res), (2, 1))
        node = PG._pix_xy(G.nodes[1]["pix"], g)[0]
        self.assertLess(node[1], 9.2)
        self.assertLess(np.hypot(*(node - posts[0])), 2.05)
        for k in (0, 1):
            P, _ = PG._centreline(G, G.edges[k], g, PG.merged({}))
            self.assertEqual(len(T.swept_hits(P, g, cls == T.LETHAL, 0.335)[0]), 0, k)

    def test_link_crossed_off_centreline_is_driven(self):
        """Driven edges a and b joined by a 6 m link L with a bench 0.6 m beside it (driven radius 1.2 m) that the track
        passes 3 m off: L is driven; with a wall between the track and L, if L is narrower than min_width_m, with a post
        on L under the robot body, or for the link M between a and another driven edge c that no track runs along, not."""
        res = 0.2
        g = E.GridSpec(0.0, 0.0, res, 200, 100)
        y, x = (np.mgrid[0:100, 0:200] + 0.5) * res

        def line(x0, y0, x1, y1):
            n = int(round(max(abs(x1 - x0), abs(y1 - y0)) / res))
            return np.round(np.c_[np.linspace(y0, y1, n + 1), np.linspace(x0, x1, n + 1)] / res - 0.5).astype(int)

        def run(wall, width=1.0, post=None):
            W = (x > 0.4) & (x < 39.6) & (y > 0.4) & (y < 19.6)
            W &= ~((x > 15) & (x < 19) & (y > 10.6) & (y < 11.4))          # bench beside L
            W &= ~((x < 13) & (y > 13.4) & (y < 13.8))                     # wall between a and c
            if wall:
                W &= ~((x > 13) & (x < 21) & (y > 8.4) & (y < 8.8))
            nodes = [line(*q, *q)[:1] for q in ((2, 10), (14, 10), (20, 10), (38, 10), (14, 17), (38, 17))]
            G = PG.Graph(nodes, [(0, 1, line(2, 10, 14, 10)), (1, 2, line(14, 10, 20, 10)),
                                 (2, 3, line(20, 10, 38, 10)), (1, 4, line(14, 10, 14, 17)),
                                 (4, 5, line(14, 17, 38, 17))])
            for k, drv in enumerate([["s1"], [], ["s1"], [], ["s2"]]):
                G.edges[k].update(driven=bool(drv), sessions=drv, width_p10_m=1.0 if k != 1 else width)
            px = np.arange(1.0, 39.0, 0.1)
            off = 3.0 * np.clip(np.minimum(px - 12.0, 22.0 - px) / 2.0, 0.0, 1.0)
            poses = {"s1": np.c_[px, 10.0 - off, np.zeros_like(px)],
                     "s2": np.c_[px[px >= 14.0], np.full((px >= 14.0).sum(), 17.0), np.zeros((px >= 14.0).sum())]}
            D = ndimage.distance_transform_edt(W) * res
            obstacles = ~W
            if post is not None:                                           # (in a filled hole: W does not show it)
                obstacles |= np.hypot(x - 17.0, y - post) < 0.15
            n = PG.bridge_crossed(G, g, W, D, obstacles, poses, PG.merged({}))
            return G, n

        G, n = run(wall=False)
        self.assertTrue(G.edges[1]["driven"])
        self.assertEqual(G.edges[1]["sessions"], ["s1"])
        self.assertFalse(G.edges[3]["driven"])
        self.assertEqual(n, 1)
        G, n = run(wall=True)
        self.assertFalse(G.edges[1]["driven"])
        self.assertEqual(n, 0)
        G, n = run(wall=False, width=0.5)
        self.assertFalse(G.edges[1]["driven"])
        for post, driven in ((10.1, False), (9.9, False), (9.1, True)):    # L at y = 10.1, the body 0.67 m wide
            G, n = run(wall=False, post=post)
            self.assertEqual(G.edges[1]["driven"], driven, post)

    def test_plaza_link_crossed_is_driven(self):
        """A 10 m wide plaza: driven edges at both ends joined through its middle by a link L of 15 m that the track,
        along the plaza's side, passes 3 m off; L is driven (bridge_max_m 20 m), a 25 m one is not."""
        res = 0.2
        g = E.GridSpec(0.0, 0.0, res, 400, 60)
        y, x = (np.mgrid[0:60, 0:400] + 0.5) * res
        W = (x > 0.4) & (x < 79.6) & (y > 0.4) & (y < 11.6)
        D = ndimage.distance_transform_edt(W) * res

        def line(x0, y0, x1, y1):
            n = int(round(max(abs(x1 - x0), abs(y1 - y0)) / res))
            return np.round(np.c_[np.linspace(y0, y1, n + 1), np.linspace(x0, x1, n + 1)] / res - 0.5).astype(int)

        for length, driven in ((15.0, True), (25.0, False)):
            xa, xb = 10.0, 10.0 + length
            nodes = [line(*q, *q)[:1] for q in ((2, 6), (xa, 6), (xb, 6), (78, 6))]
            G = PG.Graph(nodes, [(0, 1, line(2, 6, xa, 6)), (1, 2, line(xa, 6, xb, 6)), (2, 3, line(xb, 6, 78, 6))])
            for k, drv in enumerate([["s1"], [], ["s1"]]):
                G.edges[k].update(driven=bool(drv), sessions=drv, width_p10_m=10.0)
            px = np.arange(1.0, 79.0, 0.1)
            off = 3.0 * np.clip(np.minimum(px - (xa - 2.0), (xb + 2.0) - px) / 2.0, 0.0, 1.0)
            poses = {"s1": np.c_[px, 6.0 - off, np.zeros_like(px)]}
            PG.bridge_crossed(G, g, W, D, ~W, poses, PG.merged({}))
            self.assertEqual(G.edges[1]["driven"], driven, length)

    def test_thin_and_graph(self):
        m = np.zeros((60, 80), bool)
        m[25:35, 5:75] = True
        m[35:58, 35:45] = True
        sk = PG.thin(m)
        nodes, edges = PG.skeleton_graph(sk)
        deg = {}
        for u, v, _ in edges:
            deg[u] = deg.get(u, 0) + 1
            deg[v] = deg.get(v, 0) + 1
        self.assertEqual(sum(1 for d in deg.values() if d == 3), 1)


if __name__ == "__main__":
    unittest.main()
