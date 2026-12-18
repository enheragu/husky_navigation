"""nav_bringup/tools/map_check.py on a small synthetic version: driven ground in one piece or not (and why), limits of the
campus, narrow places, marked points and reference routes. stdlib unittest; Python 3.8 and 3.12.

  python -m unittest discover -s umh_map_builder/test -p 'test_map_check.py'
"""
import contextlib
import io
import json
import os
import shutil
import sys
import tempfile
import unittest

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "src"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "nav_bringup", "tools"))

import map_check as MC  # noqa: E402
from test_navgrid import GEO, World  # noqa: E402
from umh_map_builder import navgrid as N  # noqa: E402
from umh_map_builder import products as PRD  # noqa: E402
from umh_map_builder import traversability as T  # noqa: E402
from umh_map_builder.geodesy import EnuFrame  # noqa: E402

P = N.NAVGRID_DEFAULTS


class MapCheckTest(unittest.TestCase):
    def setUp(self):
        self.root = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.root)

    def version(self, w, perimeter=None, **meta):
        """<root>/v0001 with the products map_check reads, from a world of 100 x 50 m (two product tiles)."""
        vdir = os.path.join(self.root, "v0001")
        pdir = os.path.join(vdir, "products")
        w.L["reasons"] = np.where(w.L["cls"] == T.LETHAL, T.R_OBSTACLE, 0).astype(np.uint16)
        w.build(perimeter=perimeter)
        for k in ("elevation", "traversability", "path_graph", "costmap", "web"):
            os.makedirs(os.path.join(pdir, k))
        tiles = []
        for ix in range(2):
            fn = "trav_%d_0.npz" % ix
            np.savez(os.path.join(pdir, "traversability", fn), **{
                k: w.L[k][:, 250 * ix:250 * (ix + 1)] for k in ("cls", "reasons")})
            tiles.append({"file": fn, "ix": ix, "iy": 0})
        with open(os.path.join(pdir, "traversability", "index.yaml"), "w") as f:
            yaml.safe_dump({"res_m": 0.2, "tile_m": 50.0, "tile_cells": 250, "tiles": tiles, "layers": {
                k: {"dtype": PRD.TRAV_LAYERS[k][0]} for k in ("cls", "reasons")}}, f)
        with open(os.path.join(vdir, "georef.yaml"), "w") as f:
            yaml.safe_dump(GEO, f)
        N.write(os.path.join(pdir, "navgrid"), w.grid, w.out, dict({
            "format": N.FORMAT, "map_version": "v0001", "georef": GEO["enu_origin"], "known_min": P["known_min"],
            "use_min": P["use_min"], "perimeter": {"limit": bool(perimeter), "margin_m": 1.5, "source": "test"}}, **meta))
        for f in MC.REQUIRED:
            if not os.path.exists(os.path.join(vdir, f)):
                open(os.path.join(vdir, f), "w").close()

    def check(self):
        with contextlib.redirect_stdout(io.StringIO()):
            rep, _ = MC.run(self.root, "v0001")
        self.rep = rep
        return rep

    def level(self, section, text=""):
        got = [q["level"] for q in self.rep.items if q["section"] == section and text in q["msg"]]
        self.assertTrue(got, "no finding %s «%s» in %s" % (section, text, [q["msg"] for q in self.rep.items]))
        return got[0]

    def test_one_piece(self):
        self.version(World(w=100, h=50).drive([(2, 12), (98, 12)]).drive([(50, 12), (50, 45)], t0=1e4))
        self.assertEqual(self.check().count("ERROR") + self.rep.count("WARN"), 0)
        self.assertEqual(self.level("driven", "ONE piece"), "OK")

    def test_pieces_and_why(self):
        w = World(w=100, h=50).drive([(2, 12), (46, 12)]).drive([(54, 12), (98, 12)], t0=1e4)
        w.lethal(np.abs(w.X - 50) < 0.5)
        self.version(w)
        self.check()
        self.assertEqual(self.level("driven", "in 2 pieces"), "WARN")
        q = self.rep.extra["apart"][0]
        self.assertIn("obstacle", q["between"])
        self.assertTrue(abs(q["at"][0] - 50) < 3 and abs(q["main_at"][0] - 50) < 3 and q["gap_m"] < 3, q)

    def test_limits_that_cut(self):
        """The robot went out of the campus and came back in: information, and the two places it joined, a warning."""
        w = World(w=100, h=50).drive([(5, 10), (20, 10), (20, 40), (80, 40), (80, 10), (95, 10)])
        w.lethal((np.abs(w.X - 50) < 1) & (w.Y < 35))
        ring = [np.array([[0, 0], [100, 0], [100, 30], [0, 30]], float)]
        self.version(w, perimeter=ring)
        self.check()
        self.assertEqual(self.level("navgrid", "driven ground outside"), "INFO")
        self.assertEqual(self.level("driven", "OUTSIDE the perimeter"), "WARN")
        self.assertTrue(self.rep.extra["apart"][0]["joined_outside"])
        self.assertEqual(self.rep.count("ERROR"), 0)

    def test_narrow_place(self):
        w = World(w=100, h=50).drive([(2, 12), (98, 12)])
        w.lethal((np.abs(w.X - 60) < 1) & (np.abs(w.Y - 12) > 0.35))
        self.version(w)
        self.check()
        q = self.rep.extra["narrow"]
        self.assertEqual(len(q), 1)
        self.assertTrue(56 < q[0]["at"][0] < 64, q)

    def test_points_and_routes(self):
        w = World(w=100, h=50).drive([(2, 12), (40, 12)])
        w.lethal(np.abs(w.Y - 30) < 0.5)
        ann = os.path.join(self.root, "annotations", "reference_routes")
        os.makedirs(ann)
        enu = EnuFrame.from_dict(GEO["enu_origin"])
        for name, xy in (("near", [(5, 12), (30, 14)]), ("seen", [(5, 12), (90, 12)]), ("behind", [(5, 12), (20, 49)])):
            lat, lon, _ = enu.to_geodetic(np.c_[np.array(xy, float), np.zeros(2)])
            with open(os.path.join(ann, name + ".geojson"), "w") as f:
                json.dump({"type": "Feature", "properties": {}, "geometry": {
                    "type": "LineString", "coordinates": [[float(a), float(b)] for a, b in zip(lon, lat)]}}, f)
        self.version(w)
        self.check()
        self.assertEqual([self.level("refroutes", n + ".geojson") for n in ("near", "seen", "behind")],
                         ["OK", "WARN", "ERROR"])

    def test_wrong_version(self):
        self.version(World(w=100, h=50).drive([(2, 12), (98, 12)]), map_version="v0002")
        self.assertEqual(self.check().count("ERROR"), 1)


if __name__ == "__main__":
    unittest.main()
