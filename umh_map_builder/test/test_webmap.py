"""Web map of a map version (webmap.py): tile maths, palettes, XYZ tiles, small graph GeoJSON and the offline OSM layer
(coverage by the graph, building goals). stdlib unittest; Python 3.8 and 3.12; needs numpy, scipy, Pillow.

  python -m unittest discover -s umh_map_builder/test -p 'test_webmap.py'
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

from umh_map_builder import traversability as T  # noqa: E402
from umh_map_builder import webmap as W  # noqa: E402
from umh_map_builder.elevation import GridSpec  # noqa: E402
from umh_map_builder.geodesy import EnuFrame  # noqa: E402

ENU = EnuFrame(38.27674, -0.69018, 143.0)


def ll(xy):
    lat, lon, _ = ENU.to_geodetic(np.c_[np.asarray(xy, float), np.zeros(len(xy))])
    return lat, lon


def graph():
    """Two edges along y = 0 (x 0..40 driven, x 40..80 inferred)."""
    def pts(a, b):
        x = np.linspace(a, b, 41)
        return np.c_[x, np.zeros_like(x), np.zeros_like(x)]
    return {"edges": [{"id": 1, "u": 0, "v": 1, "points": pts(0, 40), "driven": True, "length_m": 40.0,
                       "width_p10_m": 3.0, "surface": "paved"},
                      {"id": 2, "u": 1, "v": 2, "points": pts(40, 80), "driven": False, "length_m": 40.0,
                       "width_p10_m": 2.0, "surface": "unpaved"}], "nodes": []}


def way(wid, xy, tags):
    lat, lon = ll(xy)
    return {"type": "way", "id": wid, "tags": tags, "geometry": [{"lat": float(a), "lon": float(b)}
                                                                 for a, b in zip(lat, lon)]}


class TestWebMap(unittest.TestCase):
    def test_tile_maths(self):
        lon, lat = -0.69018, 38.27674
        for z in (16, 19):
            x, y = W.lonlat_to_tile(lon, lat, z)
            LON, LAT = W.tile_pixel_lonlat(z, int(x), int(y))
            # the pixel containing the point has the point within half a pixel of its centre
            px, py = int((x % 1) * 256), int((y % 1) * 256)
            e = ENU.to_enu(LAT[py, px], LON[py, px], 143.0)
            self.assertLess(np.hypot(e[0], e[1]), W.metres_per_pixel(lat, z))
        self.assertAlmostEqual(W.metres_per_pixel(38.27674, 19), 0.234, places=3)

    def test_indices_and_tiles(self):
        g = GridSpec(-20.0, -20.0, 0.2, 200, 200)
        cls = np.full(g.shape, T.UNKNOWN, np.uint8)
        reasons = np.zeros(g.shape, np.uint16)
        surf = np.zeros(g.shape, np.uint8)
        cls[90:110, :] = T.FREE                                   # an east-west paved path
        surf[90:110, :] = T.SURF_PAVED
        cls[100, 100] = T.LETHAL                                  # a trunk on it
        reasons[100, 100] = T.R_OBSTACLE
        cls[50:60, 50:60] = T.LETHAL
        reasons[50:60, 50:60] = T.R_NONPAVED
        b = W.base_index(cls, reasons, surf)
        t = W.trav_index(cls, reasons)
        self.assertEqual((b[95, 10], b[100, 100], b[55, 55], b[0, 0]), (1, 6, 4, 0))
        self.assertEqual((t[95, 10], t[100, 100], t[55, 55], t[0, 0]), (1, 6, 3, 0))
        tmp = tempfile.mkdtemp()
        try:
            counts = W.write_tiles(tmp, g, b, ENU, W.BASE_PALETTE, [17, 19], log=lambda m: None)
            self.assertGreater(counts[19], 0)
            from PIL import Image
            z19 = os.path.join(tmp, "19")
            files = [os.path.join(z19, x, f) for x in os.listdir(z19) for f in os.listdir(os.path.join(z19, x))]
            self.assertEqual(len(files), counts[19])
            im = Image.open(files[0])
            self.assertEqual((im.mode, im.size), ("P", (256, 256)))
            self.assertIn("transparency", im.info)
            # the trunk survives zooming out (priority max inside a pixel)
            x, y = W.lonlat_to_tile(*ll([[0.1, 0.1]])[::-1], 17)
            tile = np.array(Image.open(os.path.join(tmp, "17", str(int(x[0])), "%d.png" % int(y[0]))))
            self.assertIn(6, np.unique(tile))
        finally:
            shutil.rmtree(tmp)

    def test_shrink_of_a_scale_keeps_the_area(self):
        a = np.zeros((300, 300), np.uint8)
        a[:, 100:110] = 100                                       # a 2 m path
        a[:, 200:240] = 80                                        # a wider one ...
        a[:, 218:224] = 0                                         # ... with 1.2 m in the middle where it cannot go
        for k in (2, 5, 9):
            m = W.shrink(a, k, mean=True)
            self.assertAlmostEqual((m > 0).mean() / (a > 0).mean(), 1.0, delta=0.08)
            self.assertEqual(sorted(np.unique(m)), [0, 80, 100])
        self.assertGreater((W.shrink(a, 9) > 0).mean() / (a > 0).mean(), 1.3)          # classes: the highest wins
        self.assertTrue((W.shrink(a, 5, mean=True)[150, 220:222] == 0).all())          # the gap stays open
        self.assertIs(W.shrink(a, 1, mean=True), a)

    def test_graph_and_osm(self):
        G = graph()
        gj = W.graph_geojson(G, ENU, "vTEST", 0.1)
        self.assertEqual([f["properties"]["driven"] for f in gj["features"]], [True, False])
        self.assertEqual(len(gj["features"][0]["geometry"]["coordinates"]), 2)   # a straight line: 2 points
        osm = {"elements": [
            way(10, [[0, 1], [38, 1]], {"highway": "footway", "name": "Paseo"}),           # on the driven edge
            way(11, [[42, 1], [78, 1]], {"highway": "footway"}),                          # on the inferred edge
            way(12, [[0, 60], [40, 60]], {"highway": "steps"}),                           # not in our graph
            way(13, [[10, 5], [20, 5], [20, 15], [10, 15], [10, 5]], {"building": "yes", "name": "Quorum V"}),
            way(14, [[10, 300], [20, 300], [20, 310], [10, 310], [10, 300]], {"building": "university",
                                                                              "name": "Lejos"}),
            way(15, [[0, -30], [30, -30], [30, -20], [0, -20], [0, -30]], {"leisure": "garden"}),
            way(16, [[0, 0], [1, 1]], {"shop": "kiosk"}),                                 # not drawn
        ]}
        o = W.osm_geojson(osm, ENU, W.Ground.from_graph(G))
        f = {x["properties"]["osm_id"]: x["properties"] for x in o["features"]}
        self.assertNotIn(16, f)
        self.assertEqual((f[10]["driven_cover"], f[10]["graph_cover"]), (1.0, 1.0))
        self.assertLess(f[11]["driven_cover"], 0.1)              # only its end near the driven edge
        self.assertEqual(f[11]["graph_cover"], 1.0)
        self.assertEqual(f[12]["graph_cover"], 0.0)
        goal = f[13]["goal"]
        self.assertTrue(goal["reachable"])
        self.assertAlmostEqual(goal["dist_m"], 5.0, delta=0.3)     # building 5 m north of the driven edge
        self.assertEqual(goal["edge"], 1)
        self.assertFalse(goal["allow_inferred"])
        self.assertTrue(10 <= goal["x"] <= 20)
        self.assertFalse(f[14]["goal"]["reachable"])
        self.assertEqual(f[15]["kind"], "green")
        kinds = [x["properties"]["kind"] for x in o["features"]]
        self.assertEqual(kinds, sorted(kinds, key=lambda k: ["green", "building", "way"].index(k)))
        self.assertIn("OpenStreetMap", o["attribution"])
        json.dumps(o)

    def test_osm_entrances(self):
        """Entrance nodes become Point features with the building whose outline they are on."""
        def node(i, xy, tags):
            lat, lon = ll([xy])
            return {"type": "node", "id": i, "lat": float(lat[0]), "lon": float(lon[0]), "tags": tags}
        osm = {"elements": [
            way(13, [[10, 5], [20, 5], [20, 15], [10, 15], [10, 5]], {"building": "yes", "name": "Quorum V"}),
            node(100, [15, 5], {"entrance": "main", "automatic_door": "yes"}),         # on the outline
            node(101, [40, 40], {"entrance": "yes"}),                                   # no building near
            node(102, [15, 10], {"amenity": "bench"}),                                  # not an entrance
        ]}
        o = W.osm_geojson(osm, ENU, W.Ground.from_graph(graph()))
        f = {x["properties"]["osm_id"]: x for x in o["features"]}
        self.assertNotIn(102, f)
        self.assertEqual(f[100]["geometry"]["type"], "Point")
        self.assertEqual((f[100]["properties"]["building"], f[100]["properties"]["entrance"],
                          f[100]["properties"]["automatic_door"]), (13, "main", "yes"))
        self.assertIsNone(f[101]["properties"]["building"])
        self.assertEqual(o["features"][-1]["properties"]["kind"], "entrance")


if __name__ == "__main__":
    unittest.main()
