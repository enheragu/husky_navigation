"""Map annotations (annotations.py): keyframe anchors, re-projection onto another map version (deformed / re-anchored),
lat/lon fallback, merge of two copies by id (newest edit wins, tombstones), atomic save. stdlib unittest; Python 3.8
and 3.12; numpy.

  python -m unittest discover -s umh_map_builder/test -p 'test_annotations.py'
"""
import math
import os
import shutil
import sys
import tempfile
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src"))

from umh_map_builder import annotations as A  # noqa: E402
from umh_map_builder.geodesy import EnuFrame  # noqa: E402

ENU = EnuFrame(38.27674, -0.69018, 143.0)
MAP_ROOT = os.environ.get("NAV_MAP_ROOT", "/nonexistent")   # dev/dev_env.sh


def write_tum(vdir, session, stamps, xy, yaw):
    os.makedirs(os.path.join(vdir, "trajectories"), exist_ok=True)
    with open(os.path.join(vdir, "trajectories", session + ".tum"), "w") as f:
        f.write("# stamp x y z qx qy qz qw\n")
        for t, (x, y), a in zip(stamps, xy, yaw):
            f.write("%.6f %.4f %.4f 0 0 0 %.8f %.8f\n" % (t, x, y, math.sin(a / 2), math.cos(a / 2)))


def rot(a):
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


class TestAnnotations(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp)

    def versions(self):
        """Version A: two sessions driving along x; version B: the same keyframes, the whole map rotated 2 deg and
        shifted (2.5, -1.0) m (a re-anchoring) plus a local bend near x = 50 (loop-closure deformation)."""
        t = np.arange(0, 100.0)
        xy1 = np.c_[t, np.zeros_like(t)]
        xy2 = np.c_[t[::-1], np.full_like(t, 4.0)]
        yaw1, yaw2 = np.zeros_like(t), np.full_like(t, math.pi)
        va, vb = os.path.join(self.tmp, "v0001"), os.path.join(self.tmp, "v0002")
        write_tum(va, "s1", 1000 + t, xy1, yaw1)
        write_tum(va, "s2", 5000 + t, xy2, yaw2)
        R, sh = rot(math.radians(2.0)), np.array([2.5, -1.0])

        def warp(P):
            Q = P @ R.T + sh
            Q[:, 1] += 0.8 * np.exp(-((P[:, 0] - 50.0) / 10.0) ** 2)
            return Q
        write_tum(vb, "s1", 1000 + t, warp(xy1), yaw1 + math.radians(2.0))
        write_tum(vb, "s2", 5000 + t, warp(xy2), yaw2 + math.radians(2.0))
        return va, vb, warp

    def test_anchor_and_reproject(self):
        va, vb, warp = self.versions()
        ka, kb = A.keyframes(va), A.keyframes(vb)
        self.assertEqual(sorted(ka), ["s1", "s2"])
        p = np.array([50.3, 2.0])                                  # between the two passes, near the bend
        an = A.anchor(p, ka)
        self.assertEqual([a["session"] for a in an], sorted(["s1", "s2"], key=lambda s: [a["dist_m"] for a in an]))
        self.assertTrue(all(a["dist_m"] < 2.1 for a in an))
        poi = {"id": "p1", "lat": 0.0, "lon": 0.0, "map_version": "v0001", "x": p[0], "y": p[1], "anchors": an}
        same = A.reproject(poi, ka)
        self.assertAlmostEqual(same["x"], p[0], places=2)
        self.assertAlmostEqual(same["y"], p[1], places=2)
        r = A.reproject(poi, kb, ENU)
        self.assertEqual((r["how"], r["n"]), ("keyframes", 2))
        truth = warp(p[None])[0]
        self.assertLess(math.hypot(r["x"] - truth[0], r["y"] - truth[1]), 0.15)   # follows shift, rotation and bend
        self.assertAlmostEqual(r["dyaw_deg"], 2.0, places=3)
        # lat/lon only (the anchors' sessions are not in the target version)
        lat, lon, _ = ENU.to_geodetic(np.array([[10.0, 20.0, 0.0]]))
        r = A.reproject({"lat": float(lat[0]), "lon": float(lon[0]), "anchors": [{"session": "other", "stamp": 1.0,
                                                                                  "dx": 0, "dy": 0}]}, kb, ENU)
        self.assertEqual(r["how"], "latlon")
        self.assertAlmostEqual(r["x"], 10.0, places=2)
        self.assertEqual(A.anchor([500.0, 500.0], ka), [])          # nothing driven near: no anchor

    def test_merge_save(self):
        a = A.empty()
        a["pois"] = [{"id": "lab", "name": "Lab", "edited": "2026-12-02T10:00:00"},
                     {"id": "door", "name": "Puerta", "edited": "2026-12-02T10:00:00"}]
        b = A.empty()
        b["pois"] = [{"id": "lab", "name": "Lab (robot)", "edited": "2026-12-03T09:00:00"},
                     {"id": "door", "deleted": True, "edited": "2026-12-03T09:30:00"},
                     {"id": "new", "name": "Entrada", "edited": "2026-12-03T09:10:00"}]
        m = A.merge(a, b)
        by = {p["id"]: p for p in m["pois"]}
        self.assertEqual(by["lab"]["name"], "Lab (robot)")                    # newer edit wins
        self.assertTrue(by["door"]["deleted"])                                # the tombstone wins too
        self.assertEqual(A.merge(b, a), m)                                     # order does not matter
        path = os.path.join(self.tmp, "annotations", "pois.json")
        A.save(path, m)
        self.assertEqual(A.load(path), m)
        self.assertEqual(os.listdir(os.path.dirname(path)), ["pois.json"])    # no temporary file left
        self.assertEqual(A.load(os.path.join(self.tmp, "none.json")), A.empty())
        out = os.path.join(self.tmp, "m.json")
        A.save(os.path.join(self.tmp, "a.json"), a)
        A.save(os.path.join(self.tmp, "b.json"), b)
        self.assertEqual(A.main(["merge", os.path.join(self.tmp, "a.json"), os.path.join(self.tmp, "b.json"),
                                 "--out", out]), 0)
        self.assertEqual(A.load(out), m)

    @unittest.skipUnless(os.path.isdir(os.path.join(MAP_ROOT, "v0001", "trajectories")), "no UMH map")
    def test_real_versions(self):
        """The lab parking spot marked on v0002 lands on the same keyframe of v0001 (v0001 -> v0002 moved it 0.34 m)."""
        k1, k2 = A.keyframes(os.path.join(MAP_ROOT, "v0001")), A.keyframes(os.path.join(MAP_ROOT, "v0002"))
        s = "husky_a200_2026-11-30_16h58m_kiss"
        p2 = k2[s][1][0]
        poi = {"anchors": A.anchor(p2, k2)}
        r = A.reproject(poi, k1)
        self.assertEqual(r["how"], "keyframes")
        self.assertLess(math.hypot(r["x"] - k1[s][1][0][0], r["y"] - k1[s][1][0][1]), 0.05)


if __name__ == "__main__":
    unittest.main()
