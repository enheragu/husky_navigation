"""Fine-map zones: MapVersion fine tiles / zones and the tracking target modes (no ROS).

  python -m unittest discover -s lidar_localization/test -p 'test_fine.py'
"""
import os
import shutil
import sys
import tempfile
import types
import unittest

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
for p in ("../src", "../../map_session_logger/src", "../../umh_map_builder/src"):
    sys.path.insert(0, os.path.join(HERE, p))

from lidar_localization.localizer import LOC_DEFAULTS, Localizer  # noqa: E402
from lidar_localization.maps import MapVersion  # noqa: E402
from umh_map_builder.mapgen import write_pcd  # noqa: E402


def grid_pts(x0, x1, y0, y1, z, step):
    x, y = np.meshgrid(np.arange(x0, x1, step), np.arange(y0, y1, step))
    return np.c_[x.ravel(), y.ravel(), np.full(x.size, z)].astype(np.float32)


def make_version(root, fine=True, zones=True):
    v = os.path.join(root, "v0001")
    for d in ("graph", "tiles", "tiles_fine", "products"):
        os.makedirs(os.path.join(v, d))
    with open(os.path.join(v, "manifest.yaml"), "w") as f:
        yaml.safe_dump({"sessions": [{"name": "s", "path": "/none", "fingerprint": "x"}]}, f)
    with open(os.path.join(v, "georef.yaml"), "w") as f:
        yaml.safe_dump({"enu_origin": {"lat0_deg": 38.27, "lon0_deg": -0.69, "alt0_m": 100.0}}, f)
    T = np.tile(np.eye(4), (5, 1, 1))
    T[:, 0, 3] = np.arange(5) * 10.0
    np.save(os.path.join(v, "graph", "poses_s.npy"), T)
    coarse = np.concatenate([grid_pts(-20, 70, -20, 20, -1.0, 0.4), grid_pts(-20, 70, 3.0, 3.2, 0.5, 0.4)])
    fine_p = grid_pts(-5, 15, -5, 5, -1.0, 0.1)
    for sub, P, fields in (("tiles", coarse, ("x", "y", "z")), ("tiles_fine", fine_p, ("x", "y", "z"))):
        files = []
        tix = np.floor(P[:, :2] / 50.0).astype(int)
        for t in sorted(set(map(tuple, tix.tolist()))):
            m = (tix[:, 0] == t[0]) & (tix[:, 1] == t[1])
            fn = "tile_%d_%d.pcd" % t
            write_pcd(os.path.join(v, sub, fn), [(n, P[m, k]) for k, n in enumerate(fields)] +
                      [("count", np.ones(int(m.sum()), np.uint16))])
            files.append({"file": fn, "ix": int(t[0]), "iy": int(t[1]), "points": int(m.sum())})
        if sub == "tiles" or fine:
            with open(os.path.join(v, sub, "index.yaml"), "w") as f:
                yaml.safe_dump({"tile_m": 50.0, "voxel_m": 0.1, "tiles": files}, f)
    if zones:
        with open(os.path.join(v, "products", "zones.yaml"), "w") as f:
            yaml.safe_dump({"frame": "map", "zones": [{"name": "lab", "kind": "home", "center": [5.0, 0.0],
                                                       "radius_m": 10.0}]}, f)
    return v


class FineTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp)

    def test_map_fine_and_zones(self):
        make_version(self.tmp)
        m = MapVersion(self.tmp, "v0001", log=lambda s: None)
        self.assertGreater(m.load_fine(log=lambda s: None), 15000)
        near = m.points_near([5.0, 0.0], 3.0, fine=True)
        self.assertGreater(len(near), 2000)
        ring = m.points_near([5.0, 0.0], 30.0, exclude_radius=10.0)
        self.assertTrue(np.all(np.hypot(ring[:, 0] - 5.0, ring[:, 1]) > 10.0))
        self.assertTrue(m.in_zone([6.0, 1.0]))
        self.assertFalse(m.in_zone([40.0, 0.0]))

    def test_target_modes(self):
        make_version(self.tmp)
        m = MapVersion(self.tmp, "v0001", log=lambda s: None)
        p = dict(LOC_DEFAULTS, fine_enable=True)
        stub = types.SimpleNamespace(p=p, map=m, log=lambda s: None, target=None, target_mode="coarse")
        stub._zone_mode = types.MethodType(Localizer._zone_mode, stub)
        self.assertEqual(stub._zone_mode(np.array([5.0, 0.0])), "fine")
        self.assertEqual(stub._zone_mode(np.array([60.0, 0.0])), "coarse")
        tgt, c = Localizer._track_target(stub, np.array([5.0, 0.0]))
        self.assertEqual(stub.target_mode, "fine")
        self.assertIsNotNone(tgt)
        tgt2, _ = Localizer._track_target(stub, np.array([60.0, 0.0]))
        self.assertEqual(stub.target_mode, "coarse")
        self.assertLess(len(tgt2.pts), len(tgt.pts))
        p2 = dict(LOC_DEFAULTS, zone_dense_target=True)
        stub2 = types.SimpleNamespace(p=p2, map=m, log=lambda s: None, target=None, target_mode="coarse")
        stub2._zone_mode = types.MethodType(Localizer._zone_mode, stub2)
        self.assertEqual(stub2._zone_mode(np.array([5.0, 0.0])), "dense")
        # defaults: always coarse
        stub3 = types.SimpleNamespace(p=dict(LOC_DEFAULTS), map=m, log=lambda s: None, target=None, target_mode="coarse")
        stub3._zone_mode = types.MethodType(Localizer._zone_mode, stub3)
        Localizer._track_target(stub3, np.array([5.0, 0.0]))
        self.assertEqual(stub3.target_mode, "coarse")

    def test_no_fine_tiles(self):
        make_version(self.tmp, fine=False, zones=False)
        m = MapVersion(self.tmp, "v0001", log=lambda s: None)
        self.assertEqual(m.load_fine(log=lambda s: None), 0)
        self.assertFalse(m.in_zone([5.0, 0.0]))
        stub = types.SimpleNamespace(p=dict(LOC_DEFAULTS, fine_enable=True), map=m, log=lambda s: None)
        self.assertEqual(Localizer._zone_mode(stub, np.array([5.0, 0.0])), "coarse")


if __name__ == "__main__":
    unittest.main()
