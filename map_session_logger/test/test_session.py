"""Session format, recorder and PointCloud2 conversion tests (no ROS): python -m unittest discover -s map_session_logger/test"""
import collections
import os
import shutil
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

from map_session_logger import geometry as g  # noqa: E402
from map_session_logger.keyframes import GnssFix  # noqa: E402
from map_session_logger.pointcloud2 import cloud_to_arrays, xyz_of  # noqa: E402
from map_session_logger.recorder import SessionRecorder  # noqa: E402
from map_session_logger.sensor import ouster_metadata_digest, urdf_fixed_transform  # noqa: E402
from map_session_logger.session_format import (KEYFRAME_COLUMNS, Session, SessionWriter, decode_arrays,  # noqa: E402
                                               encode_arrays, read_csv_columns)


class FakeClock(object):
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def synthetic_scan(rng, n=3000):
    """Points on a box room 40 x 20 m around the sensor (scan frame)."""
    a = rng.uniform(-np.pi, np.pi, n)
    el = rng.uniform(-0.3, 0.3, n)
    d = np.c_[np.cos(el) * np.cos(a), np.cos(el) * np.sin(a), np.sin(el)]
    t = np.min(np.abs(np.c_[20 / np.maximum(np.abs(d[:, 0]), 1e-6), 10 / np.maximum(np.abs(d[:, 1]), 1e-6),
                            3 / np.maximum(np.abs(d[:, 2]), 1e-6)]), axis=1)
    return d * t[:, None]


class SessionFormatTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp)

    def test_arrays_roundtrip(self):
        arr = {"xyz": np.arange(30, dtype=np.int16).reshape(3, 10) - 15, "intensity": np.arange(10, dtype=np.uint16) * 1000,
               "rimg": np.arange(64 * 8, dtype=np.uint8).reshape(64, 8)}
        for codec in ("lzma", "zlib"):
            out = decode_arrays(encode_arrays(arr, codec))
            for k in arr:
                self.assertTrue(np.array_equal(out[k], arr[k]))
                self.assertEqual(out[k].dtype, arr[k].dtype)

    def _writer(self, clock):
        meta = {"session_id": "t", "scan": {"xyz_scale_m": 0.01}}
        return SessionWriter(os.path.join(self.tmp, "s"), meta, chunk_max_bytes=2000, fsync_interval_s=1.0, clock=clock)

    def _row(self, i):
        return {"kf_id": i, "stamp": 100.0 + i, "reason": "dist", "n_points": 5, "x": float(i), "y": 0.0, "z": 0.0,
                "qx": 0.0, "qy": 0.0, "qz": 0.0, "qw": 1.0, "path_m": float(i)}

    def test_writer_reader_and_chunk_rotation(self):
        clock = FakeClock()
        w = self._writer(clock)
        rng = np.random.default_rng(0)
        for i in range(10):
            clock.t += 0.5
            w.add_keyframe(self._row(i), {"xyz": rng.integers(-1000, 1000, (3, 200)).astype(np.int16)})
        w.close()
        s = Session(os.path.join(self.tmp, "s"), verify=True)
        self.assertEqual(len(s), 10)
        self.assertGreater(len(os.listdir(os.path.join(self.tmp, "s", "scans"))), 1)  # rotated
        self.assertEqual(s.load(3)["xyz"].shape, (200, 3))
        self.assertTrue(np.allclose(s.poses[4][:3, 3], [4, 0, 0]))
        self.assertTrue(s.meta["closed"])

    def test_crash_safety(self):
        clock = FakeClock()
        w = self._writer(clock)
        for i in range(6):
            clock.t += 0.6  # sync every second keyframe
            w.add_keyframe(self._row(i), {"xyz": np.zeros((3, 5), np.int16)})
        # simulate a crash: no close(); pending rows are lost, synced ones stay
        n_synced = len(read_csv_columns(os.path.join(self.tmp, "s", "keyframes.csv"))["kf_id"])
        self.assertGreaterEqual(n_synced, 4)
        with open(os.path.join(self.tmp, "s", "keyframes.csv"), "a") as f:
            f.write("99,123.0,dist,0,")  # torn last line
        # corrupt the last referenced record
        s = Session(os.path.join(self.tmp, "s"))
        self.assertEqual(len(s), n_synced)
        self.assertFalse(s.meta["closed"])
        last_chunk = int(s.kf["chunk"][-1])
        with open(os.path.join(self.tmp, "s", "scans", "chunk_%06d.bin" % last_chunk), "r+b") as f:
            f.seek(int(s.kf["offset"][-1]) + 30)
            f.write(b"\xff\xff\xff")
        s2 = Session(os.path.join(self.tmp, "s"), verify=True)
        self.assertEqual(len(s2), n_synced - 1)
        with self.assertRaises(IOError):
            s.load(len(s) - 1)

    def test_csv_columns(self):
        self.assertEqual(len(set(KEYFRAME_COLUMNS)), len(KEYFRAME_COLUMNS))

    def test_numpy_scalars_in_csv(self):
        from map_session_logger.session_format import _fmt
        self.assertEqual(_fmt(np.float64(1.5)), "1.5")
        self.assertEqual(_fmt(np.float32(0.25)), "0.25")
        self.assertEqual(_fmt(np.int64(3)), "3")
        self.assertEqual(_fmt(float("nan")), "")


class RecorderTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp)

    def test_straight_run(self):
        rng = np.random.default_rng(2)
        clock = FakeClock()
        meta = {"robot": "test", "frames": {"scan": "os_sensor"},
                "extrinsics": {"T_base_scan": [0.0, 0, 0.8, 0, 0, 0, 1], "gnss_antenna_in_base": [0.5, 0, 0.5]}}
        rec = SessionRecorder(self.tmp, meta, {"fsync_interval_s": 0.0}, clock=clock)
        t0 = 1.8e9
        n_scans = 0
        for k in range(200):  # 20 s at 10 Hz, 0.5 m/s straight along x
            t = t0 + k * 0.1
            clock.t = k * 0.1
            T = np.eye(4)
            T[0, 3] = 0.05 * k
            rec.add_odom(t, T)
            for j in range(10):
                rec.add_imu(t + j * 0.01, np.array([0.0, 0.0, 9.81]))
            if k % 10 == 3:
                rec.add_gnss(GnssFix(t, t + 0.05, 0, 1, 38.27 + k * 1e-6, -0.69, 100.0, [25.0, 0, 0, 0, 25.0, 0, 0, 0, 100.0], 2))
            if rec.wants_keyframe(t, T):
                rec.add_scan(t, T, synthetic_scan(rng), {"intensity": rng.uniform(0, 500, 3000),
                                                         "reflectivity": rng.uniform(0, 100, 3000)})
                n_scans += 1
        st = rec.status()                       # ~status of the node (GUI)
        self.assertEqual(st["path_m"], 9.0)
        self.assertEqual(st["keyframes"] + st["pending"], n_scans)
        self.assertTrue(st["session"].startswith("test_"))
        path = rec.close()
        s = Session(path, verify=True)
        self.assertEqual(len(s), n_scans)
        self.assertEqual(len(s), 10)  # 0, 1, ... 9 m
        self.assertTrue(np.allclose(np.diff(s.kf["path_m"]), 1.0))
        self.assertTrue(np.all(np.abs(s.kf["gnss_dt"]) <= 0.5 + 1e-6))
        self.assertTrue(np.allclose(s.kf["gnss_var_e"], 25.0))
        self.assertTrue(np.allclose(s.kf["acc_z"], 9.81))
        # novelty filter: later keyframes store fewer points than the first
        self.assertLess(s.kf["n_points"][5], s.kf["n_points"][0])
        d = s.load(0)
        self.assertEqual(d["rimg"].shape, (64, 360))
        self.assertEqual(d["xyz"].shape[1], 3)
        self.assertIn("intensity", d)
        self.assertIn("reflectivity", d)
        self.assertEqual(len(s.gnss()["stamp"]), 20)
        od = s.odometry()
        self.assertGreater(len(od), 90)  # 5 Hz decimation of a 10 Hz stream
        self.assertTrue(np.allclose(s.antenna_in_scan(), [0.5, 0, -0.3]))


Field = collections.namedtuple("Field", "name offset datatype count")


class Cloud(object):
    pass


class PointCloud2Test(unittest.TestCase):
    def test_parse(self):
        dt = np.dtype({"names": ["x", "y", "z", "intensity", "t", "reflectivity"],
                       "formats": ["<f4", "<f4", "<f4", "<f4", "<u4", "<u2"], "offsets": [0, 4, 8, 16, 20, 24], "itemsize": 32})
        a = np.zeros(4, dt)
        a["x"] = [1, 2, np.nan, 4]
        a["intensity"] = [10, 20, 30, 40]
        a["reflectivity"] = [1, 2, 3, 4]
        m = Cloud()
        m.fields = [Field("x", 0, 7, 1), Field("y", 4, 7, 1), Field("z", 8, 7, 1), Field("intensity", 16, 7, 1),
                    Field("t", 20, 6, 1), Field("reflectivity", 24, 4, 1)]
        m.point_step, m.height, m.width, m.row_step, m.is_bigendian = 32, 2, 2, 64, False
        m.data = a.tobytes()
        out = cloud_to_arrays(m, ["intensity", "reflectivity"])
        self.assertEqual(len(out["x"]), 3)
        self.assertNotIn("t", out)
        self.assertTrue(np.array_equal(out["reflectivity"], [1, 2, 4]))
        self.assertEqual(xyz_of(out).shape, (3, 3))


class SensorTest(unittest.TestCase):
    def test_digest_ignores_ports(self):
        a = '{"prod_sn": "1", "lidar_mode": "1024x10", "udp_port_lidar": 7502, "beam_altitude_angles": [1, 2]}'
        b = '{"prod_sn": "1", "lidar_mode": "1024x10", "udp_port_lidar": 7777, "beam_altitude_angles": [1, 2]}'
        da, db = ouster_metadata_digest(a), ouster_metadata_digest(b)
        self.assertEqual(da["calib_sha256"], db["calib_sha256"])
        self.assertNotEqual(da["metadata_sha256"], db["metadata_sha256"])

    def test_urdf_chain(self):
        urdf = """<robot name="r"><link name="base_link"/><link name="plate"/><link name="os_sensor"/>
        <joint name="a" type="fixed"><parent link="base_link"/><child link="plate"/><origin xyz="0.1 0 0.2" rpy="0 0 0"/></joint>
        <joint name="b" type="fixed"><parent link="plate"/><child link="os_sensor"/><origin xyz="0 0 0.5" rpy="0 0 1.5707963"/></joint>
        </robot>"""
        T = urdf_fixed_transform(urdf, "base_link", "os_sensor")
        self.assertTrue(np.allclose(T[:3, 3], [0.1, 0, 0.7]))
        self.assertAlmostEqual(float(g.yaw_of(T[:3, :3])), 1.5707963, places=6)


if __name__ == "__main__":
    unittest.main()
