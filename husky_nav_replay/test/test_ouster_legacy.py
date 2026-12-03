"""Unit tests of the replay decoder core (no ROS): python -m pytest test/  or  python -m unittest discover test
The SDK cases are skipped when ouster-sdk is not importable; the fixture case when the fixture is not on this PC."""
import math
import os
import struct
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src"))
sys.path.insert(0, HERE)
import synthetic as S  # noqa: E402
from husky_nav_replay import ouster_legacy as ol  # noqa: E402
from husky_nav_replay.decoder import OusterDecoder  # noqa: E402

FIXTURE = os.environ.get("HUSKY_REPLAY_FIXTURE",
                         os.path.join(os.environ.get("NAV_DEV_OUT", "/nonexistent"),
                                      "replay/validate_16h40m/fixture_packets.npz"))


def sdk_available():
    try:
        from husky_nav_replay.decoder import load_sdk
        load_sdk()
        return True
    except ImportError:
        return False


def decode_all(dec, packets):
    out = []
    for p in packets:
        s = dec.add_lidar_packet(p)
        if s is not None:
            out.append(s)
    return out


class TestLayout(unittest.TestCase):
    def test_point_struct_matches_ouster_ros_052(self):
        self.assertEqual(ol.POINT_DTYPE.itemsize, 48)
        expect = {"x": 0, "y": 4, "z": 8, "intensity": 16, "t": 20, "reflectivity": 24, "ring": 26, "ambient": 28,
                  "range": 32}
        for name, off, dt, cnt in ol.POINT_FIELDS:
            self.assertEqual(off, expect[name])
            self.assertEqual(ol.POINT_DTYPE.fields[name][1], off)
            self.assertEqual(cnt, 1)
        types = dict((n, d) for n, _, d, _ in ol.POINT_FIELDS)
        self.assertEqual((types["t"], types["reflectivity"], types["ring"], types["ambient"], types["range"]),
                         (6, 4, 2, 4, 6))
        self.assertEqual([f[0] for f in ol.POINT_FIELDS],
                         ["x", "y", "z", "intensity", "t", "reflectivity", "ring", "ambient", "range"])


class TestLut(unittest.TestCase):
    def setUp(self):
        self.meta = ol.SensorMeta(S.metadata())
        self.lut = ol.make_xyz_lut(self.meta)

    def test_pixel_against_closed_form(self):
        """Ouster sensor docs: x = (r - n) cos(enc + az) cos(alt) + n cos(enc), y likewise, z = (r - n) sin(alt),
        in the lidar frame; then os_lidar -> os_sensor = 180 deg yaw + 36.18 mm up (this metadata)."""
        m = self.meta
        n = m.beam_origin_mm
        for u, v, r in ((0, 0, 10000), (64, 300, 2500), (127, 1023, 55555), (5, 512, 1000)):
            enc = 2 * math.pi * (1 - v / float(m.w))
            az = -math.radians(m.azimuth_deg[u])
            alt = math.radians(m.altitude_deg[u])
            xl = (r - n) * math.cos(enc + az) * math.cos(alt) + n * math.cos(enc)
            yl = (r - n) * math.sin(enc + az) * math.cos(alt) + n * math.sin(enc)
            zl = (r - n) * math.sin(alt)
            exp = np.array([-xl, -yl, zl + 36.18]) * 1e-3
            got = ol.cartesian(np.array([r]), (self.lut[0][u * m.w + v:u * m.w + v + 1],
                                               self.lut[1][u * m.w + v:u * m.w + v + 1]))[0]
            np.testing.assert_allclose(got, exp, atol=1e-9)

    def test_zero_range_is_origin(self):
        rng = np.zeros(self.meta.h * self.meta.w, np.uint32)
        self.assertEqual(np.abs(ol.cartesian(rng, self.lut)).max(), 0.0)

    def test_matches_sdk_lut(self):
        if not sdk_available():
            self.skipTest("ouster-sdk not importable")
        from husky_nav_replay.decoder import load_sdk
        sdk, _ = load_sdk()
        info = sdk.SensorInfo(S.metadata())
        rng = np.random.RandomState(1).randint(0, 100000, size=(self.meta.h, self.meta.w)).astype(np.uint32)
        try:
            lut = sdk.XYZLut(info)
        except TypeError:
            lut = sdk.XYZLut(info, False)
        xyz_sdk = np.asarray(lut(rng)).reshape(-1, 3)
        xyz = ol.cartesian(rng, self.lut)
        self.assertLess(np.abs(xyz_sdk - xyz).max(), 1e-6)


class TestBatching(unittest.TestCase):
    def setUp(self):
        self.mj = S.metadata(w=256, h=16, cpp=16)  # small frames, same code paths
        self.meta = ol.SensorMeta(self.mj)

    def test_complete_frame_and_stamp(self):
        t0 = 1796054310 * 10 ** 9 + 123
        pk = S.frame_packets(10, t0, w=256, h=16) + S.frame_packets(11, t0 + 10 ** 8, w=256, h=16)[:1]
        scans = decode_all(OusterDecoder(self.mj, "numpy"), pk)
        self.assertEqual(len(scans), 1)  # frame 10 completes on the first packet of frame 11
        s = scans[0]
        stamp, pts = ol.scan_to_points(s.range, s.signal, s.reflectivity, s.near_ir, s.timestamp,
                                       ol.make_xyz_lut(self.meta))
        self.assertEqual(stamp, t0)
        self.assertEqual(pts.shape, (256 * 16,))
        t = pts["t"].reshape(16, 256)
        self.assertTrue(np.all(t[0] == t[5]))
        self.assertEqual(int(t[0, 0]), 0)
        self.assertTrue(np.all(np.diff(t[0].astype(np.int64)) > 0))
        self.assertEqual(list(pts["ring"].reshape(16, 256)[:, 0]), list(range(16)))
        self.assertLessEqual(int(s.range.max()), 0xFFFFF)  # 20-bit legacy range
        self.assertTrue(np.all(pts["w"] == 1.0))

    def test_missing_packet_invalid_column_and_wrap(self):
        t0 = 10 ** 18
        pk = S.frame_packets(3, t0, w=256, h=16, skip_packets=(0, 5), invalid_cols=(100,)) + \
            S.frame_packets(4, t0 + 10 ** 8, w=256, h=16)[:1]
        s = decode_all(OusterDecoder(self.mj, "numpy"), pk)[0]
        self.assertTrue(np.all(s.timestamp[0:16] == 0) and np.all(s.range[:, 80:96] == 0))
        self.assertEqual(int(s.timestamp[100]), 0)
        stamp, pts = ol.scan_to_points(s.range, s.signal, s.reflectivity, s.near_ir, s.timestamp,
                                       ol.make_xyz_lut(self.meta))
        self.assertEqual(stamp, int(s.timestamp[16]))  # first non-zero column
        t = pts["t"].reshape(16, 256)[0]
        self.assertEqual(int(t[16]), 0)
        self.assertEqual(int(t[0]), (0 - stamp) & 0xFFFFFFFF)  # uint32 wrap of a negative difference, as in C++
        self.assertTrue(np.all(pts["x"].reshape(16, 256)[:, 80:96] == 0))

    def test_reordered_packet_from_previous_frame_is_dropped(self):
        t0 = 10 ** 18
        f5 = S.frame_packets(5, t0, w=256, h=16)
        f6 = S.frame_packets(6, t0 + 10 ** 8, w=256, h=16)
        late = f5[3]
        dec = OusterDecoder(self.mj, "numpy")
        scans = decode_all(dec, f5 + f6[:2] + [late] + f6[2:] + S.frame_packets(7, t0 + 2 * 10 ** 8, w=256, h=16)[:1])
        self.assertEqual([s.frame_id for s in scans], [5, 6])
        ref = decode_all(OusterDecoder(self.mj, "numpy"), f6 + S.frame_packets(7, t0 + 2 * 10 ** 8, w=256, h=16)[:1])
        self.assertTrue(np.array_equal(scans[1].range, ref[0].range))

    def test_sdk_backend_equals_reference(self):
        if not sdk_available():
            self.skipTest("ouster-sdk not importable")
        mj = S.metadata()  # the real 1024x128 geometry
        t0 = 10 ** 18
        pk = (S.frame_packets(1, t0, skip_packets=(7,), invalid_cols=(300,)) + S.frame_packets(2, t0 + 10 ** 8) +
              S.frame_packets(3, t0 + 2 * 10 ** 8)[:1])
        a = decode_all(OusterDecoder(mj, "numpy"), pk)
        b = decode_all(OusterDecoder(mj, "sdk"), pk)
        self.assertEqual([s.frame_id for s in a], [s.frame_id for s in b])
        for x, y in zip(a, b):
            for k in ("range", "signal", "near_ir", "timestamp"):
                self.assertTrue(np.array_equal(getattr(x, k).astype(np.int64), getattr(y, k).astype(np.int64)), k)
            # ouster-sdk >= 0.13 reads the LEGACY reflectivity as 8 bits (ouster_ros 0.5.2: 16 bits); real FW 2.1.2
            # data never sets the high byte (checked on the 2026-11-30 bags), the synthetic data does
            self.assertTrue(np.array_equal(x.reflectivity.astype(np.int64) & 0xFF, y.reflectivity.astype(np.int64) & 0xFF))


class TestImu(unittest.TestCase):
    def test_conversion_is_exact_double_math(self):
        buf = S.imu_packet(1796054310123456789, (0.1, -0.2, 1.0), (1.5, -2.0, 30.0))
        s = ol.imu_from_packet(buf)
        self.assertEqual(s.stamp_ns, 1796054310123456789)
        f = struct.unpack("<6f", struct.pack("<6f", 0.1, -0.2, 1.0, 1.5, -2.0, 30.0))
        self.assertEqual(s.accel, tuple(v * 9.80665 for v in f[:3]))
        self.assertEqual(s.gyro, tuple(v * math.pi / 180.0 for v in f[3:]))

    def test_sdk_imu_equals_reference(self):
        if not sdk_available():
            self.skipTest("ouster-sdk not importable")
        buf = S.imu_packet(1796054310123456789, (0.1, -0.2, 1.0), (1.5, -2.0, 30.0))
        a, b = OusterDecoder(S.metadata(), "numpy").imu(buf), OusterDecoder(S.metadata(), "sdk").imu(buf)
        self.assertEqual((a.stamp_ns, a.accel, a.gyro), (b.stamp_ns, b.accel, b.gyro))

    def test_static_transforms(self):
        m = ol.SensorMeta(S.metadata())
        xyz, q = ol.transform_to_xyz_quat(m.lidar_to_sensor)
        np.testing.assert_allclose(xyz, (0, 0, 0.03618), atol=1e-12)
        np.testing.assert_allclose(q, (0, 0, 1, 0), atol=1e-12)  # 180 deg yaw
        xyz, q = ol.transform_to_xyz_quat(m.imu_to_sensor)
        np.testing.assert_allclose(xyz, (0.006253, -0.011775, 0.007645), atol=1e-12)
        np.testing.assert_allclose(q, (0, 0, 0, 1), atol=1e-12)


class TestRecordedFixture(unittest.TestCase):
    """3 s of real packets (2026-11-30 16h40m bag) + the robot's decoded /ouster/imu (validate_offline.py)."""

    def setUp(self):
        if not os.path.exists(FIXTURE):
            self.skipTest("fixture not on this PC: " + FIXTURE)
        self.f = np.load(FIXTURE)

    def test_imu_bit_identical_to_robot(self):
        dec = OusterDecoder(str(self.f["metadata"]), "numpy")
        rec = dict(zip(self.f["imu_rec_stamp"].tolist(), map(tuple, self.f["imu_rec"])))
        n = 0
        for b in self.f["imu"]:
            s = dec.imu(b.tobytes())
            if s.stamp_ns in rec:
                self.assertEqual(s.accel + s.gyro, rec[s.stamp_ns])
                n += 1
        self.assertGreater(n, 250)

    def test_real_clouds(self):
        dec = OusterDecoder(str(self.f["metadata"]), "numpy")
        stamps = []
        for b in self.f["lidar"]:
            s = dec.add_lidar_packet(b.tobytes())
            if s is None:
                continue
            stamp, pts = dec.scan_to_points(s)
            stamps.append(stamp)
            t = pts["t"].reshape(128, 1024)[0]
            if np.all(s.timestamp > 0):
                self.assertEqual(int(t[0]), 0)
                self.assertTrue(np.all(np.diff(t.astype(np.int64)) > 0))
                self.assertTrue(95e6 < t[-1] < 101e6)
        d = np.diff(stamps)[1:] / 1e6  # the bag starts mid-frame: the first scan is partial (stamped mid-frame)
        self.assertTrue(np.all(np.abs(d - 100.0) < 2.0), d)


if __name__ == "__main__":
    unittest.main()
