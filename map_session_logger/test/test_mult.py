"""Multispectral capture sessions -> map sessions (mult.py, sparse_lo.py) on a synthetic capture folder (no ROS):
python -m unittest discover -s map_session_logger/test"""
import os
import shutil
import sys
import tempfile
import unittest

import numpy as np
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

from map_session_logger import geometry as g  # noqa: E402
from map_session_logger import mult  # noqa: E402
from map_session_logger.session_format import Session  # noqa: E402

FIELDS48 = [("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("intensity", 16, 7), ("t", 20, 6), ("reflectivity", 24, 4),
            ("ring", 26, 2), ("ambient", 28, 4), ("range", 32, 6)]
ROWS, COLS = 64, 79
T0 = 1796054000.0                      # unix stamp of frame 0
BASE_Z = 0.132                         # base_link above the ground
T_BASE_SCAN = g.pose_matrix(np.array([0.0062, 0.0, 0.825]), np.array([0.0, 0.0, 0.0, 1.0]))
ANT = np.array([0.36487, 0.0, 0.49639])
GYRO_BIAS = -0.008
N_STILL, N_FRAMES, SPEED, YAW_RATE = 8, 42, 0.8, 0.03
ODOM_SCALE = 0.95                      # the odometry distance is 5 % short


# ---------------------------------------------------------------------------------------------- synthetic world
def make_world(seed=3):
    """Boxes (centre, half sizes, yaw): an outer hall the robot drives in plus obstacles beside the path."""
    rng = np.random.default_rng(seed)
    boxes = [(np.array([25.0, 0.0, 14.0]), np.array([50.0, 30.0, 15.0]), 0.0)]
    path_xy = np.array([truth_base(k)[:2, 3] for k in range(N_FRAMES + 5)])
    while len(boxes) < 80:
        x, y = rng.uniform(-5, 70), rng.uniform(-28, 28)
        if np.hypot(x - path_xy[:, 0], y - path_xy[:, 1]).min() < 3.0:
            continue
        h = np.array([rng.uniform(0.3, 1.5), rng.uniform(0.3, 1.5), rng.uniform(0.5, 2.0)])
        boxes.append((np.array([x, y, h[2]]), h, rng.uniform(-np.pi, np.pi)))
    return boxes


def truth_base(k):
    """base_link pose (odometry frame = base_link at frame 0) at frame k: still, then a constant-curvature drive."""
    tm = max(0.0, float(k - N_STILL))
    yaw = YAW_RATE * tm
    R = SPEED / YAW_RATE
    T = np.eye(4)
    T[:3, :3] = g.rot_z(yaw)
    T[:3, 3] = [R * np.sin(yaw), R * (1 - np.cos(yaw)), 0.0]
    return T


def wedge_dirs():
    az = np.radians(np.linspace(13.0, -22.9, COLS))
    el = np.radians(np.linspace(11.0, -11.0, ROWS))
    E, A = np.meshgrid(el, az, indexing="ij")
    return np.stack([np.cos(E) * np.cos(A), np.cos(E) * np.sin(A), np.sin(E)], axis=-1).reshape(-1, 3)


def cast(origin, dirs, boxes):
    best = np.full(len(dirs), np.inf)
    dz = dirs[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        best = np.where(dz < -1e-6, -origin[2] / dz, best)
        for c, h, yaw in boxes:
            R = g.rot_z(yaw)
            o, d = R.T @ (origin - c), dirs @ R
            t1, t2 = (-h - o) / d, (h - o) / d
            tmin = np.nanmax(np.minimum(t1, t2), axis=1)
            tmax = np.nanmin(np.maximum(t1, t2), axis=1)
            t = np.where(tmin > 0, tmin, tmax)
            hit = (tmax >= np.maximum(tmin, 0)) & (t > 0) & (t < best)
            best = np.where(hit, t, best)
    return best


def scan_points(k, boxes, rng):
    """(64*79, 3) organised wedge cloud in the scan frame at frame k (no return = 0, 0, 0)."""
    T = (truth_base(k) @ T_BASE_SCAN).copy()
    T[2, 3] += BASE_Z
    d = wedge_dirs()
    dw = d @ T[:3, :3].T
    r = cast(T[:3, 3], dw, boxes) + rng.normal(0, 0.01, len(d))
    r[~np.isfinite(r) | (r > 80)] = 0.0
    return d * r[:, None]


def encode(xyz, layout):
    n = len(xyz)
    r = np.linalg.norm(xyz, axis=1)
    vals = {"x": xyz[:, 0], "y": xyz[:, 1], "z": xyz[:, 2], "intensity": np.full(n, 100.0), "t": np.full(n, 5e7),
            "reflectivity": np.full(n, 40.0), "ring": np.repeat(np.arange(32, 32 + ROWS), COLS),
            "ambient": np.full(n, 7.0), "range": r * 1000}
    if layout == "packed9":           # Feb - 13 Nov 2026: every field as float32, 36 B/point
        return np.stack([vals[k] for k in mult.CLOUD_FIELDS9], axis=1).astype(np.float32).tobytes()
    b = np.zeros((n, 48), np.uint8)   # from 30 Nov 2026: the raw PointCloud2 data
    dt = {7: np.float32, 6: np.uint32, 4: np.uint16, 2: np.uint8}
    for name, off, ty in FIELDS48:
        a = np.asarray(vals[name]).astype(dt[ty])
        b[:, off:off + a.itemsize] = a.view(np.uint8).reshape(n, a.itemsize)
    return b.tobytes()


def write_capture(root, layout="raw48", clock="unix", imu=True, tf=True, gap_after=None, n=N_FRAMES):
    """A capture folder in the multispectral_acquire layout. Odometry: distance x ODOM_SCALE and a yaw drift (the EKF
    faults the prior must survive); GNSS from frame 3 (1 m noise)."""
    rng = np.random.default_rng(7)
    boxes = make_world()
    p = os.path.join(root, "11-day", "mult_30-11-2026_16h37m")
    for d in ("odom", "gnss", "lidar_pointcloud", "imu_ouster"):
        os.makedirs(os.path.join(p, d))
    stamps = T0 + np.arange(n, dtype=float)
    if gap_after is not None:
        stamps[gap_after:] += 30.0
    lat0, lon0 = 38.2767, -0.6902
    ox = oy = oyaw = 0.0
    for k in range(n):
        fr = "%07d" % (k + 37)
        st = int(round(stamps[k] * 1e9))
        if k:
            D = g.inv(truth_base(k - 1)) @ truth_base(k)
            step = np.linalg.norm(D[:2, 3]) * ODOM_SCALE
            dyaw = np.arctan2(D[1, 0], D[0, 0]) + (0.01 if step > 0 else 0.0)
            ox += step * np.cos(oyaw + dyaw / 2)
            oy += step * np.sin(oyaw + dyaw / 2)
            oyaw += dyaw
        q = g.rot_to_quat(g.rot_z(oyaw))
        od = {"header": {"frame_id": "odom", "seq": k, "stamp": st}, "child_frame_id": "base_link",
              "pose": {"pose": {"position": {"x": float(ox), "y": float(oy), "z": 0.0},
                                "orientation": dict(zip("xyzw", (float(v) for v in q)))}},
              "twist": {"twist": {"linear": {"x": SPEED if k > N_STILL else 0.0}}}}
        with open(os.path.join(p, "odom", fr + ".yaml"), "w") as f:
            yaml.safe_dump(od, f)
        a = truth_base(k) @ np.r_[ANT, 1.0]
        ok = k >= 3
        e, nn = a[0] + rng.normal(0, 1.0), a[1] + rng.normal(0, 1.0)
        gd = {"header": {"frame_id": "gps_link", "stamp": st + 5_000_000}, "status": {"status": 0 if ok else -1,
                                                                                     "service": 1},
              "latitude": float(lat0 + nn / 111320.0) if ok else float("nan"),
              "longitude": float(lon0 + e / (111320.0 * np.cos(np.radians(lat0)))) if ok else float("nan"),
              "altitude": 140.0 if ok else float("nan"), "position_covariance": [4.0, 0, 0, 0, 4.0, 0, 0, 0, 9.0],
              "position_covariance_type": 1 if ok else 0}
        with open(os.path.join(p, "gnss", fr + ".yaml"), "w") as f:
            yaml.safe_dump(gd, f)
        xyz = scan_points(k, boxes, rng)
        with open(os.path.join(p, "lidar_pointcloud", fr + ".bin"), "wb") as f:
            f.write(encode(xyz, layout))
        ts = st - 50_000_000 if clock == "unix" else 344_559_956_074 + k * 1_000_000_000
        cm = {"fields": [{"name": nm, "offset": o, "datatype": ty, "count": 1} for nm, o, ty in FIELDS48],
              "width": COLS, "height": ROWS, "point_step": 48, "timestamp": ts, "frame_id": fr}
        if clock == "unix":
            cm["sync"] = {"fov_t_min_ns": 47_000_000, "fov_t_max_ns": 55_000_000}
        with open(os.path.join(p, "lidar_pointcloud", fr + ".yaml"), "w") as f:
            yaml.safe_dump(cm, f)
    if imu:
        ti = np.arange(stamps[0] - 1.0, stamps[-1] + 1.0, 0.01)
        if gap_after is not None:
            ti = ti[(ti < stamps[gap_after - 1] + 1) | (ti > stamps[gap_after] - 1)]
        tm = np.interp(ti, stamps, np.arange(n, dtype=float))
        rate = np.where(tm > N_STILL, YAW_RATE, 0.0) + GYRO_BIAS + rng.normal(0, 0.001, len(ti))
        cols = ["header_stamp_ns", "orientation_x", "orientation_y", "orientation_z", "orientation_w",
                "angular_velocity_x", "angular_velocity_y", "angular_velocity_z", "linear_acceleration_x",
                "linear_acceleration_y", "linear_acceleration_z"]
        with open(os.path.join(p, "imu_ouster", "samples.csv"), "w") as f:
            f.write(",".join(cols) + "\n")
            for t, w in zip(ti, rate):
                f.write("%d,0,0,0,0,0,0,%.6f,0.0,0.0,9.81\n" % (int(round(t * 1e9)), w))
    if tf:
        tr = lambda par, ch, x, y, z: {"parent": par, "child": ch, "translation": {"x": x, "y": y, "z": z},
                                       "rotation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}}
        with open(os.path.join(p, "tf_static.yaml"), "w") as f:
            yaml.safe_dump({"transforms": [tr("base_link", "top_plate_link", 0.0812, 0.0, 0.245),
                                           tr("top_plate_link", "os_sensor", -0.075, 0.0, 0.58),
                                           tr("base_link", "gps_link", 0.36487, 0.0, 0.49639)]}, f)
    return p


def lo_error(T, k0=0):
    """Final position error of an estimated T_odom_scan sequence vs the truth (both relative to frame 0)."""
    truth = truth_base(len(T) - 1 + k0) @ T_BASE_SCAN
    return float(np.linalg.norm(T[-1][:3, 3] - truth[:3, 3]))


# ---------------------------------------------------------------------------------------------- tests
class DecodeTest(unittest.TestCase):
    def test_both_layouts_decode_the_same(self):
        rng = np.random.default_rng(0)
        xyz = rng.uniform(-20, 20, (ROWS * COLS, 3))
        xyz[::7] = 0.0                                     # no return
        meta = {"fields": [{"name": n, "offset": o, "datatype": t} for n, o, t in FIELDS48], "width": COLS,
                "height": ROWS, "point_step": 48}
        out = [mult.decode_cloud(encode(xyz, lay), meta) for lay in ("packed9", "raw48")]
        for x, attrs, t, valid in out:
            np.testing.assert_allclose(x, xyz, atol=1e-5)
            self.assertEqual(int(valid.sum()), len(xyz) - len(xyz[::7]))
            self.assertTrue(np.allclose(attrs["intensity"], 100.0) and np.allclose(attrs["reflectivity"], 40.0))
            self.assertTrue(np.allclose(t, 5e7))

    def test_cloud_fov(self):
        h, v = mult.cloud_fov_deg(wedge_dirs() * 10.0)
        self.assertAlmostEqual(h, 35.9, delta=0.5)
        self.assertAlmostEqual(v, 22.0, delta=0.5)
        az = np.radians(np.arange(0, 360, 1.0))
        ring = np.c_[np.cos(az), np.sin(az), np.zeros_like(az)] * 10.0
        self.assertGreater(mult.cloud_fov_deg(ring)[0], 350.0)
        behind = np.c_[-np.cos(np.radians(np.linspace(-20, 20, 50))), np.sin(np.radians(np.linspace(-20, 20, 50))),
                       np.zeros(50)]
        self.assertAlmostEqual(mult.cloud_fov_deg(behind)[0], 40.0, delta=1.0)   # wedge across +-180 deg

    def test_iso_session_stamp(self):
        self.assertEqual(mult.iso_session_stamp("mult_30-11-2026_16h37m"), "2026-11-30_16h37m")
        self.assertEqual(mult.iso_session_stamp("other_name"), "other_name")


class ReaderTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp()

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp)

    def capture(self, sub, **kw):
        return write_capture(os.path.join(self.tmp, sub), n=14, **kw)

    def test_reader_unix_clock_tf_and_gaps(self):
        ms = mult.MultSession(self.capture("a", gap_after=10))
        self.assertEqual(len(ms.frames), 14)
        self.assertEqual(ms.odom_dir, "odom")
        self.assertEqual(ms.recording_intervals(), [(0, 10), (10, 14)])
        kind, off = ms.lidar_clock()
        self.assertEqual(kind, "unix")
        self.assertAlmostEqual(off, 0.001, places=3)         # timestamp - 50 ms + mid-FOV 51 ms
        Tbs, ant = ms.extrinsics_from_tf()
        np.testing.assert_allclose(Tbs[:3, 3], [0.0062, 0.0, 0.825], atol=1e-9)
        np.testing.assert_allclose(ant, ANT)
        self.assertEqual(len(ms.gnss), 14)
        t, q, gyro, acc = ms.imu_samples("imu_ouster")
        self.assertEqual(q.shape[1], 4)
        self.assertTrue(np.allclose(acc[:, 2], 9.81))
        xyz, attrs, _, valid, _ = ms.cloud(int(ms.frames[5]))
        self.assertGreater(int(valid.sum()), 3000)

    def test_reader_sensor_clock_old_layout(self):
        ms = mult.MultSession(self.capture("b", layout="packed9", clock="sensor", imu=False, tf=False))
        self.assertEqual(ms.lidar_clock()[0], "sensor")
        self.assertIsNone(ms.extrinsics_from_tf())
        self.assertIsNone(ms.imu_samples("imu_ouster"))
        t = mult.frame_times(ms, 0, len(ms.frames))
        np.testing.assert_allclose(t, ms.t_odom)
        xyz, _, _, valid, _ = ms.cloud(int(ms.frames[5]))
        self.assertGreater(int(valid.sum()), 3000)

    def test_motion_prior_gyro_bias_from_still_start(self):
        ms = mult.MultSession(self.capture("c"))
        t = mult.frame_times(ms, 0, len(ms.frames))
        step, dyaw, ysig, info = mult.motion_prior(ms, 0, len(ms.frames), t)
        self.assertIn("gyro", info["yaw"])
        self.assertTrue(np.allclose(ysig, 0.5))
        # bias removed: no turn while still, YAW_RATE per second while driving
        self.assertLess(abs(dyaw[1:N_STILL].sum()), 0.003)
        np.testing.assert_allclose(dyaw[N_STILL + 2:], YAW_RATE, atol=0.003)
        # odometry yaw when asked
        _, dyaw_o, ysig_o, info_o = mult.motion_prior(ms, 0, len(ms.frames), t, yaw="odom")
        self.assertTrue(np.allclose(ysig_o, 2.0))
        self.assertAlmostEqual(dyaw_o[-1], YAW_RATE + 0.01, places=6)
        # external steps replace the odometry distance
        steps = {int(f): (0.5, None) for f in ms.frames}
        s2 = mult.motion_prior(ms, 0, len(ms.frames), t, steps=steps)[0]
        self.assertTrue(np.allclose(s2[1:], 0.5))


class GenerateTest(unittest.TestCase):
    """End to end: capture folder -> sparse LiDAR odometry -> map session, read back with Session."""

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp()
        cls.ms = mult.MultSession(write_capture(os.path.join(cls.tmp, "in")))
        cls.out = os.path.join(cls.tmp, "out")
        cls.path, cls.res = mult.generate_session(cls.ms, cls.out, log=lambda m: None)

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp)

    def test_lidar_odometry_beats_the_prior(self):
        st = self.res["stats"]
        self.assertGreaterEqual(st["lo_icp"], N_FRAMES - 3)
        self.assertEqual(st["lo_gated"], 0)
        # the odometry distance is 5 % short (~1.3 m at the end); the MAP estimate keeps a little of the prior's bias
        # per frame, but well under a third of it
        prior = np.cumsum(mult.motion_prior(self.ms, 0, len(self.ms.frames), self.res["t"])[0])[-1]
        truth_len = sum(np.linalg.norm((g.inv(truth_base(k - 1)) @ truth_base(k))[:2, 3]) for k in range(1, N_FRAMES))
        self.assertGreater(truth_len - prior, 1.0)
        self.assertLess(lo_error(self.res["T"]), 0.3 * (truth_len - prior))

    def test_session_round_trip(self):
        s = Session(self.path)
        self.assertEqual(os.path.basename(self.path), "husky_a200_2026-11-30_16h37m_mult")
        self.assertEqual(s.meta["source"]["generator"], "session_from_mult.py")
        self.assertEqual(s.meta["source"]["lidar_clock"]["kind"], "unix")
        self.assertIn("tf_static", s.meta["extrinsics"]["source"])
        self.assertIsInstance(s.meta["source"]["trajectory"]["params"]["corr_dist_m"], list)
        fov = s.meta["sensor"]["lidar_fov_deg"]          # narrow-FOV marker for the map builder
        self.assertTrue(30 < fov[0] < 40 and 18 < fov[1] < 26, fov)
        # every moving frame is a keyframe (0.8 m steps > 0.5 m), plus the first
        self.assertGreaterEqual(len(s), N_FRAMES - N_STILL - 1)
        truth = np.array([truth_base(k) @ T_BASE_SCAN for k in range(N_FRAMES)])
        tk = np.searchsorted(self.res["t"], s.stamps - 1e-6)
        err = np.linalg.norm(s.poses[:, :3, 3] - truth[tk, :3, 3], axis=1)
        self.assertLess(float(err.max()), 0.35)
        gn = s.gnss()
        self.assertEqual(len(gn["stamp"]), N_FRAMES)
        self.assertTrue(np.isfinite(s.kf["lat"][-1]))
        np.testing.assert_allclose(s.antenna_in_scan(), ANT - [0.0062, 0.0, 0.825], atol=1e-6)
        d = s.load(len(s) - 1)
        self.assertGreater(len(d["xyz"]), 200)

    def test_sparse_lo_rejects_unknown_parameters(self):
        from map_session_logger.sparse_lo import SparseLidarOdometry
        with self.assertRaises(KeyError):
            SparseLidarOdometry({"no_such_param": 1})


if __name__ == "__main__":
    unittest.main()
