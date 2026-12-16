"""Offline generator, PointCloud2 input (no ROS; the end-to-end test needs rosbags):
python -m unittest discover -s map_session_logger/test"""
import os
import shutil
import sys
import tempfile
import types
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))

from map_session_logger import geometry as g  # noqa: E402
from map_session_logger.pointcloud2 import max_point_time, timed_points  # noqa: E402

try:
    from rosbags.rosbag1 import Writer
    from rosbags.typesys import Stores, get_typestore
    HAVE_ROSBAGS = True
except ImportError:
    HAVE_ROSBAGS = False

BOX = np.array([[-30.0, 30.0], [-15.0, 15.0], [-2.0, 6.0]])  # room walls (world frame)
W_COLS, H_ROWS, PERIOD, SPEED = 90, 16, 0.1, 2.0
CLOCK_LAG, REC_LATENCY = 1.8, 0.015      # LiDAR header stamps lag ROS time; the cloud is recorded after the scan


def wall_residual(P):
    d = np.abs(P[:, :, None] - BOX[None])          # (N, 3, 2)
    return d.reshape(len(P), -1).min(axis=1)


def pose_at(t):
    """Sensor moves along x at SPEED with a slow yaw rotation."""
    T = np.eye(4)
    T[:3, :3] = g.rot_z(0.2 * t)
    T[:3, 3] = [-10.0 + SPEED * t, 1.0, 0.0]
    return T


def raycast_scan(t0):
    """One scan starting at t0: column j measured at t0 + j/W * PERIOD from the pose at that time (sensor frame).
    Returns xyz (N, 3), per-point t relative to t0 (s), and the column times."""
    az = np.linspace(-np.pi, np.pi, W_COLS, endpoint=False)
    el = np.radians(np.linspace(-20, 20, H_ROWS))
    pts, tt = [], []
    for j in range(W_COLS):
        tj = t0 + j * PERIOD / W_COLS
        T = pose_at(tj)
        d = np.c_[np.cos(el) * np.cos(az[j]), np.cos(el) * np.sin(az[j]), np.sin(el)]      # sensor frame
        dw = d @ T[:3, :3].T
        o = T[:3, 3]
        with np.errstate(divide="ignore", invalid="ignore"):
            r = np.where(dw > 0, (BOX[:, 1] - o) / dw, (BOX[:, 0] - o) / dw)
        r = np.nanmin(np.where(r > 0, r, np.inf), axis=1)
        pts.append(d * r[:, None])
        tt.append(np.full(H_ROWS, tj - t0))
    return np.concatenate(pts), np.concatenate(tt)


def cloud_msg_fields(xyz, trel, refl):
    """(fields, data, point_step) of an ouster_ros-like cloud: x y z intensity t reflectivity, 4 padding bytes."""
    dt = np.dtype({"names": ["x", "y", "z", "intensity", "t", "reflectivity"],
                   "formats": ["<f4", "<f4", "<f4", "<f4", "<u4", "<u2"], "offsets": [0, 4, 8, 16, 20, 24],
                   "itemsize": 32})
    a = np.zeros(len(xyz), dtype=dt)
    a["x"], a["y"], a["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    a["intensity"] = 100.0
    a["t"] = np.round(trel * 1e9).astype(np.uint32)
    a["reflectivity"] = refl
    fields = [("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("intensity", 16, 7), ("t", 20, 6), ("reflectivity", 24, 4)]
    return fields, a.tobytes(), 32


class TimedPointsTest(unittest.TestCase):
    def test_timed_points_drops_empty_returns(self):
        xyz = np.array([[1.0, 2.0, 3.0], [0.0, 0.0, 0.0], [4.0, 5.0, 6.0]])
        fields, data, step = cloud_msg_fields(xyz, np.array([0.0, 0.05, 0.0999]), np.array([1, 2, 3]))
        F = [types.SimpleNamespace(name=n, offset=o, datatype=d, count=1) for n, o, d in fields]
        msg = types.SimpleNamespace(fields=F, data=np.frombuffer(data, np.uint8), point_step=step, height=1, width=3,
                                    row_step=3 * step, is_bigendian=False)
        p, t, arr = timed_points(msg, ["reflectivity"])
        self.assertEqual(len(p), 2)
        np.testing.assert_allclose(t, [0.0, 0.0999], atol=1e-9)
        np.testing.assert_array_equal(arr["reflectivity"], [1, 3])
        self.assertAlmostEqual(max_point_time(msg), 0.0999, places=9)  # all points, with or without return
        msg.data = bytes(data)
        self.assertAlmostEqual(max_point_time(msg), 0.0999, places=9)
        msg.fields = F[:4]
        self.assertEqual(max_point_time(msg), 0.0)
        p, t, _ = timed_points(msg)
        self.assertTrue(np.all(t == 0.0))


@unittest.skipUnless(HAVE_ROSBAGS, "rosbags not installed")
class PointCloudBagTest(unittest.TestCase):
    """A synthetic 2024-lab-style bag: /ouster/points with per-point t and header stamps 1.8 s behind ROS time,
    /imu/data (UM7 mounted upside down in the URDF), RTK /gnss/fix, KISS-like TUM poses stamped at the record time."""

    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp)

    def _write_bag(self, path, n_scans=30, t_base=1.7e9, compression=None, imu_topic="/imu/data"):
        ts = get_typestore(Stores.ROS1_NOETIC)
        M = ts.types
        Header, Time = M["std_msgs/msg/Header"], M["builtin_interfaces/msg/Time"]

        def hdr(t, frame):
            return Header(seq=0, stamp=Time(sec=int(t), nanosec=int(round((t - int(t)) * 1e9))), frame_id=frame)
        tum = []
        w = Writer(path)
        if compression == "bz2":
            w.set_compression(Writer.CompressionFormat.BZ2)
        with w:
            c_pts = w.add_connection("/ouster/points", "sensor_msgs/msg/PointCloud2", typestore=ts)
            c_imu = w.add_connection(imu_topic, "sensor_msgs/msg/Imu", typestore=ts)
            c_fix = w.add_connection("/gnss/fix", "sensor_msgs/msg/NavSatFix", typestore=ts)
            msgs = []
            V3, Q = M["geometry_msgs/msg/Vector3"], M["geometry_msgs/msg/Quaternion"]
            for k in range(int(n_scans * PERIOD * 20) + 20):       # 20 Hz IMU, upside down: gravity reads -z
                t = t_base - 0.5 + k / 20.0
                m = M["sensor_msgs/msg/Imu"](header=hdr(t, "imu_link"), orientation=Q(x=0, y=0, z=0, w=1),
                                             orientation_covariance=np.zeros(9), angular_velocity=V3(x=0, y=0, z=0),
                                             angular_velocity_covariance=np.zeros(9),
                                             linear_acceleration=V3(x=0.0, y=0.0, z=-9.81),
                                             linear_acceleration_covariance=np.zeros(9))
                msgs.append((t, c_imu, ts.serialize_ros1(m, "sensor_msgs/msg/Imu")))
            for k in range(int(n_scans * PERIOD) + 2):              # 1 Hz RTK
                t = t_base - 0.2 + k
                st = M["sensor_msgs/msg/NavSatStatus"](status=2, service=1)
                cov = np.array([0.000196, 0, 0, 0, 0.000196, 0, 0, 0, 0.0031])
                m = M["sensor_msgs/msg/NavSatFix"](header=hdr(t, "gps_link"), status=st, latitude=38.2752 + 1e-6 * k,
                                                   longitude=-0.6852, altitude=168.6, position_covariance=cov,
                                                   position_covariance_type=2)
                msgs.append((t, c_fix, ts.serialize_ros1(m, "sensor_msgs/msg/NavSatFix")))
            PF = M["sensor_msgs/msg/PointField"]
            for k in range(n_scans):
                t0 = t_base + k * PERIOD
                xyz, trel = raycast_scan(t0)
                xyz = np.vstack([xyz, np.zeros((5, 3))])           # empty returns, as ouster_ros publishes them
                trel = np.r_[trel, np.full(5, trel.max())]
                fields, data, step = cloud_msg_fields(xyz, trel, np.full(len(xyz), 7))
                m = M["sensor_msgs/msg/PointCloud2"](header=hdr(t0 - CLOCK_LAG, "os_sensor"), height=1, width=len(xyz),
                                                     fields=[PF(name=n, offset=o, datatype=d, count=1) for n, o, d in fields],
                                                     is_bigendian=False, point_step=step, row_step=step * len(xyz),
                                                     data=np.frombuffer(data, np.uint8), is_dense=False)
                t_last = t0 + trel.max()
                rec = t_last + REC_LATENCY
                msgs.append((rec, c_pts, ts.serialize_ros1(m, "sensor_msgs/msg/PointCloud2")))
                tum.append(np.r_[rec, g.matrix_to_tq(pose_at(t_last))[0], g.matrix_to_tq(pose_at(t_last))[1]])
            for t, c, raw in sorted(msgs, key=lambda x: x[0]):
                w.write(c, int(round(t * 1e9)), raw)
        return np.array(tum)

    def test_pointcloud_session(self):
        from map_session_logger.offline import TrajectorySource, generate_sessions
        from map_session_logger.session_format import Session
        bag_dir = os.path.join(self.tmp, "bag")
        os.makedirs(bag_dir)
        tum = self._write_bag(os.path.join(bag_dir, "synthetic.bag"), imu_topic="imu/data")   # as in the O3 bag
        tum_path = os.path.join(self.tmp, "kiss_poses_tum.txt")
        np.savetxt(tum_path, tum, fmt="%.6f")
        urdf = os.path.join(self.tmp, "robot.urdf")
        with open(urdf, "w") as f:
            f.write('<robot name="r"><link name="base_link"/><link name="os_sensor"/><link name="imu_link"/>'
                    '<joint name="a" type="fixed"><parent link="base_link"/><child link="os_sensor"/>'
                    '<origin xyz="0.0062 0 0.825" rpy="0 0 0"/></joint>'
                    '<joint name="b" type="fixed"><parent link="base_link"/><child link="imu_link"/>'
                    '<origin xyz="0.05 0 0.27" rpy="3.141592653589793 0 0"/></joint></robot>')
        logs = []
        src = TrajectorySource("kiss", "tum", tum_path, 0.0)
        paths = generate_sessions(bag_dir, [src], os.path.join(self.tmp, "out"), cfg={"voxel_m": 0.05,
                                  "novelty_window_m": 0.0, "fsync_interval_s": 0.0}, names=["s"], urdf_path=urdf,
                                  antenna_in_base=[0.0062, 0.0, 0.725], log=logs.append)
        s = Session(paths[0])
        self.assertEqual(s.meta["sensor"]["lidar"]["input"], "PointCloud2")
        self.assertEqual(s.meta["sensor"]["lidar"]["time_base"], "bag")
        self.assertEqual(s.meta["sensor"]["imu_topic"], "imu/data")    # found without the leading slash
        self.assertAlmostEqual(s.meta["stats"]["cloud_record_minus_scan_end_s"]["median"], CLOCK_LAG + REC_LATENCY,
                               places=3)
        np.testing.assert_allclose(s.antenna_in_scan(), [0.0, 0.0, -0.1], atol=1e-6)
        self.assertGreaterEqual(len(s), 5)                     # ~2.9 s at 2 m/s, one keyframe per metre
        # deskewed keyframes (os_sensor at the scan end) put the walls back in place; raw scans are 0.2 m skewed
        res, res_raw = [], []
        for i in range(len(s)):
            d = s.load(i)
            P = g.transform(s.poses[i], d["xyz"].astype(float))
            res.append(wall_residual(P))
            np.testing.assert_array_equal(np.unique(d["reflectivity"]), [7])
            k = int(np.argmin(np.abs(tum[:, 0] - s.stamps[i])))
            xyz, _ = raycast_scan(tum[k, 0] - REC_LATENCY - (W_COLS - 1) * PERIOD / W_COLS)
            res_raw.append(wall_residual(g.transform(s.poses[i], xyz)))
        res, res_raw = np.concatenate(res), np.concatenate(res_raw)
        self.assertLess(np.percentile(res, 95), 0.01)
        self.assertGreater(np.percentile(res_raw, 95), 0.05)
        # gravity: the upside-down UM7 reads -9.81 on its z; in the scan frame it is +z
        acc = np.c_[s.kf["acc_x"], s.kf["acc_y"], s.kf["acc_z"]]
        np.testing.assert_allclose(acc, np.tile([0, 0, 9.81], (len(s), 1)), atol=1e-6)
        # RTK covariance carried to gnss.csv and the keyframes
        gn = s.gnss()
        self.assertTrue(np.all(gn["status"] == 2))
        np.testing.assert_allclose(gn["c0"], 0.000196)
        np.testing.assert_allclose(gn["c8"], 0.0031)
        ok = np.isfinite(s.kf["gnss_var_e"])
        self.assertGreater(ok.sum(), 0)
        np.testing.assert_allclose(s.kf["gnss_var_e"][ok], 0.000196)

    def test_odometry_under_any_of_its_names(self):
        """A renamed odometry topic is read from bags with the former name; the current one wins if both are there."""
        from map_session_logger import odometry_bag as ob
        from map_session_logger.offline import TrajectorySource
        ts = get_typestore(Stores.ROS1_NOETIC)
        N = ts.types

        def write(name, topics):
            path = os.path.join(self.tmp, name)
            with Writer(path) as w:
                for k, topic in enumerate(topics):
                    c = w.add_connection(topic, "nav_msgs/msg/Odometry", typestore=ts)
                    for i in range(3):
                        stamp = N["builtin_interfaces/msg/Time"](sec=1780000000 + i, nanosec=123456789)
                        cov = np.zeros(36)
                        V = N["geometry_msgs/msg/Vector3"](x=0.0, y=0.0, z=0.0)
                        w.write(c, (1780000000 + i) * 10 ** 9, ts.serialize_ros1(N["nav_msgs/msg/Odometry"](
                            header=N["std_msgs/msg/Header"](seq=i, stamp=stamp, frame_id="camera_init"),
                            child_frame_id="body",
                            pose=N["geometry_msgs/msg/PoseWithCovariance"](pose=N["geometry_msgs/msg/Pose"](
                                position=N["geometry_msgs/msg/Point"](x=float(i), y=float(k), z=0.5),
                                orientation=N["geometry_msgs/msg/Quaternion"](x=0.0, y=0.0, z=0.0, w=1.0)),
                                covariance=cov),
                            twist=N["geometry_msgs/msg/TwistWithCovariance"](twist=N["geometry_msgs/msg/Twist"](
                                linear=V, angular=V), covariance=cov)), "nav_msgs/msg/Odometry"))
            return path

        old = write("old.bag", ["/Odometry"])
        st, ns, tq, name = ob.read_odometry(old)
        self.assertEqual(name, "/Odometry")
        self.assertEqual(ns.tolist(), [(1780000000 + i) * 10 ** 9 + 123456789 for i in range(3)])
        np.testing.assert_allclose(st, ns * 1e-9, atol=1e-6)
        np.testing.assert_array_equal(tq, [[i, 0, 0.5, 0, 0, 0, 1] for i in range(3)])
        src = TrajectorySource("fl", "odom_bag", old)
        self.assertEqual((src.describe()["topic"], len(src.traj)), ("/Odometry", 3))
        both = write("both.bag", ["/Odometry", ob.FASTLIO])
        self.assertEqual(ob.read_odometry(both)[3], ob.FASTLIO)
        self.assertEqual(ob.read_odometry(both)[2][0, 1], 1.0)
        self.assertEqual(ob.read_odometry(both, "/Odometry")[3], "/Odometry")       # an explicit name is respected
        self.assertEqual(ob.recorded_names("/odometry/wheel_fixed"), ("/odometry/wheel_fixed",))
        with self.assertRaisesRegex(IOError, "/odometry/global or /localization/odometry"):
            ob.read_odometry(old, ob.GLOBAL)

    def test_zipped_bag_stream(self):
        """A zipped bag read in place gives the same messages and the same session as the extracted bag."""
        import filecmp
        import zipfile
        from rosbags.highlevel import AnyReader
        from map_session_logger.bagstream import ZipBagReader
        from map_session_logger.offline import TrajectorySource, generate_sessions
        from pathlib import Path
        bag = os.path.join(self.tmp, "synthetic.bag")
        tum = self._write_bag(bag, n_scans=15, compression="bz2")
        zpath = os.path.join(self.tmp, "seq_bag.zip")
        with zipfile.ZipFile(zpath, "w", zipfile.ZIP_DEFLATED) as z:
            z.write(bag, "synthetic.bag")
        with AnyReader([Path(bag)]) as r:
            ref = [(c.topic, t, bytes(raw)) for c, t, raw in r.messages()]
            ref_types = {c.topic: c.msgtype for c in r.connections}
        zr = ZipBagReader(zpath, peek_messages=5)
        self.assertEqual({c.topic: c.msgtype for c in zr.connections}, ref_types)
        got = [(c.topic, t, raw) for c, t, raw in zr.messages()]
        self.assertEqual(got, ref)
        self.assertEqual(zr.start_time, ref[0][1])
        fix = [m for m in zr.messages([c for c in zr.connections if c.topic == "/gnss/fix"])]
        self.assertEqual(zr.deserialize(fix[0][2], fix[0][0].msgtype).status.status, 2)
        tum_path = os.path.join(self.tmp, "kiss_poses_tum.txt")
        np.savetxt(tum_path, tum, fmt="%.6f")
        out = []
        for k, path in enumerate((bag, zpath)):
            out.append(generate_sessions(path, [TrajectorySource("kiss", "tum", tum_path, 0.0)],
                                         os.path.join(self.tmp, "out%d" % k), names=["s"], cfg={"fsync_interval_s": 0.0},
                                         log=lambda m: None)[0])
        for f in ("keyframes.csv", "gnss.csv", "odom.csv", os.path.join("scans", "chunk_000000.bin")):
            self.assertTrue(filecmp.cmp(os.path.join(out[0], f), os.path.join(out[1], f), shallow=False), f)

    def test_header_time_base_misses_unsynced_clock(self):
        """Forcing the header time base on a bag with an unsynced LiDAR clock finds no trajectory poses."""
        from map_session_logger.offline import TrajectorySource, generate_sessions
        bag = os.path.join(self.tmp, "synthetic.bag")
        tum = self._write_bag(bag, n_scans=12)
        tum_path = os.path.join(self.tmp, "kiss_poses_tum.txt")
        np.savetxt(tum_path, tum, fmt="%.6f")
        paths = generate_sessions(bag, [TrajectorySource("kiss", "tum", tum_path, 0.0)], os.path.join(self.tmp, "out"),
                                  names=["s"], cloud_time_base="header", log=lambda m: None)
        self.assertEqual(paths, [None])


if __name__ == "__main__":
    unittest.main()
