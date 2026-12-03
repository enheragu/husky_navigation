"""Offline session generation from a recorded bag (no ROS): LiDAR scans from raw Ouster packets (decoded with
ouster-sdk) or from decoded sensor_msgs/PointCloud2 (`/ouster/points`, per-point time field), poses from an external
trajectory (TUM file or nav_msgs/Odometry in a bag), the SAME SessionRecorder as the robot node.

Requires rosbags (+ ouster-sdk 0.11 for the packet input); only imported by scripts/session_from_bag.py and tools.
"""
import glob
import os
import struct
import subprocess
import time
from pathlib import Path

import numpy as np

from . import __version__
from .geometry import Trajectory, deskew_points, inv, pose_matrix, quat_to_rot
from .keyframes import GnssFix
from .pointcloud2 import cloud_dtype, max_point_time, timed_points
from .recorder import SessionRecorder
from .surface import deskew_columns, ground_rows
from .sensor import ouster_metadata_digest, tq_list, urdf_fixed_transform


def software_info():
    here = os.path.dirname(os.path.abspath(__file__))
    git = "unknown"
    try:
        git = subprocess.check_output(["git", "-C", here, "describe", "--always", "--dirty"], stderr=subprocess.DEVNULL,
                                      timeout=5).decode().strip()
    except Exception:
        try:
            subprocess.check_output(["git", "-C", here, "rev-parse", "--git-dir"], stderr=subprocess.DEVNULL, timeout=5)
            git = "no-commits"
        except Exception:
            pass
    return {"package": "map_session_logger", "version": __version__, "git": git}


def load_odometry_bag(path, topic="/Odometry"):
    """nav_msgs/Odometry poses (child frame in header frame) from a ROS1 bag -> (stamps, T)."""
    from rosbags.highlevel import AnyReader
    st, T = [], []
    with AnyReader([Path(path)]) as r:
        conns = [c for c in r.connections if c.topic == topic]
        for c, _, raw in r.messages(connections=conns):
            m = r.deserialize(raw, c.msgtype)
            p, q = m.pose.pose.position, m.pose.pose.orientation
            st.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
            T.append(pose_matrix(np.array([p.x, p.y, p.z]), np.array([q.x, q.y, q.z, q.w])))
    return np.array(st), np.array(T)


class TrajectorySource(object):
    """A trajectory of the scan frame (os_sensor). kind 'tum' (KISS-ICP: pose of os_sensor) or 'odom_bag'
    (FAST-LIO /Odometry: pose of os_imu, converted with T_imu_sensor). time_offset_s is added to the stamps so
    that stamp + offset is the time the pose refers to (KISS TUM stamps are the first column time while the pose
    is the end-of-scan pose)."""

    def __init__(self, name, kind, path, time_offset_s=0.0, T_body_scan=None, max_time=None, topic="/Odometry"):
        self.name, self.kind, self.path = name, kind, path
        self.time_offset = float(time_offset_s)
        if kind == "tum":
            d = np.loadtxt(path, ndmin=2)
            st, T = d[:, 0], pose_matrix(d[:, 1:4], d[:, 4:8])
        elif kind == "odom_bag":
            st, T = load_odometry_bag(path, topic)
        else:
            raise ValueError("unknown trajectory kind %s" % kind)
        if T_body_scan is not None:
            T = T @ T_body_scan
        st = st + self.time_offset
        if max_time is not None:
            keep = st <= max_time
            st, T = st[keep], T[keep]
        self.traj = Trajectory(st, T)
        self.T_body_scan = T_body_scan
        self.topic = topic
        self.odom_i = 0

    def describe(self):
        d = {"name": self.name, "kind": self.kind, "path": os.path.abspath(self.path), "time_offset_s": self.time_offset,
             "n_poses": len(self.traj), "t_start": float(self.traj.stamps[0]), "t_end": float(self.traj.stamps[-1])}
        if self.kind == "odom_bag":
            d["topic"] = self.topic
            d["T_body_scan"] = tq_list(self.T_body_scan) if self.T_body_scan is not None else None
        return d


def bag_files(bag_dir):
    """*.bag files of a folder (split bags, in name order), or [bag_dir] if it is a bag file or a zipped bag."""
    if os.path.isfile(bag_dir):
        return [bag_dir]
    files = sorted(glob.glob(os.path.join(bag_dir, "*.bag")))
    if not files:
        raise IOError("no *.bag in %s" % bag_dir)
    return files


def open_bag(files):
    """rosbags AnyReader over the bag files, or a sequential ZipBagReader for one zipped bag (no extraction)."""
    if len(files) == 1 and files[0].endswith(".zip"):
        from .bagstream import ZipBagReader
        return ZipBagReader(files[0])
    from rosbags.highlevel import AnyReader
    return AnyReader([Path(f) for f in files])


def ros1_uint8_array(raw):
    """Payload of a ROS1-serialised message whose first field is uint8[] (ouster_ros/PacketMsg)."""
    (n,) = struct.unpack_from("<I", raw, 0)
    return np.frombuffer(raw, dtype=np.uint8, count=n, offset=4)


# ---------------------------------------------------------------------------------------------- LiDAR inputs
class Scan(object):
    """One complete scan: t_end (s) is the time the deskewed scan refers to (its last column) and `points()`
    decodes it lazily (only keyframes are decoded): (xyz (N, 3) sensor frame, t (N,) absolute point times,
    attrs {'intensity', 'reflectivity': (N,) float32}). `grid()` decodes the organised ground rows for the surface
    stream (dict xyz (H, W, 3) sensor frame, t (H, W) absolute times, rng, refl, valid (H, W)) or None."""

    __slots__ = ("t_end", "_decode", "_points", "_organised", "_grid")

    def __init__(self, t_end, decode, organised=None):
        self.t_end = float(t_end)
        self._decode = decode
        self._points = None
        self._organised = organised
        self._grid = None

    def points(self):
        if self._points is None:
            self._points = self._decode()
        return self._points

    def grid(self):
        if self._grid is None and self._organised is not None:
            self._grid = self._organised()
        return self._grid


class OusterPacketInput(object):
    """`/ouster/lidar_packets` (ouster_ros PacketMsg) assembled into scans with ouster-sdk and the bag folder's
    `ouster_metadata.json`; point times = column timestamps (PTP-synced on the robot)."""

    msgtypes = ("ouster_ros/msg/PacketMsg",)

    def __init__(self, meta_text):
        from ouster.sdk import client
        from ouster.sdk.client.core import LidarPacket, LidarScan, PacketFormat, ScanBatcher, get_field_types
        self._client, self._LidarPacket, self._LidarScan = client, LidarPacket, LidarScan
        self.info = client.SensorInfo(meta_text)
        f = self.info.format
        self.w, self.h, self.cpp = f.columns_per_frame, f.pixels_per_column, f.columns_per_packet
        self.batch = ScanBatcher(self.w, PacketFormat.from_info(self.info))
        self.fields = get_field_types(self.info)
        self.xyzlut = client.XYZLut(self.info)
        T_sensor_imu = np.array(self.info.imu_to_sensor_transform, dtype=float).copy()
        self.R_scan_ouster_imu = T_sensor_imu[:3, :3]
        self.sensor = ouster_metadata_digest(meta_text)
        self.sensor["input"] = "ouster_packets"
        self.ls = LidarScan(self.h, self.w, self.fields, self.cpp)
        self.ground_rows = ground_rows(self.info.beam_altitude_angles, r_max_m=6.5)

    def add(self, raw, bag_t, deserialize):
        try:
            pkt = self._LidarPacket(ros1_uint8_array(raw), self.info, _raise_on_id_check=False)
        except Exception:
            return None
        if not self.batch(pkt, self.ls):
            return None
        ls, self.ls = self.ls, self._LidarScan(self.h, self.w, self.fields, self.cpp)
        col_ts = ls.timestamp.astype(np.int64)
        ok_col = col_ts > 0
        if ok_col.sum() < 0.5 * len(col_ts):
            return None
        client, xyzlut = self._client, self.xyzlut
        cache = {}

        def xyz():
            if "xyz" not in cache:
                cache["xyz"] = xyzlut(ls)
            return cache["xyz"]

        def decode():
            rng = ls.field(client.ChanField.RANGE)
            valid = (rng > 0) & ok_col[None, :]
            tcol = np.where(ok_col, col_ts, 0).astype(np.float64) * 1e-9
            return (xyz()[valid], np.broadcast_to(tcol[None, :], rng.shape)[valid],
                    {"intensity": ls.field(client.ChanField.SIGNAL)[valid].astype(np.float32),
                     "reflectivity": ls.field(client.ChanField.REFLECTIVITY)[valid].astype(np.float32)})

        rows = self.ground_rows

        def organised():
            rng = ls.field(client.ChanField.RANGE)[rows].astype(np.float64) * 1e-3
            valid = (rng > 0) & ok_col[None, :]
            tcol = np.where(ok_col, col_ts, 0).astype(np.float64) * 1e-9
            return {"xyz": xyz()[rows], "t": np.broadcast_to(tcol[None, :], rng.shape), "rng": rng,
                    "refl": ls.field(client.ChanField.REFLECTIVITY)[rows].astype(np.float64), "valid": valid}
        return Scan(float(col_ts[ok_col].max()) * 1e-9, decode, organised)

    def stats(self):
        return {}


class PointCloudInput(object):
    """Decoded `sensor_msgs/PointCloud2` scans (ouster_ros /ouster/points: sensor frame, per-point `t` in ns from the
    header stamp; without a time field the scan is not deskewed). The scan ends at header stamp + max(t) (`time_base`
    'header': LiDAR clock = ROS time, as on the PTP-synced robot) or at the bag record time ('bag': for bags whose
    LiDAR clock was not synced, e.g. the 2024 lab bags, where the header stamps lag ROS time by 1.8 s; trajectories
    estimated from such bags, like kiss_icp_pipeline's, are stamped with the record time too). 'auto' picks 'bag' if
    the first scan's end and its record time differ by more than `auto_threshold_s`."""

    msgtypes = ("sensor_msgs/msg/PointCloud2",)

    def __init__(self, time_base="auto", fields=("intensity", "reflectivity"), time_field="t", auto_threshold_s=0.5,
                 log=None):
        if time_base not in ("auto", "header", "bag"):
            raise ValueError("time_base must be auto, header or bag")
        self.time_base, self.fields, self.time_field = time_base, tuple(fields), time_field
        self.auto_threshold_s = auto_threshold_s
        self.log = log or (lambda m: None)
        self.sensor = {"input": "PointCloud2"}
        self.lag = []  # record time - (header stamp + max t), per scan

    def add(self, raw, bag_t, deserialize):
        msg = deserialize()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        t_max = max_point_time(msg, self.time_field)
        rec_t = bag_t * 1e-9
        self.lag.append(rec_t - (stamp + t_max))
        if self.time_base == "auto":
            self.time_base = "bag" if abs(self.lag[-1]) > self.auto_threshold_s else "header"
            self.log("PointCloud2 time base: %s (record time - scan end = %.3f s)" % (self.time_base, self.lag[-1]))
        if len(self.lag) == 1:
            self.sensor.update({"frame": msg.header.frame_id, "height": int(msg.height), "width": int(msg.width),
                                "fields": [f.name for f in msg.fields], "time_base": self.time_base})
        shift = (rec_t - (stamp + t_max)) if self.time_base == "bag" else 0.0
        t_end = stamp + t_max + shift
        fields, time_field = self.fields, self.time_field

        def decode():
            xyz, t_rel, arr = timed_points(msg, fields, time_field)
            return xyz, stamp + shift + t_rel, {k: arr[k].astype(np.float32) for k in fields if k in arr}

        def organised():
            return organised_cloud(msg, stamp + shift, time_field)
        return Scan(t_end, decode, organised)

    def stats(self):
        if not self.lag:
            return {}
        q = np.percentile(self.lag, [5, 50, 95])
        return {"cloud_time_base": self.time_base, "cloud_record_minus_scan_end_s":
                {"p05": round(float(q[0]), 4), "median": round(float(q[1]), 4), "p95": round(float(q[2]), 4)}}


def organised_cloud(msg, t0, time_field="t", refl_field="reflectivity", r_max_m=6.5):
    """Ground rows of an organised PointCloud2 (ouster_ros: height = beams, width = columns) for the surface stream:
    dict xyz (H, W, 3), t (H, W) absolute times (t0 + time field), rng, refl, valid; None if the cloud is not
    organised or has no reflectivity. Rows = beams whose median elevation can hit the ground within r_max_m."""
    h, w = int(msg.height), int(msg.width)
    if h < 8 or msg.row_step != w * msg.point_step:
        return None
    dt = cloud_dtype(msg)
    if refl_field not in dt.names:
        return None
    data = msg.data
    if not isinstance(data, (bytes, bytearray, memoryview)):
        data = np.ascontiguousarray(data, dtype=np.uint8)
    a = np.frombuffer(data, dtype=dt, count=h * w).reshape(h, w)
    xyz = np.stack([a["x"], a["y"], a["z"]], -1).astype(np.float64)
    rng = np.linalg.norm(xyz, axis=-1)
    valid = np.isfinite(rng) & (rng > 0.3)
    with np.errstate(invalid="ignore"):
        el = np.degrees(np.arcsin(np.where(valid, xyz[..., 2] / np.maximum(rng, 1e-6), np.nan)))
    row_el = np.array([np.median(r[np.isfinite(r)]) if np.isfinite(r).any() else np.nan for r in el])
    rows = ground_rows(np.where(np.isfinite(row_el), row_el, 90.0), r_max_m=r_max_m)
    if len(rows) < 4:
        return None
    t = t0 + (a[time_field][rows].astype(np.float64) * 1e-9 if time_field in dt.names else np.zeros((len(rows), w)))
    return {"xyz": xyz[rows], "t": t, "rng": rng[rows], "refl": a[refl_field][rows].astype(np.float64),
            "valid": valid[rows]}


# ---------------------------------------------------------------------------------------------- extrinsics
def resolve_extrinsics(urdf_text=None, antenna_in_base=None, T_base_scan=None, scan_frame="os_sensor",
                       gnss_frame="gps_link", note=None, log=None):
    """session.yaml `extrinsics` from a URDF (base_link -> scan frame, base_link -> GNSS frame), with optional
    overrides (T_base_scan [x y z qx qy qz qw], antenna_in_base [x y z]) for bags without (a correct) URDF."""
    log = log or (lambda m: None)
    extr, src = {}, []
    if urdf_text:
        try:
            extr["T_base_scan"] = tq_list(urdf_fixed_transform(urdf_text, "base_link", scan_frame))
            src.append("urdf base_link->%s" % scan_frame)
        except KeyError as e:
            log("warning: %s" % e)
        try:
            extr["gnss_antenna_in_base"] = [round(float(v), 6) for v in
                                            urdf_fixed_transform(urdf_text, "base_link", gnss_frame)[:3, 3]]
            src.append("urdf base_link->%s" % gnss_frame)
        except KeyError as e:
            log("warning: %s" % e)
    if T_base_scan is not None:
        extr["T_base_scan"] = [round(float(v), 9) for v in T_base_scan]
        src.append("T_base_scan given")
    if antenna_in_base is not None:
        extr["gnss_antenna_in_base"] = [round(float(v), 6) for v in antenna_in_base]
        src.append("antenna_in_base given")
    extr["source"] = ", ".join(src) if src else "none"
    if note:
        extr["note"] = note
    return extr


def imu_rotation_to_scan(imu_frame, urdf_text=None, scan_frame="os_sensor", packet_input=None, quat=None):
    """(R_scan_imu, source): rotation of the IMU axes into the scan frame. Order: explicit quaternion; the Ouster IMU
    (os_imu) from the packet metadata; the URDF chain base_link -> imu frame / scan frame; identity."""
    if quat is not None:
        return quat_to_rot(np.asarray(quat, dtype=float)), "given"
    if packet_input is not None and imu_frame in ("", "os_imu"):
        return packet_input.R_scan_ouster_imu, "ouster metadata imu_to_sensor_transform"
    if imu_frame in ("", scan_frame):
        return np.eye(3), "same frame"
    if urdf_text:
        try:
            R = (inv(urdf_fixed_transform(urdf_text, "base_link", scan_frame)) @
                 urdf_fixed_transform(urdf_text, "base_link", imu_frame))[:3, :3]
            return R, "urdf base_link->%s, base_link->%s" % (scan_frame, imu_frame)
        except KeyError:
            pass
    return np.eye(3), "assumed aligned (no transform for %r)" % imu_frame


def resolve_topic(types, name):
    """The bag topic matching `name` with or without the leading slash (the 2024 O3 bag recorded 'imu/data')."""
    if name is None or name in types:
        return name
    alt = name[1:] if name.startswith("/") else "/" + name
    return alt if alt in types else name


def _first_message(r, conns):
    for c, _, raw in r.messages(connections=conns):
        return r.deserialize(raw, c.msgtype)
    return None


# ---------------------------------------------------------------------------------------------- generator
def generate_sessions(bag_dir, sources, out_root, robot="husky_a200", cfg=None, start_s=None, duration_s=None,
                      names=None, lidar_topic=None, imu_topic=None, gnss_topic="/gnss/fix",
                      wheel_topic="/odometry/wheel_fixed", urdf_path=None, antenna_in_base=None, T_base_scan=None,
                      imu_quat=None, cloud_time_base="auto", extrinsics_note=None, log=None, progress_every_s=60.0,
                      zone_tests=None):
    """One sequential pass over the bag(s); one session per trajectory source. Returns the session paths.

    bag_dir: folder with the (split) bags, one .bag file, or one zipped bag (read sequentially, see bagstream.py).
    LiDAR input: `/ouster/lidar_packets` (needs `ouster_metadata.json` next to the bags) or a PointCloud2 topic
    (default: packets if recorded, else `/ouster/points`). IMU (gravity): default `/ouster/imu` if recorded, else
    `/imu/data`; its axes are rotated into the scan frame (`imu_rotation_to_scan`). Extrinsics: the bag folder's
    `robot_description.urdf` (or `urdf_path`) with optional overrides. zone_tests: optional list (one per source) of
    callables (stamp, T_odom_scan) -> bool for the fine-map zones (recorder `fine`)."""
    log = log or (lambda m: print(m, flush=True))
    files = bag_files(bag_dir)
    folder = bag_dir if os.path.isdir(bag_dir) else os.path.dirname(os.path.abspath(bag_dir))
    urdf_path = urdf_path or os.path.join(folder, "robot_description.urdf")
    urdf = None
    if os.path.exists(urdf_path):
        with open(urdf_path) as f:
            urdf = f.read()
    extr = resolve_extrinsics(urdf, antenna_in_base, T_base_scan, note=extrinsics_note, log=log)
    if urdf:
        extr["urdf"] = os.path.abspath(urdf_path)
    bag_name = os.path.basename(os.path.normpath(folder))
    sw = software_info()
    tic, last_prog = time.time(), time.time()
    n_scans, n_kf = 0, 0
    with open_bag(files) as r:
        types = {c.topic: c.msgtype for c in r.connections}
        if lidar_topic is None:
            lidar_topic = "/ouster/lidar_packets" if "/ouster/lidar_packets" in types else "/ouster/points"
        if imu_topic is None:
            imu_topic = "/ouster/imu" if "/ouster/imu" in types else "/imu/data"
        lidar_topic, imu_topic, gnss_topic, wheel_topic = [resolve_topic(types, t) for t in
                                                           (lidar_topic, imu_topic, gnss_topic, wheel_topic)]
        if lidar_topic not in types:
            raise IOError("LiDAR topic %s not in the bag (%s)" % (lidar_topic, sorted(types)))
        if types[lidar_topic] in PointCloudInput.msgtypes:
            lidar = PointCloudInput(cloud_time_base, log=log)
            packets = None
        else:
            with open(os.path.join(folder, "ouster_metadata.json")) as f:
                meta_text = f.read()
            lidar = packets = OusterPacketInput(meta_text)
        imu_conns = [c for c in r.connections if c.topic == imu_topic]
        imu0 = _first_message(r, imu_conns) if imu_conns else None
        imu_frame = imu0.header.frame_id if imu0 is not None else ""
        R_scan_imu, imu_rot_src = imu_rotation_to_scan(imu_frame, urdf, packet_input=packets, quat=imu_quat)
        if imu0 is None:
            log("warning: no IMU topic %s: keyframes get no accelerometer (no gravity prior)" % imu_topic)
        recs = []
        for k, src in enumerate(sources):
            meta = {"robot": robot,
                    "source": {"kind": "offline", "generator": "session_from_bag.py", "bag_dir": os.path.abspath(folder),
                               "bag_files": [os.path.basename(f) for f in files], "window_s": [start_s, duration_s],
                               "trajectory": src.describe(), "deskew": "per column with the trajectory (lerp+slerp)",
                               "scan_time_reference": "end of scan (last valid column timestamp)"
                               if packets is not None else "end of scan (PointCloud2 time base: see sensor.lidar)"},
                    "sensor": {"lidar": lidar.sensor, "lidar_topic": lidar_topic, "imu_topic": imu_topic,
                               "imu_frame": imu_frame, "imu_frame_rotation_source": imu_rot_src,
                               "imu_frame_rotation_to_scan": [round(float(v), 9) for v in R_scan_imu.ravel()],
                               "gnss_topic": gnss_topic, "wheel_topic": wheel_topic},
                    "frames": {"odom": "%s_odom" % src.name, "scan": "os_sensor", "base": "base_link"},
                    "extrinsics": extr, "software": sw}
            name = names[k] if names else "%s_%s_%s" % (robot, bag_name.replace("slam_", ""), src.name)
            recs.append(SessionRecorder(out_root, meta, cfg, name=name, log=log,
                                        zone_test=zone_tests[k] if zone_tests else None))
        topics = {lidar_topic, imu_topic, gnss_topic, wheel_topic}
        conns = [c for c in r.connections if c.topic in topics]
        have_wheel = any(c.topic == wheel_topic for c in conns)
        t0 = r.start_time
        start = t0 + int(start_s * 1e9) if start_s else None
        stop = (start or t0) + int(duration_s * 1e9) if duration_s else None
        for conn, bt, raw in r.messages(connections=conns, start=start, stop=stop):
            if conn.topic == lidar_topic:
                scan = lidar.add(raw, bt, lambda: r.deserialize(raw, conn.msgtype))
                if scan is None:
                    continue
                n_kf += _process_scan(scan, sources, recs)
                n_scans += 1
                if time.time() - last_prog >= progress_every_s:
                    last_prog = time.time()
                    log("%6d scans  bag %.0f s  wall %.0f s  keyframes %d" % (n_scans, (bt - t0) * 1e-9, time.time() - tic, n_kf))
                continue
            m = r.deserialize(raw, conn.msgtype)
            stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if conn.topic == imu_topic:
                a = m.linear_acceleration
                acc = R_scan_imu @ np.array([a.x, a.y, a.z])
                for rec in recs:
                    rec.add_imu(stamp, acc)
            elif conn.topic == gnss_topic:
                fix = GnssFix(stamp, bt * 1e-9, int(m.status.status), int(m.status.service), float(m.latitude),
                              float(m.longitude), float(m.altitude), [float(v) for v in m.position_covariance],
                              int(m.position_covariance_type))
                for rec in recs:
                    rec.add_gnss(fix)
            elif conn.topic == wheel_topic:
                p, q = m.pose.pose.position, m.pose.pose.orientation
                yaw = np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                for rec in recs:
                    rec.add_wheel(stamp, p.x, p.y, yaw)
    paths = []
    for src, rec in zip(sources, recs):
        # the odometry stream until the end of the trajectory that was used
        _feed_odom(src, rec, src.traj.stamps[-1])
        stats = {"n_scans_decoded": n_scans, "wall_s": round(time.time() - tic, 1)}
        stats.update(lidar.stats())
        p = rec.close({"stats": stats})
        log("session %s: %s" % (src.name, p))
        paths.append(p)
    log("DONE: %d scans, %d keyframes, %.0f s wall, wheel odometry %s %s" % (
        n_scans, n_kf, time.time() - tic, "yes" if have_wheel else "absent", lidar.stats() or ""))
    return paths


def _feed_odom(src, rec, t_until):
    st, T = src.traj.stamps, src.traj.T
    i = src.odom_i
    while i < len(st) and st[i] <= t_until:
        rec.add_odom(st[i], T[i])
        i += 1
    src.odom_i = i


def _process_scan(scan, sources, recs):
    """Keyframe policy on each trajectory at the scan end; only keyframes (and the surface stream's scans: every
    n-th, ground rows only) are decoded and deskewed."""
    t_last = scan.t_end
    n = 0
    for src, rec in zip(sources, recs):
        _feed_odom(src, rec, t_last)
        T_ref, valid = src.traj.interpolate(t_last)
        if not valid[0]:
            rec.poll(t_last)
            continue
        reason = rec.wants_keyframe(t_last, T_ref[0])
        if rec.wants_surface(t_last, T_ref[0], is_keyframe=reason is not None):
            _surface_scan(scan, src, rec, t_last, T_ref[0])
        if reason is None:
            rec.poll(t_last)
            continue
        xyz, t_pts, attrs = scan.points()
        xyz_d, ok = deskew_points(xyz, t_pts, src.traj, t_last)
        if not ok:
            rec.poll(t_last)
            continue
        if rec.add_scan(t_last, T_ref[0], xyz_d, attrs, reason) is not None:
            n += 1
    return n


def _surface_scan(scan, src, rec, t_last, T_ref):
    g = scan.grid()
    if g is None:
        return
    v = g["valid"]
    t_col = np.where(v.any(axis=0), np.max(np.where(v, g["t"], -np.inf), axis=0), t_last)   # per-column time
    X, ok = deskew_columns(np.where(v[..., None], g["xyz"], 0.0), t_col, src.traj, t_last)
    if not ok:
        return
    rec.add_surface_scan(t_last, T_ref, X, g["rng"], g["refl"], v)


def kiss_time_offset(info_or_w=1024, fps=10.0):
    """KISS-ICP 1.x deskews to the end of the scan; husky_kiss.py stamps with the first column time."""
    w = info_or_w if isinstance(info_or_w, int) else info_or_w.format.columns_per_frame
    return (w - 1) / float(w) / fps


def imu_to_sensor_from_metadata(meta_text):
    """T_imu_sensor (sensor pose in the IMU frame, metres) from an Ouster metadata JSON."""
    import json
    d = json.loads(meta_text)
    m = d.get("imu_to_sensor_transform")
    if m is None:
        m = d.get("imu_intrinsics", {}).get("imu_to_sensor_transform")
    T = np.array(m, dtype=float).reshape(4, 4)
    T[:3, 3] *= 1e-3
    return inv(T)
