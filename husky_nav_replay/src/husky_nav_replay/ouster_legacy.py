"""Exact re-implementation of what ouster_ros 0.5.2 (ouster-ros c3ff19c, ouster-sdk submodule a12011a) does with the
OS1-128 LEGACY packets on the Husky: metadata, XYZ look-up table, scan batching, point cloud layout and IMU conversion.

No ROS and no ouster-sdk here (numpy + stdlib only, Python 3.8+). `decoder.py` uses ouster-sdk for the packet
batching by default and this module as the reference / fallback.

Sources (read 2026-12-01):
  ouster-ros c3ff19c  include/ouster_ros/point.h, src/ros.cpp (scan_to_cloud, packet_to_imu_msg),
                      src/os_cloud_nodelet.cpp (stamps: TIME_FROM_PTP_1588 -> sensor time)
  ouster-sdk a12011a  ouster_client/src/lidar_scan.cpp (make_xyz_lut, cartesian, ScanBatcher),
                      ouster_client/src/parsing.cpp (legacy field table, IMU packet accessors)
"""
import json
import math
import struct

import numpy as np

RANGE_UNIT = 0.001  # sensor::range_unit (mm -> m)
STANDARD_G = 9.80665

# --- ouster_ros::Point (EIGEN_ALIGN16, sizeof 48) ---------------------------------------------------------------
# PCL_ADD_POINT4D = float data[4] (x, y, z, 1.0f); then intensity, t, reflectivity, ring, ambient, range.
# sensor_msgs/PointField datatypes: UINT8=2, UINT16=4, UINT32=6, FLOAT32=7.
POINT_STEP = 48
POINT_FIELDS = (  # (name, offset, datatype, count), in the order pcl::toROSMsg emits them
    ("x", 0, 7, 1),
    ("y", 4, 7, 1),
    ("z", 8, 7, 1),
    ("intensity", 16, 7, 1),
    ("t", 20, 6, 1),
    ("reflectivity", 24, 4, 1),
    ("ring", 26, 2, 1),
    ("ambient", 28, 4, 1),
    ("range", 32, 6, 1),
)
POINT_DTYPE = np.dtype({
    "names": ["x", "y", "z", "w", "intensity", "t", "reflectivity", "ring", "ambient", "range"],
    "formats": ["<f4", "<f4", "<f4", "<f4", "<f4", "<u4", "<u2", "u1", "<u2", "<u4"],
    "offsets": [0, 4, 8, 12, 16, 20, 24, 26, 28, 32],
    "itemsize": POINT_STEP,
})

# IMU covariances set by ouster_ros 0.5.2 packet_to_imu_msg
IMU_ORIENTATION_COV = (-1.0,) * 9
IMU_GYRO_COV = (6e-4, 0.0, 0.0, 0.0, 6e-4, 0.0, 0.0, 0.0, 6e-4)
IMU_ACCEL_COV = (0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01)

_IMU_STRUCT = struct.Struct("<QQQ6f")  # sys_ts, accel_ts, gyro_ts, la_x, la_y, la_z, av_x, av_y, av_z (48 bytes)


class SensorMeta(object):
    """The subset of the (legacy, fw 2.1) metadata JSON that the cloud and IMU conversion need."""

    def __init__(self, meta):
        if isinstance(meta, str):
            meta = json.loads(meta)
        self.raw = meta
        fmt = meta.get("data_format", {})
        profile = fmt.get("udp_profile_lidar", "LEGACY")
        if profile != "LEGACY":
            raise ValueError("only the LEGACY lidar profile is supported (metadata says %s)" % profile)
        self.w = int(fmt["columns_per_frame"])
        self.h = int(fmt["pixels_per_column"])
        self.cpp = int(fmt["columns_per_packet"])
        self.lidar_mode = meta.get("lidar_mode", "")
        self.altitude_deg = [float(a) for a in meta["beam_altitude_angles"]]
        self.azimuth_deg = [float(a) for a in meta["beam_azimuth_angles"]]
        self.beam_origin_mm = float(meta["lidar_origin_to_beam_origin_mm"])
        self.lidar_to_sensor = np.array(meta["lidar_to_sensor_transform"], dtype=np.float64).reshape(4, 4)  # mm
        self.imu_to_sensor = np.array(meta["imu_to_sensor_transform"], dtype=np.float64).reshape(4, 4)  # mm
        if len(self.altitude_deg) != self.h or len(self.azimuth_deg) != self.h:
            raise ValueError("beam angle tables do not match pixels_per_column")
        self.col_size = 16 + self.h * 12 + 4
        self.lidar_packet_size = self.cpp * self.col_size
        self.imu_packet_size = 48

    @classmethod
    def from_file(cls, path):
        with open(path) as f:
            return cls(f.read())


def make_xyz_lut(meta):
    """Port of ouster::make_xyz_lut (a12011a) with transform = lidar_to_sensor_transform: points in os_sensor (m).
    Returns (direction, offset), both (h*w, 3) float64, row index = u * w + v (staggered layout)."""
    w, h = meta.w, meta.h
    v = np.arange(w, dtype=np.float64)
    azimuth_radians = math.pi * 2.0 / w
    encoder = np.broadcast_to(2.0 * math.pi - v * azimuth_radians, (h, w)).reshape(-1)
    azimuth = np.broadcast_to((-np.array(meta.azimuth_deg) * math.pi / 180.0)[:, None], (h, w)).reshape(-1)
    altitude = np.broadcast_to((np.array(meta.altitude_deg) * math.pi / 180.0)[:, None], (h, w)).reshape(-1)
    direction = np.empty((w * h, 3))
    direction[:, 0] = np.cos(encoder + azimuth) * np.cos(altitude)
    direction[:, 1] = np.sin(encoder + azimuth) * np.cos(altitude)
    direction[:, 2] = np.sin(altitude)
    offset = np.empty((w * h, 3))
    offset[:, 0] = np.cos(encoder) - direction[:, 0]
    offset[:, 1] = np.sin(encoder) - direction[:, 1]
    offset[:, 2] = -direction[:, 2]
    offset *= meta.beam_origin_mm
    rot = meta.lidar_to_sensor[:3, :3].T
    trans = meta.lidar_to_sensor[:3, 3]
    direction = direction.dot(rot)
    offset = offset.dot(rot) + trans
    return direction * RANGE_UNIT, offset * RANGE_UNIT


def cartesian(range_mm, lut):
    """ouster::cartesian: dir * range (+ offset only where that component is non-zero, so range 0 -> (0, 0, 0))."""
    direction, offset = lut
    nooffset = direction * np.asarray(range_mm, dtype=np.float64).reshape(-1)[:, None]
    return np.where(nooffset == 0.0, nooffset, nooffset + offset)


class Scan(object):
    """One batched frame, staggered, (h, w) images like ouster::LidarScan with the LEGACY fields."""
    __slots__ = ("frame_id", "range", "signal", "reflectivity", "near_ir", "timestamp", "measurement_id", "status")

    def __init__(self, h, w):
        self.frame_id = -1
        self.range = np.zeros((h, w), np.uint32)
        self.signal = np.zeros((h, w), np.uint16)
        self.reflectivity = np.zeros((h, w), np.uint16)
        self.near_ir = np.zeros((h, w), np.uint16)
        self.timestamp = np.zeros(w, np.uint64)
        self.measurement_id = np.zeros(w, np.uint16)
        self.status = np.zeros(w, np.uint32)

    def zero_cols(self, start, end):
        if end <= start:
            return
        for img in (self.range, self.signal, self.reflectivity, self.near_ir):
            img[:, start:end] = 0
        self.timestamp[start:end] = 0
        self.measurement_id[start:end] = 0
        self.status[start:end] = 0


def column_dtype(h):
    """Legacy measurement block: header (ts u64, m_id u16, f_id u16, encoder u32), h pixels of 12 bytes, status u32."""
    pixel = np.dtype({"names": ["range", "reflectivity", "signal", "near_ir"],
                      "formats": ["<u4", "<u2", "<u2", "<u2"], "offsets": [0, 4, 6, 8], "itemsize": 12})
    return np.dtype({"names": ["ts", "m_id", "f_id", "encoder", "px", "status"],
                     "formats": ["<u8", "<u2", "<u2", "<u4", (pixel, (h,)), "<u4"],
                     "offsets": [0, 8, 10, 12, 16, 16 + 12 * h], "itemsize": 16 + 12 * h + 4})


class LegacyScanBatcher(object):
    """Port of ouster::ScanBatcher::operator() (a12011a) for the LEGACY profile.

    Call it with consecutive packet buffers and one Scan; it returns True when that Scan holds a complete frame
    (signalled by the first packet of the next frame, which is cached and applied on the next call)."""

    def __init__(self, meta):
        self.w, self.h, self.cpp = meta.w, meta.h, meta.cpp
        self.packet_size = meta.lidar_packet_size
        self.cols = column_dtype(self.h)
        self.next_m_id = 0
        self.cache = None

    def __call__(self, buf, ls):
        if self.cache is not None:
            cached, self.cache = self.cache, None
            ls.frame_id = -1
            self(cached, ls)
        if len(buf) < self.packet_size:
            raise ValueError("lidar packet too short: %d < %d" % (len(buf), self.packet_size))
        cols = np.frombuffer(buf, dtype=self.cols, count=self.cpp)
        f_id = int(cols["f_id"][0])
        if ls.frame_id == -1:
            self.next_m_id = 0
            ls.frame_id = f_id
        elif ls.frame_id == f_id + 1:
            return False  # reordered packet from the previous frame
        elif ls.frame_id != f_id:
            ls.zero_cols(self.next_m_id, self.w)
            self.cache = bytes(buf[:self.packet_size])
            return True
        for icol in range(self.cpp):
            c = cols[icol]
            m_id = int(c["m_id"])
            status = int(c["status"])
            if not (status & 0x01) or m_id >= self.w:
                continue
            if m_id >= self.next_m_id:
                ls.zero_cols(self.next_m_id, m_id)
                self.next_m_id = m_id + 1
            ls.timestamp[m_id] = c["ts"]
            ls.measurement_id[m_id] = m_id
            ls.status[m_id] = status
            px = c["px"]
            ls.range[:, m_id] = px["range"] & 0x000FFFFF
            ls.reflectivity[:, m_id] = px["reflectivity"]
            ls.signal[:, m_id] = px["signal"]
            ls.near_ir[:, m_id] = px["near_ir"]
        return False


def scan_stamp_ns(timestamp):
    """Cloud stamp in TIME_FROM_PTP_1588 mode: the first non-zero column timestamp, None if there is none."""
    nz = np.flatnonzero(timestamp)
    if nz.size == 0:
        return None
    return int(timestamp[nz[0]])


def scan_to_points(range_mm, signal, reflectivity, near_ir, timestamp, lut, scan_ts=None):
    """ouster_ros::scan_to_cloud (0.5.2) for return 0. Returns (stamp_ns, structured array of h*w POINT_DTYPE),
    row-major by ring (index u * w + v), or (None, None) if the scan has no valid column."""
    if scan_ts is None:
        scan_ts = scan_stamp_ns(timestamp)
        if scan_ts is None:
            return None, None
    h, w = range_mm.shape
    xyz = cartesian(range_mm, lut).astype(np.float32)
    pts = np.zeros(h * w, dtype=POINT_DTYPE)
    pts["x"] = xyz[:, 0]
    pts["y"] = xyz[:, 1]
    pts["z"] = xyz[:, 2]
    pts["w"] = 1.0
    pts["intensity"] = np.asarray(signal, dtype=np.float32).reshape(-1)
    # int64(timestamp[v] - scan_ts) static_cast to uint32: wraps (missing columns have timestamp 0)
    t_col = (np.asarray(timestamp).astype(np.int64) - np.int64(scan_ts)).astype(np.uint64) & np.uint64(0xFFFFFFFF)
    pts["t"] = np.broadcast_to(t_col.astype(np.uint32), (h, w)).reshape(-1)
    pts["reflectivity"] = np.asarray(reflectivity).astype(np.uint16).reshape(-1)
    pts["ring"] = np.repeat(np.arange(h, dtype=np.uint8), w)
    pts["ambient"] = np.asarray(near_ir).astype(np.uint16).reshape(-1)
    pts["range"] = np.asarray(range_mm).astype(np.uint32).reshape(-1)
    return scan_ts, pts


class ImuSample(object):
    __slots__ = ("stamp_ns", "accel", "gyro")

    def __init__(self, stamp_ns, accel, gyro):
        self.stamp_ns, self.accel, self.gyro = stamp_ns, accel, gyro


def imu_from_values(gyro_ts, la, av):
    """packet_to_imu_msg (0.5.2): accel g -> m/s^2, gyro deg/s -> rad/s, in the same double-precision order as C++."""
    accel = tuple(float(a) * STANDARD_G for a in la)
    gyro = tuple(float(g) * math.pi / 180.0 for g in av)
    return ImuSample(int(gyro_ts), accel, gyro)


def imu_from_packet(buf):
    """Legacy IMU packet (48 bytes): stamp = gyro timestamp (TIME_FROM_PTP_1588)."""
    _sys_ts, _accel_ts, gyro_ts, lax, lay, laz, avx, avy, avz = _IMU_STRUCT.unpack_from(bytes(buf[:48]))
    return imu_from_values(gyro_ts, (lax, lay, laz), (avx, avy, avz))


def transform_to_xyz_quat(mat_mm):
    """ouster_ros::transform_to_tf_msg: 4x4 (translation in mm) -> (xyz in m, quaternion x, y, z, w)."""
    m = np.asarray(mat_mm, dtype=np.float64).reshape(4, 4)
    return tuple(m[:3, 3] * 1e-3), rotation_to_quaternion(m[:3, :3])


def rotation_to_quaternion(r):
    r = np.asarray(r, dtype=np.float64)
    tr = r[0, 0] + r[1, 1] + r[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = ((r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s, 0.25 * s)
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2
        q = (0.25 * s, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s, (r[2, 1] - r[1, 2]) / s)
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2
        q = ((r[0, 1] + r[1, 0]) / s, 0.25 * s, (r[1, 2] + r[2, 1]) / s, (r[0, 2] - r[2, 0]) / s)
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2
        q = ((r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, 0.25 * s, (r[1, 0] - r[0, 1]) / s)
    if q[3] < 0:
        q = tuple(-c for c in q)
    return tuple(float(c) for c in q)
