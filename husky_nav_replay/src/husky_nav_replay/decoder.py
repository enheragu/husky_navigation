"""Packet -> scan -> ouster_ros 0.5.2 point cloud / IMU, with ouster-sdk doing the packet batching (backend "sdk",
default) or the exact numpy port of ouster_ros 0.5.2's batcher (backend "numpy", reference and fallback).

No ROS imports: the ROS node (nodes/ouster_replay_node) and the offline tools wrap this.
ouster-sdk API differences handled here: 0.11/0.12 (`ouster.sdk.client`, enum ChanField, PacketFormat.from_info)
and >= 0.13 (`ouster.sdk.core`, string field names, PacketFormat(info)).
"""
import numpy as np

from husky_nav_replay import ouster_legacy as ol


def load_sdk():
    """Returns (module, api) for the installed ouster-sdk, or raises ImportError."""
    try:
        from ouster.sdk import core as sdk  # ouster-sdk >= 0.13
        return sdk, "core"
    except ImportError:
        from ouster.sdk import client as sdk  # ouster-sdk 0.11 / 0.12
        from ouster.sdk.client import core as client_core
        for name in ("PacketFormat", "ScanBatcher", "LidarScan"):
            if not hasattr(sdk, name):
                setattr(sdk, name, getattr(client_core, name))
        return sdk, "client"


def sdk_version():
    try:
        from importlib import metadata  # stdlib since 3.8
        return metadata.version("ouster-sdk")
    except Exception:
        return "unknown"


class _SdkBatcher(object):
    """ouster-sdk ScanBatcher fed with raw packet buffers; yields the LEGACY fields as numpy arrays."""

    def __init__(self, meta_json, meta):
        sdk, api = load_sdk()
        self.sdk, self.api = sdk, api
        self.info = sdk.SensorInfo(meta_json)
        if hasattr(sdk.PacketFormat, "from_info"):
            self.pf = sdk.PacketFormat.from_info(self.info)
        else:
            self.pf = sdk.PacketFormat(self.info)
        if self.pf.lidar_packet_size != meta.lidar_packet_size:
            raise ValueError("ouster-sdk packet size %d != %d" % (self.pf.lidar_packet_size, meta.lidar_packet_size))
        self.w, self.h, self.cpp = meta.w, meta.h, meta.cpp
        self.batch = sdk.ScanBatcher(self.w, self.pf)
        cf = getattr(sdk, "ChanField", None)
        self.fields = {n: (getattr(cf, n) if (cf is not None and hasattr(cf, n)) else n)
                       for n in ("RANGE", "SIGNAL", "REFLECTIVITY", "NEAR_IR")}
        self.n = meta.lidar_packet_size
        self.packet_api = None  # "raw" (0.11: batcher takes a buffer) or "packet" (>= 0.13: needs a LidarPacket)
        self.ls = self._new_scan()

    def _new_scan(self):
        return self.sdk.LidarScan(self.h, self.w, self.info.format.udp_profile_lidar, self.cpp)

    def _feed(self, buf):
        raw = np.frombuffer(buf, dtype=np.uint8, count=self.n)  # PacketMsg buffers carry one extra byte
        if self.packet_api != "packet":
            try:
                r = self.batch(raw, self.ls)
                self.packet_api = "raw"
                return r
            except TypeError:
                if self.packet_api == "raw":
                    raise
                self.packet_api = "packet"
        pkt = self.sdk.LidarPacket(self.n)
        pkt.buf[:] = raw
        return self.batch(pkt, self.ls)

    def __call__(self, buf):
        """Returns a complete ol.Scan or None."""
        if not self._feed(buf):
            return None
        ls, self.ls = self.ls, self._new_scan()
        s = ol.Scan.__new__(ol.Scan)
        s.frame_id = int(ls.frame_id)
        s.range = np.array(ls.field(self.fields["RANGE"]), dtype=np.uint32)
        s.signal = np.array(ls.field(self.fields["SIGNAL"]))
        s.reflectivity = np.array(ls.field(self.fields["REFLECTIVITY"]))
        s.near_ir = np.array(ls.field(self.fields["NEAR_IR"]))
        s.timestamp = np.array(ls.timestamp, dtype=np.uint64)
        s.measurement_id = np.array(ls.measurement_id)
        s.status = np.array(ls.status)
        return s

    def imu(self, buf):
        b = np.frombuffer(buf, dtype=np.uint8)
        pf = self.pf
        return ol.imu_from_values(pf.imu_gyro_ts(b), (pf.imu_la_x(b), pf.imu_la_y(b), pf.imu_la_z(b)),
                                  (pf.imu_av_x(b), pf.imu_av_y(b), pf.imu_av_z(b)))


class _NumpyBatcher(object):
    """Exact numpy port of the ouster_ros 0.5.2 / ouster-sdk a12011a batcher (one Scan reused, like OusterCloud)."""

    def __init__(self, meta):
        self.meta = meta
        self.batch = ol.LegacyScanBatcher(meta)
        self.ls = ol.Scan(meta.h, meta.w)

    def __call__(self, buf):
        if not self.batch(buf, self.ls):
            return None
        out = ol.Scan.__new__(ol.Scan)
        for k in ol.Scan.__slots__:
            v = getattr(self.ls, k)
            setattr(out, k, v.copy() if isinstance(v, np.ndarray) else v)
        return out

    def imu(self, buf):
        return ol.imu_from_packet(buf)


class OusterDecoder(object):
    """Feed raw /ouster/lidar_packets and /ouster/imu_packets buffers; get what ouster_ros 0.5.2 publishes."""

    def __init__(self, meta_json, backend="sdk"):
        self.meta = ol.SensorMeta(meta_json)
        self.lut = ol.make_xyz_lut(self.meta)
        if backend == "sdk":
            self.impl = _SdkBatcher(meta_json, self.meta)
        elif backend == "numpy":
            self.impl = _NumpyBatcher(self.meta)
        else:
            raise ValueError("backend must be 'sdk' or 'numpy'")
        self.backend = backend
        self.scans = 0
        self.packets = 0

    @classmethod
    def from_file(cls, path, backend="sdk"):
        with open(path) as f:
            return cls(f.read(), backend)

    def add_lidar_packet(self, buf):
        """Returns a complete Scan (the previous frame) or None."""
        self.packets += 1
        scan = self.impl(buf)
        if scan is not None:
            self.scans += 1
        return scan

    def scan_to_points(self, scan):
        """(stamp_ns, structured POINT_DTYPE array of h*w) exactly as ouster_ros 0.5.2, or (None, None)."""
        return ol.scan_to_points(scan.range, scan.signal, scan.reflectivity, scan.near_ir, scan.timestamp, self.lut)

    def imu(self, buf):
        return self.impl.imu(buf)
