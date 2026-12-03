"""Sensor metadata helpers (no ROS): Ouster metadata digest and URDF frame lookup."""
import hashlib
import json
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from .geometry import pose_matrix, rot_to_quat

# keys that define the geometry/calibration of the scans (udp ports, hostname, status... are ignored)
_CALIB_KEYS = ("beam_altitude_angles", "beam_azimuth_angles", "lidar_origin_to_beam_origin_mm", "lidar_to_sensor_transform",
               "imu_to_sensor_transform", "lidar_mode", "prod_sn", "prod_line", "build_rev", "columns_per_frame",
               "pixels_per_column", "pixel_shift_by_row", "column_window", "beam_to_lidar_transform", "serial_number",
               "firmware_version")


def _flatten(d, out):
    if isinstance(d, dict):
        for k, v in d.items():
            if k in _CALIB_KEYS:
                out[k] = v
            else:
                _flatten(v, out)
    return out


def ouster_metadata_digest(text):
    """Digest of an Ouster metadata JSON (legacy or new format): file hash + hash of the calibration subset."""
    d = json.loads(text)
    sub = _flatten(d, {})
    calib = json.dumps(sub, sort_keys=True, separators=(",", ":"))
    return {"metadata_sha256": hashlib.sha256(text.encode() if isinstance(text, str) else text).hexdigest(),
            "calib_sha256": hashlib.sha256(calib.encode()).hexdigest(),
            "prod_line": sub.get("prod_line"), "serial": str(sub.get("prod_sn", sub.get("serial_number", ""))),
            "firmware": sub.get("build_rev", sub.get("firmware_version")), "mode": sub.get("lidar_mode")}


def _rpy_to_rot(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def urdf_fixed_transform(urdf_text, parent, child):
    """4x4 transform T_parent_child through the chain of joints of a URDF (string or YAML-quoted string, as dumped
    from /robot_description). Raises KeyError if child is not below parent."""
    try:
        y = yaml.safe_load(urdf_text)
        if isinstance(y, str):
            urdf_text = y
    except yaml.YAMLError:
        pass
    root = ET.fromstring(urdf_text)
    up = {}
    for j in root.findall("joint"):
        o = j.find("origin")
        xyz = [float(v) for v in (o.get("xyz", "0 0 0").split() if o is not None else [0, 0, 0])]
        rpy = [float(v) for v in (o.get("rpy", "0 0 0").split() if o is not None else [0, 0, 0])]
        T = np.eye(4)
        T[:3, :3] = _rpy_to_rot(*rpy)
        T[:3, 3] = xyz
        up[j.find("child").get("link")] = (j.find("parent").get("link"), T)
    T = np.eye(4)
    link = child
    while link != parent:
        if link not in up:
            raise KeyError("%s is not below %s in the URDF" % (child, parent))
        p, Tj = up[link]
        T = Tj @ T
        link = p
    return T


def tq_list(T):
    """4x4 -> [x, y, z, qx, qy, qz, qw] (plain floats, for YAML)."""
    q = rot_to_quat(T[:3, :3])
    return [round(float(v), 9) for v in list(T[:3, 3]) + list(q)]


def tq_matrix(lst):
    return pose_matrix(np.asarray(lst[:3], float), np.asarray(lst[3:7], float))
