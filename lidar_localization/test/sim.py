"""Synthetic map / LiDAR for the lidar_localization tests (reuses umh_map_builder/test/sim_world.py: a ray-cast box
world around a 100 x 60 m block). Provides a MapVersion-like object built from simulated scans."""
import os
import sys

import numpy as np
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
for p in ("../src", "../../map_session_logger/src", "../../umh_map_builder/src", "../../umh_map_builder/test"):
    sys.path.insert(0, os.path.join(HERE, p))

import sim_world as W  # noqa: E402
from map_session_logger.geometry import pose_matrix, transform, voxel_downsample  # noqa: E402
from umh_map_builder.geodesy import EnuFrame  # noqa: E402

SENSOR = pose_matrix(np.array([0.0, 0.0, W.SENSOR_H]), np.array([0, 0, 0, 1.0]))   # body (= sensor) in base_link
DIRS = W.beam_dirs(32, 360)


def scan(T_world_body, boxes, voxel=0.5):
    """Simulated deskewed scan in the body frame, voxel-downsampled like FAST-LIO's /fastlio/cloud_registered."""
    o = T_world_body[:3, 3]
    dw = DIRS @ T_world_body[:3, :3].T
    r = W.ray_cast(o, dw, boxes)
    ok = np.isfinite(r) & (r > 1.0)
    pts = DIRS[ok] * r[ok][:, None]
    return voxel_downsample(pts, voxel)[0] if voxel else pts


class FakeMap(object):
    """The parts of maps.MapVersion the localizer uses, from simulated scans along a ground-truth path."""

    def __init__(self, boxes, T_base_path, step=10, voxel=0.2):
        self.version = "sim"
        self.enu = EnuFrame(*W.ORIGIN)
        T_body = T_base_path[::step] @ SENSOR
        pts = [transform(T, scan(T, boxes, voxel=None)) for T in T_body]
        self.points = voxel_downsample(np.concatenate(pts), voxel)[0]
        self.tree = cKDTree(self.points[:, :2])
        self.kf_T = T_body
        self.kf_tree = cKDTree(T_body[:, :2, 3])
        self.n_points = len(self.points)
        self.sessions = ["sim"]

    def points_near(self, xy, radius):
        return self.points[self.tree.query_ball_point(np.asarray(xy, float)[:2], radius)]

    def coverage_distance(self, xy):
        return float(self.kf_tree.query(np.asarray(xy, float)[:2])[0])

    def sensor_z_near(self, xy, radius=15.0):
        return float(self.kf_T[self.kf_tree.query(np.asarray(xy, float)[:2])[1], 2, 3])


def imu_acc(T_world_body, bias=(0.24, 0.0, 0.0)):
    """Accelerometer at rest (specific force) in the body frame."""
    return T_world_body[:3, :3].T @ np.array([0.0, 0.0, 9.81]) + np.asarray(bias)
