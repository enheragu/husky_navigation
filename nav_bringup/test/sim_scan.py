"""Synthetic Ouster-like scans for the nav_bringup tests and the closed-loop simulator: 128 rings over +-22.5 deg,
`cols` columns, ray-cast against axis-aligned boxes and the ground plane z = 0 (umh_map_builder/test/sim_world.ray_cast).
Also sets sys.path for the repo's packages (no catkin needed)."""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.join(HERE, "..", "..")
for p in ("nav_bringup/src", "umh_map_builder/src", "map_session_logger/src", "umh_map_builder/test"):
    q = os.path.join(REPO, p)
    if q not in sys.path:
        sys.path.insert(0, q)

from sim_world import ray_cast  # noqa: E402

N_RINGS = 128


def beam_dirs(cols=512, fov_deg=45.0, n_rings=N_RINGS):
    """Unit ray directions (n_rings * cols, 3) in the sensor frame (row-major by ring, ring 0 = top) + ring / col."""
    el = np.radians(np.linspace(fov_deg / 2, -fov_deg / 2, n_rings))
    az = np.linspace(np.pi, -np.pi, cols, endpoint=False)
    E, A = np.meshgrid(el, az, indexing="ij")
    d = np.stack([np.cos(E) * np.cos(A), np.cos(E) * np.sin(A), np.sin(E)], -1).reshape(-1, 3)
    ring = np.repeat(np.arange(n_rings), cols)
    col = np.tile(np.arange(cols), n_rings)
    return d, ring, col


def scan(sensor_xyz, yaw, boxes, cols=512, max_range=40.0, noise=0.0, rng=None):
    """Scan from a level sensor at sensor_xyz with heading yaw. Returns (P_sensor (M, 3), ring (M,), col (M,),
    P_world (M, 3)) for the rays that hit something."""
    d, ring, col = beam_dirs(cols)
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    dw = d @ R.T
    o = np.asarray(sensor_xyz, float)
    r = ray_cast(o, dw, boxes, max_range=max_range)
    ok = np.isfinite(r)
    if noise > 0:
        rng = rng or np.random.default_rng(0)
        r = r + rng.normal(0, noise, len(r))
    Pw = o + dw[ok] * r[ok, None]
    Ps = d[ok] * r[ok, None]
    return Ps, ring[ok], col[ok], Pw


def box(x0, x1, y0, y1, z0, z1):
    return (np.array([x0, y0, z0], float), np.array([x1, y1, z1], float))


def pose(x, y, yaw, z=0.0):
    T = np.eye(4)
    c, s = np.cos(yaw), np.sin(yaw)
    T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    T[:3, 3] = [x, y, z]
    return T
