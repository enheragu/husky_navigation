"""Synthetic map-voxel scenes for the product tests (curb, ramps, wall with a door lintel, tree with canopy, grass,
T-junction, mirror floor). Points are returned like the map tiles (record array x y z reflectivity intensity count
observations sessions) plus the robot poses (x, y, yaw, z of base_link) that drove the scene."""
import numpy as np

DT = np.dtype([("x", "f4"), ("y", "f4"), ("z", "f4"), ("reflectivity", "f4"), ("intensity", "f4"), ("count", "u2"),
               ("observations", "u2"), ("sessions", "u1")])
PAVED_REFL, GRASS_REFL = 6.0, 14.0
BASE_H = 0.132


def _rec(xyz, refl, obs=30, count=3):
    a = np.zeros(len(xyz), DT)
    a["x"], a["y"], a["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    a["reflectivity"] = refl
    a["intensity"] = np.asarray(refl) * 4
    a["count"] = count
    a["observations"] = obs
    a["sessions"] = 1
    return a


def _grid_pts(x0, x1, y0, y1, step=0.1, rng=None, jitter=0.03):
    x, y = np.meshgrid(np.arange(x0 + step / 2, x1, step), np.arange(y0 + step / 2, y1, step))
    p = np.c_[x.ravel(), y.ravel()]
    if rng is not None:
        p = p + rng.uniform(-jitter, jitter, p.shape)
    return p


def _box_surface(lo, hi, step=0.1):
    """Points on the vertical faces and the top of an axis-aligned box."""
    pts = []
    zs = np.arange(lo[2] + step / 2, hi[2], step)
    for x in np.arange(lo[0], hi[0] + 1e-9, step):
        for y in (lo[1], hi[1]):
            pts.append(np.c_[np.full(len(zs), x), np.full(len(zs), y), zs])
    for y in np.arange(lo[1], hi[1] + 1e-9, step):
        for x in (lo[0], hi[0]):
            pts.append(np.c_[np.full(len(zs), x), np.full(len(zs), y), zs])
    t = _grid_pts(lo[0], hi[0], lo[1], hi[1], step)
    pts.append(np.c_[t, np.full(len(t), hi[2])])
    if lo[2] > 0.3:                                             # underside of an elevated box (lintel)
        pts.append(np.c_[t, np.full(len(t), lo[2])])
    return np.concatenate(pts)


def path_poses(waypoints, step=0.5):
    """Straight segments through the waypoints (x, y, z_ground) -> (N, 4) base_link x, y, yaw, z."""
    out = []
    W = np.asarray(waypoints, float)
    for a, b in zip(W[:-1], W[1:]):
        n = max(1, int(np.hypot(*(b[:2] - a[:2])) / step))
        t = np.arange(n)[:, None] / n
        p = a + t * (b - a)
        yaw = np.arctan2(b[1] - a[1], b[0] - a[0])
        out.append(np.c_[p[:, 0], p[:, 1], np.full(n, yaw), p[:, 2] + BASE_H])
    last = W[-1]
    yaw = np.arctan2(W[-1, 1] - W[-2, 1], W[-1, 0] - W[-2, 0])
    out.append([[last[0], last[1], yaw, last[2] + BASE_H]])
    return np.concatenate(out)


def campus_scene(seed=0):
    """40 x 30 m: paved corridor y in [13, 17] (x 0..40) and paved arm x in [18, 22] (y 17..30) = a T-junction;
    grass elsewhere: south of the corridor raised by a 0.12 m curb, north behind a 2 m wall (opening at the arm with
    a lintel at 2.1-2.4 m); a tree (trunk r 0.15 m at (30, 10.5), canopy r 3.5 m at 2.6-4 m over the corridor);
    a 0.6 m bench-like box on the corridor's edge at (8, 16.4). The robot drove the corridor and half of the arm."""
    rng = np.random.default_rng(seed)
    parts = []
    g = _grid_pts(0, 40, 0, 30, 0.1, rng, 0.03)
    x, y = g[:, 0], g[:, 1]
    corridor = (y >= 13) & (y < 17)
    arm = (x >= 18) & (x < 22) & (y >= 17)
    paved = corridor | arm
    south = y < 13
    z = np.where(south, 0.12, 0.0)
    noise = rng.normal(0, 0.005, len(g))
    gz = z + noise
    grass = ~paved
    gz[grass] += rng.normal(0, 0.03, grass.sum())             # bumpy lawn
    refl = np.where(paved, PAVED_REFL, GRASS_REFL) + rng.normal(0, 1.0, len(g))
    parts.append(_rec(np.c_[g, gz], refl))
    # grass tufts 0.1-0.25 m
    tuft = grass & (rng.random(len(g)) < 0.06)
    th = rng.uniform(0.1, 0.25, tuft.sum())
    parts.append(_rec(np.c_[g[tuft], gz[tuft] + th], GRASS_REFL))
    # curb face
    xs = np.arange(0.05, 40, 0.1)
    for zz in (0.04, 0.08):
        parts.append(_rec(np.c_[xs, np.full(len(xs), 12.98), np.full(len(xs), zz)], 10.0))
    # wall along y = 17 .. 17.2 except the arm opening, 2 m high
    for x0, x1 in ((0.0, 18.0), (22.0, 40.0)):
        parts.append(_rec(_box_surface((x0, 17.0, 0.0), (x1, 17.2, 2.0)), 20.0))
    # lintel over the opening
    parts.append(_rec(_box_surface((17.8, 16.9, 2.1), (22.2, 17.3, 2.4)), 20.0))
    # tree trunk and canopy
    ang = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    for zz in np.arange(0.15, 2.6, 0.1):
        parts.append(_rec(np.c_[30 + 0.15 * np.cos(ang), 10.5 + 0.15 * np.sin(ang), np.full(24, 0.12 + zz)], 25.0))
    c = _grid_pts(26.5, 33.5, 7.0, 14.0, 0.15, rng, 0.05)
    c = c[np.hypot(c[:, 0] - 30, c[:, 1] - 10.5) < 3.5]
    for zz in (2.7, 3.2, 3.8):
        parts.append(_rec(np.c_[c, np.full(len(c), zz) + rng.normal(0, 0.1, len(c))], 30.0, obs=10))
    # bench-like box at the corridor edge
    parts.append(_rec(_box_surface((7.5, 16.2, 0.0), (8.5, 16.7, 0.6)), 15.0))
    pts = np.concatenate(parts)
    poses = path_poses([(1, 15, 0), (20, 15, 0), (39, 15, 0)])
    arm_poses = path_poses([(20, 15.5, 0), (20, 21, 0)])
    return pts, {"main": poses, "arm": arm_poses}


def ramp_scene(angle_deg, seed=1):
    """Flat ground x < 10, a ramp of angle_deg from x = 10 to 13, flat at the top; corridor y in [0, 6]."""
    rng = np.random.default_rng(seed)
    g = _grid_pts(0, 25, 0, 6, 0.1, rng, 0.03)
    t = np.tan(np.radians(angle_deg))
    z = np.clip(g[:, 0] - 10, 0, 3) * t + rng.normal(0, 0.005, len(g))
    pts = _rec(np.c_[g, z], PAVED_REFL)
    top = 3 * t
    poses = path_poses([(1, 3, 0), (10, 3, 0), (13, 3, top), (24, 3, top)])
    return pts, poses


def mirror_scene(seed=2):
    """Indoor corridor (floor z = 0, walls, ceiling 2.6 m) whose polished floor shows mirror images of the walls and
    ceiling below it (well supported, as the real ones are)."""
    rng = np.random.default_rng(seed)
    parts = []
    g = _grid_pts(0, 20, 0, 3, 0.1, rng, 0.03)
    keep = rng.random(len(g)) < 0.25                            # few real floor returns (grazing, polished)
    parts.append(_rec(np.c_[g[keep], rng.normal(0, 0.005, keep.sum())], 4.0, obs=8))
    walls = np.concatenate([_box_surface((0, -0.2, 0), (20, 0.0, 2.6)), _box_surface((0, 3.0, 0), (20, 3.2, 2.6))])
    parts.append(_rec(walls, 20.0, obs=40))
    ceil = _grid_pts(0, 20, 0, 3, 0.1)
    parts.append(_rec(np.c_[ceil, np.full(len(ceil), 2.6)], 20.0, obs=40))
    mirror = np.concatenate([walls, np.c_[ceil, np.full(len(ceil), 2.6)]])
    m = mirror.copy()
    m[:, 2] = -m[:, 2]
    m[:, 1] = np.clip(m[:, 1], 0.05, 2.95)                      # seen through the floor of the corridor
    parts.append(_rec(m, 15.0, obs=30))
    poses = path_poses([(1, 1.5, 0), (19, 1.5, 0)])
    return np.concatenate(parts), poses
