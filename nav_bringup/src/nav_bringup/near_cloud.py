"""Fine obstacles near the robot (ROS-free; Python 3.8+): the cloud of /nav/live_traversability/near and the
measurements made on it (narrow passages, parking, the GUI).

The cloud (sensor_msgs/PointCloud2, frame odom, float32 x y z, stamped at the scan end, published with the live
layer's classification): one point per occupied 5 cm voxel of the body band (0.10-1.25 m over the floor) within
`near_radius_m` (5 m) of the robot. x y = the mean of the voxel's points (odom frame), z = the height over the floor,
not the odom z. It keeps what the robot saw lately, also what is now outside the sensor's view (objects lower than
~0.7 m beside the robot, seen while approaching) and the returns from 0.3 m on; what moved away is removed by the same
visibility test as the 0.2 m layer. The robot's own footprint is always empty: its body returns nothing, so the points
there are its own (or of something it stands under).

Frames: the functions take the points and the poses (x, y, yaw) in one frame (odom for the topic; the mission moves
the poses of the route into it)."""
import math

import numpy as np

BAND = (0.10, 1.25)        # body band over the floor (m): lower is floor / noise, higher passes over the robot
ROBOT = (0.99, 0.67)       # footprint length, width (m)
# The robot's outline by height: (h0, h1, length, width, x of its centre in base_link). The chassis is the whole
# footprint up to its top plate (0.42 m over the floor; URDF) + 8 cm; above it only the mast with the sensors stands
# (0.5 x 0.4 m around the LiDAR: an estimate, to be measured on the robot). Desk tops 0.7 m high reach within 3 cm of
# the chassis where the robot parks: the full footprint at every height would call that gap 0.72 m wide.
PROFILE = ((0.10, 0.50, 0.99, 0.67, 0.0), (0.50, 1.25, 0.50, 0.40, 0.0))


def from_cloud(msg):
    """(N, 3) float64 x y z of a PointCloud2 (rospy or rosbags message)."""
    from map_session_logger.pointcloud2 import cloud_to_arrays, xyz_of
    if int(msg.width) * max(int(msg.height), 1) == 0:
        return np.zeros((0, 3))
    return xyz_of(cloud_to_arrays(msg, ["x", "y", "z"]))


def pack(points):
    """float32 x y z bytes of (N, 3) points (PointCloud2 data, point_step 12)."""
    return np.ascontiguousarray(np.asarray(points, np.float32).reshape(-1, 3)).tobytes()


def to_robot(points, pose):
    """(N, 2) u (forward), v (left) of the points in the frame of pose (x, y, yaw)."""
    P = np.asarray(points, float)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = P[:, 0] - pose[0], P[:, 1] - pose[1]
    return np.c_[c * dx + s * dy, -s * dx + c * dy]


def in_band(points, h_min=BAND[0], h_max=BAND[1]):
    z = np.asarray(points, float)[:, 2]
    return (z >= h_min) & (z <= h_max)


def free_width(points, pose, u0=-0.05, u1=0.05, h_min=BAND[0], h_max=BAND[1], max_side_m=2.0):
    """Free space across the line through pose (x, y, yaw: the robot's, or a route pose) over the stretch u0..u1 along its
    heading (robot frame: u forward, v left; u0 = -2.0, u1 = 0.0: the 2 m behind the pose, the room of a straight
    reverse). The band points with u0 <= u <= u1 bound each side: left = the smallest v >= 0, right = the smallest -v
    of the points with v < 0, capped at max_side_m (nothing seen there). Returns a dict: width_m (left + right), left_m,
    right_m, centre_m ((left - right) / 2: where the middle of the free space is, to the left of the line when > 0) and
    n_left, n_right (points within max_side_m on each side: 0 = that side is open, or not seen)."""
    P = np.asarray(points, float).reshape(-1, 3)
    P = P[in_band(P, h_min, h_max)]
    uv = to_robot(P, pose) if len(P) else np.zeros((0, 2))
    m = (uv[:, 0] >= u0) & (uv[:, 0] <= u1) & (np.abs(uv[:, 1]) <= max_side_m)
    v = uv[m, 1]
    lv, rv = v[v >= 0], -v[v < 0]
    left = float(lv.min()) if len(lv) else float(max_side_m)
    right = float(rv.min()) if len(rv) else float(max_side_m)
    return {"width_m": round(left + right, 3), "left_m": round(left, 3), "right_m": round(right, 3),
            "centre_m": round((left - right) / 2.0, 3), "n_left": int(len(lv)), "n_right": int(len(rv))}


def widths_along(points, poses, half_m=0.125, h_min=BAND[0], h_max=BAND[1], max_side_m=2.0):
    """free_width at each pose of a path (K, 3), over +-half_m along it: (left (K,), right (K,), n_left (K,), n_right
    (K,)), sides capped at max_side_m."""
    Q = np.asarray(poses, float).reshape(-1, 3)
    P = np.asarray(points, float).reshape(-1, 3)
    P = P[in_band(P, h_min, h_max)]
    K = len(Q)
    left, right = np.full(K, float(max_side_m)), np.full(K, float(max_side_m))
    nl, nr = np.zeros(K, int), np.zeros(K, int)
    if K == 0 or len(P) == 0:
        return left, right, nl, nr
    lo, hi = Q[:, :2].min(0) - max_side_m - half_m, Q[:, :2].max(0) + max_side_m + half_m
    P = P[np.all((P[:, :2] >= lo) & (P[:, :2] <= hi), 1)]
    for k in range(K):
        uv = to_robot(P, Q[k])
        m = (np.abs(uv[:, 0]) <= half_m) & (np.abs(uv[:, 1]) <= max_side_m)
        v = uv[m, 1]
        if (v >= 0).any():
            left[k], nl[k] = v[v >= 0].min(), int((v >= 0).sum())
        if (v < 0).any():
            right[k], nr[k] = (-v[v < 0]).min(), int((v < 0).sum())
    return left, right, nl, nr


def clearance(points, poses, length=ROBOT[0], width=ROBOT[1], h_min=BAND[0], h_max=BAND[1], max_m=2.0):
    """Distance from the rectangular footprint at each pose (K, 3) to the nearest band point (0 when a point is inside
    it), capped at max_m: the room left along a path or a straight motion (straight_poses). (K,) array."""
    Q = np.asarray(poses, float).reshape(-1, 3)
    P = np.asarray(points, float).reshape(-1, 3)
    P = P[in_band(P, h_min, h_max)]
    out = np.full(len(Q), float(max_m))
    if len(Q) == 0 or len(P) == 0:
        return out
    r = math.hypot(length, width) / 2.0 + max_m
    lo, hi = Q[:, :2].min(0) - r, Q[:, :2].max(0) + r
    P = P[np.all((P[:, :2] >= lo) & (P[:, :2] <= hi), 1)]
    if len(P) == 0:
        return out
    for k in range(len(Q)):
        uv = to_robot(P, Q[k])
        du = np.maximum(np.abs(uv[:, 0]) - length / 2.0, 0.0)
        dv = np.maximum(np.abs(uv[:, 1]) - width / 2.0, 0.0)
        out[k] = min(float(np.min(np.hypot(du, dv))), max_m)
    return out


def straight_poses(pose, distance, step=0.05):
    """Poses (K, 3) of a straight motion of `distance` metres from pose along its heading (< 0: backwards)."""
    n = max(int(math.ceil(abs(distance) / step)), 1)
    d = np.linspace(0.0, distance, n + 1)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.c_[pose[0] + c * d, pose[1] + s * d, np.full(n + 1, float(pose[2]))]


def profile_clearance(points, poses, profile=PROFILE, max_m=2.0):
    """clearance with the robot's outline by height (PROFILE): the smallest over its bands. (K,) array."""
    Q = np.asarray(poses, float).reshape(-1, 3)
    out = np.full(len(Q), float(max_m))
    for h0, h1, length, width, dx in profile:
        Qb = Q.copy()
        Qb[:, 0] += dx * np.cos(Q[:, 2])
        Qb[:, 1] += dx * np.sin(Q[:, 2])
        out = np.minimum(out, clearance(points, Qb, length, width, h0, h1, max_m))
    return out


def profile_widths_along(points, poses, half_m=0.0, profile=PROFILE, max_side_m=1.0):
    """The room beside the robot at each pose of a path (K, 3), centred on it (points within its length / 2 + half_m
    along the pose: a wall 6 cm behind the rear bumper is not beside it), with its outline by height: (width
    (K,) = the robot's width + the room left + the room right, room_left (K,), room_right (K,), seen (K,) bool: each
    band that bounds the room has points within max_side_m on that side). The room of a side is the smallest over
    the bands of (free space - the band's half width); a side with nothing within max_side_m in any band gets
    max_side_m - half width."""
    Q = np.asarray(poses, float).reshape(-1, 3)
    wmax = max(b[3] for b in profile)
    rl = np.full(len(Q), np.inf)
    rr = np.full(len(Q), np.inf)
    nl, nr = np.zeros(len(Q), int), np.zeros(len(Q), int)
    for h0, h1, length, width, dx in profile:
        left, right, a, b = widths_along(points, Q, half_m + length / 2.0, h0, h1, max_side_m)
        hw = width / 2.0
        nl += a
        nr += b
        rl = np.minimum(rl, left - hw)
        rr = np.minimum(rr, right - hw)
    return wmax + rl + rr, rl, rr, (nl > 0) & (nr > 0)


def load_fine_map(vdir, lo=None, hi=None, band=BAND):
    """The version's fine map (tiles_fine/: 0.1 m voxels of the close points of fine-map zones) as (N, 3) float32 map
    x y + height over the products' ground (elevation ground_z per 0.2 m cell; cells without one take the nearest
    cell's), body band only; optionally only inside the box lo..hi (map xy). None without fine tiles."""
    import os
    import yaml
    from scipy import ndimage
    from umh_map_builder import products as PRD
    from umh_map_builder.mapgen import read_pcd
    idx = os.path.join(vdir, "tiles_fine", "index.yaml")
    if not os.path.exists(idx):
        return None
    with open(idx) as f:
        meta = yaml.safe_load(f)
    tm = float(meta["tile_m"])
    P = []
    for t in meta.get("tiles") or []:
        x0, y0 = t["ix"] * tm, t["iy"] * tm
        if lo is not None and (x0 > hi[0] or x0 + tm < lo[0] or y0 > hi[1] or y0 + tm < lo[1]):
            continue
        a = read_pcd(os.path.join(vdir, "tiles_fine", t["file"]))
        P.append(np.c_[a["x"], a["y"], a["z"]] if getattr(a, "dtype", None) is not None and a.dtype.names
                 else np.asarray(a)[:, :3])
    if not P:
        return None
    P = np.concatenate(P).astype(np.float64)
    if lo is not None:
        P = P[np.all((P[:, :2] >= lo) & (P[:, :2] <= hi), 1)]
    if not len(P):
        return None
    g, E = PRD.read_layers(vdir, "elevation", ["ground_z"], P[:, :2].min(0) - 1.0, P[:, :2].max(0) + 1.0)
    G = E["ground_z"]
    bad = ~np.isfinite(G)
    if bad.all():
        return None
    if bad.any():
        _, (jj, ii) = ndimage.distance_transform_edt(bad, return_indices=True)
        G = G[jj, ii]
    i, j, ok = g.index(P)
    P = P[ok]
    h = P[:, 2] - G[j[ok], i[ok]]
    m = (h >= band[0]) & (h <= band[1])
    return np.c_[P[m, :2], h[m]].astype(np.float32)
