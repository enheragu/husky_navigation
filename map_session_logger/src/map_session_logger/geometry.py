"""SE(3)/SO(3) helpers and point-cloud utilities on plain numpy (no ROS; Python 3.8+).

Conventions: quaternions are (x, y, z, w) like ROS/TUM; poses are 4x4 homogeneous matrices T_a_b
(maps points from frame b to frame a); rotation vectors are axis * angle.
"""
import numpy as np


def skew(v):
    v = np.asarray(v, dtype=float)
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def quat_to_rot(q):
    """(..., 4) quaternions (x, y, z, w) -> (..., 3, 3) rotation matrices (normalizes the input)."""
    q = np.asarray(q, dtype=float)
    q = q / np.linalg.norm(q, axis=-1, keepdims=True)
    x, y, z, w = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    R = np.empty(q.shape[:-1] + (3, 3))
    R[..., 0, 0] = 1 - 2 * (y * y + z * z)
    R[..., 0, 1] = 2 * (x * y - z * w)
    R[..., 0, 2] = 2 * (x * z + y * w)
    R[..., 1, 0] = 2 * (x * y + z * w)
    R[..., 1, 1] = 1 - 2 * (x * x + z * z)
    R[..., 1, 2] = 2 * (y * z - x * w)
    R[..., 2, 0] = 2 * (x * z - y * w)
    R[..., 2, 1] = 2 * (y * z + x * w)
    R[..., 2, 2] = 1 - 2 * (x * x + y * y)
    return R


def rot_to_quat(R):
    """(..., 3, 3) rotation matrices -> (..., 4) quaternions (x, y, z, w), w >= 0 (Shepperd's method)."""
    R = np.asarray(R, dtype=float)
    shp = R.shape[:-2]
    R = R.reshape(-1, 3, 3)
    q = np.empty((R.shape[0], 4))
    tr = R[:, 0, 0] + R[:, 1, 1] + R[:, 2, 2]
    diag = np.stack([R[:, 0, 0], R[:, 1, 1], R[:, 2, 2]], axis=1)
    case = np.where(tr > diag.max(axis=1), 3, diag.argmax(axis=1))
    for c in range(4):
        m = case == c
        if not m.any():
            continue
        r = R[m]
        if c == 3:
            s = np.sqrt(1.0 + r[:, 0, 0] + r[:, 1, 1] + r[:, 2, 2]) * 2
            q[m] = np.stack([(r[:, 2, 1] - r[:, 1, 2]) / s, (r[:, 0, 2] - r[:, 2, 0]) / s,
                             (r[:, 1, 0] - r[:, 0, 1]) / s, 0.25 * s], axis=1)
        elif c == 0:
            s = np.sqrt(1.0 + r[:, 0, 0] - r[:, 1, 1] - r[:, 2, 2]) * 2
            q[m] = np.stack([0.25 * s, (r[:, 0, 1] + r[:, 1, 0]) / s,
                             (r[:, 0, 2] + r[:, 2, 0]) / s, (r[:, 2, 1] - r[:, 1, 2]) / s], axis=1)
        elif c == 1:
            s = np.sqrt(1.0 + r[:, 1, 1] - r[:, 0, 0] - r[:, 2, 2]) * 2
            q[m] = np.stack([(r[:, 0, 1] + r[:, 1, 0]) / s, 0.25 * s,
                             (r[:, 1, 2] + r[:, 2, 1]) / s, (r[:, 0, 2] - r[:, 2, 0]) / s], axis=1)
        else:
            s = np.sqrt(1.0 + r[:, 2, 2] - r[:, 0, 0] - r[:, 1, 1]) * 2
            q[m] = np.stack([(r[:, 0, 2] + r[:, 2, 0]) / s, (r[:, 1, 2] + r[:, 2, 1]) / s,
                             0.25 * s, (r[:, 1, 0] - r[:, 0, 1]) / s], axis=1)
    q *= np.where(q[:, 3:4] < 0, -1.0, 1.0)
    q /= np.linalg.norm(q, axis=1, keepdims=True)
    return q.reshape(shp + (4,))


def pose_matrix(t, q):
    """Translation (..., 3) + quaternion (..., 4) -> (..., 4, 4)."""
    t = np.asarray(t, dtype=float)
    T = np.zeros(t.shape[:-1] + (4, 4))
    T[..., :3, :3] = quat_to_rot(q)
    T[..., :3, 3] = t
    T[..., 3, 3] = 1.0
    return T


def matrix_to_tq(T):
    """(..., 4, 4) -> translation (..., 3), quaternion (..., 4)."""
    T = np.asarray(T, dtype=float)
    return T[..., :3, 3].copy(), rot_to_quat(T[..., :3, :3])


def inv(T):
    """Inverse of (..., 4, 4) rigid transforms."""
    T = np.asarray(T, dtype=float)
    Ti = np.zeros_like(T)
    Rt = np.swapaxes(T[..., :3, :3], -1, -2)
    Ti[..., :3, :3] = Rt
    Ti[..., :3, 3] = -np.einsum("...ij,...j->...i", Rt, T[..., :3, 3])
    Ti[..., 3, 3] = 1.0
    return Ti


def so3_exp(w):
    """Rotation vectors (..., 3) -> rotation matrices (..., 3, 3) (Rodrigues)."""
    w = np.asarray(w, dtype=float)
    th = np.linalg.norm(w, axis=-1)[..., None, None]
    K = np.zeros(w.shape[:-1] + (3, 3))
    K[..., 0, 1], K[..., 0, 2], K[..., 1, 2] = -w[..., 2], w[..., 1], -w[..., 0]
    K[..., 1, 0], K[..., 2, 0], K[..., 2, 1] = w[..., 2], -w[..., 1], w[..., 0]
    small = th < 1e-9
    ths = np.where(small, 1.0, th)
    A = np.where(small, 1.0, np.sin(ths) / ths)
    B = np.where(small, 0.5, (1 - np.cos(ths)) / ths ** 2)
    return np.eye(3) + A * K + B * (K @ K)


def so3_log(R):
    """Rotation matrices (..., 3, 3) -> rotation vectors (..., 3)."""
    return quat_to_rotvec(rot_to_quat(R))


def quat_to_rotvec(q):
    q = np.asarray(q, dtype=float)
    q = q * np.where(q[..., 3:4] < 0, -1.0, 1.0)
    s = np.linalg.norm(q[..., :3], axis=-1)
    ang = 2 * np.arctan2(s, q[..., 3])
    scale = np.where(s < 1e-12, 2.0, ang / np.where(s < 1e-12, 1.0, s))
    return q[..., :3] * scale[..., None]


def rot_angle(R):
    """Angle (rad) of rotation matrices (..., 3, 3)."""
    R = np.asarray(R, dtype=float)
    c = (np.trace(R, axis1=-2, axis2=-1) - 1) / 2
    return np.arccos(np.clip(c, -1.0, 1.0))


def is_odometry_restart(T_prev, T, near_origin_m=0.5):
    """True when pose T starts a new odometry run: FAST-LIO restarted (respawn after a crash or a divergence) and
    publishes from the origin of a new camera_init frame. T is at the origin (within near_origin_m, < 5 deg) while the
    previous pose T_prev was not (> 2 m or > 10 deg away from it)."""
    Trel = inv(T_prev) @ T
    jump = np.linalg.norm(Trel[:3, 3]) > 2.0 or rot_angle(Trel[:3, :3]) > np.radians(10.0)
    near = np.linalg.norm(T[:3, 3]) < near_origin_m and rot_angle(T[:3, :3]) < np.radians(5.0)
    return bool(near and jump)


def yaw_of(R):
    R = np.asarray(R, dtype=float)
    return np.arctan2(R[..., 1, 0], R[..., 0, 0])


def rot_z(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rot_between(a, b):
    """Smallest rotation R with R @ a/|a| = b/|b| (3-vectors)."""
    a = np.asarray(a, dtype=float) / np.linalg.norm(a)
    b = np.asarray(b, dtype=float) / np.linalg.norm(b)
    v = np.cross(a, b)
    c = float(np.dot(a, b))
    if c < -1 + 1e-9:  # opposite: rotate pi about any axis orthogonal to a
        ax = np.cross(a, [1.0, 0.0, 0.0])
        if np.linalg.norm(ax) < 1e-6:
            ax = np.cross(a, [0.0, 1.0, 0.0])
        return so3_exp(ax / np.linalg.norm(ax) * np.pi)
    K = skew(v)
    return np.eye(3) + K + K @ K / (1 + c)


def transform(T, P):
    """Apply a 4x4 transform to (N, 3) points."""
    P = np.asarray(P)
    return P @ T[:3, :3].T + T[:3, 3]


_KEY_BITS = 21
_KEY_OFF = 1 << (_KEY_BITS - 1)


def voxel_indices(xyz, voxel):
    return np.floor(np.asarray(xyz, dtype=float) / voxel).astype(np.int64)


def pack_voxel_keys(xyz, voxel):
    """(N, 3) points -> (N,) int64 keys of their voxel (21 bits per axis: +-2^20 voxels, i.e. +-209 km at 0.2 m)."""
    k = voxel_indices(xyz, voxel) + _KEY_OFF
    return (k[:, 0] << (2 * _KEY_BITS)) | (k[:, 1] << _KEY_BITS) | k[:, 2]


def unpack_voxel_keys(keys):
    """Inverse of pack_voxel_keys: (N,) int64 -> (N, 3) int64 voxel indices."""
    keys = np.asarray(keys, dtype=np.int64)
    m = (1 << _KEY_BITS) - 1
    return np.stack([(keys >> (2 * _KEY_BITS)) & m, (keys >> _KEY_BITS) & m, keys & m], axis=1) - _KEY_OFF


def slerp(q0, q1, a):
    """Spherical interpolation of quaternion arrays (N, 4) with fractions a (N,)."""
    q0 = np.asarray(q0, dtype=float)
    q1 = np.asarray(q1, dtype=float).copy()
    a = np.asarray(a, dtype=float)[..., None]
    d = np.sum(q0 * q1, axis=-1, keepdims=True)
    q1 = np.where(d < 0, -q1, q1)
    d = np.abs(d)
    th = np.arccos(np.clip(d, -1.0, 1.0))
    sth = np.sin(th)
    lin = sth < 1e-6
    sth = np.where(lin, 1.0, sth)
    w0 = np.where(lin, 1 - a, np.sin((1 - a) * th) / sth)
    w1 = np.where(lin, a, np.sin(a * th) / sth)
    q = w0 * q0 + w1 * q1
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


class Trajectory(object):
    """Time-stamped poses with SE(3) interpolation (lerp + slerp) between neighbours."""

    def __init__(self, stamps, T):
        stamps = np.asarray(stamps, dtype=float)
        T = np.asarray(T, dtype=float)
        order = np.argsort(stamps, kind="stable")
        self.stamps = stamps[order]
        self.T = T[order]
        self.t, self.q = matrix_to_tq(self.T)

    @classmethod
    def from_tum(cls, path, time_offset=0.0):
        d = np.loadtxt(path, ndmin=2)
        return cls(d[:, 0] + time_offset, pose_matrix(d[:, 1:4], d[:, 4:8]))

    def __len__(self):
        return len(self.stamps)

    def interpolate(self, t, max_gap=0.5):
        """Poses (M, 4, 4) at times t (M,), and a validity mask (inside the trajectory, gap <= max_gap)."""
        t = np.atleast_1d(np.asarray(t, dtype=float))
        n = len(self.stamps)
        j = np.clip(np.searchsorted(self.stamps, t, side="right"), 1, n - 1)
        i = j - 1
        t0, t1 = self.stamps[i], self.stamps[j]
        dt = np.maximum(t1 - t0, 1e-12)
        a = np.clip((t - t0) / dt, 0.0, 1.0)
        valid = (t >= self.stamps[0] - 1e-6) & (t <= self.stamps[-1] + 1e-6) & (t1 - t0 <= max_gap)
        out = pose_matrix(self.t[i] + a[:, None] * (self.t[j] - self.t[i]), slerp(self.q[i], self.q[j], a))
        return out, valid


def voxel_downsample(xyz, voxel, attrs=None):
    """Centroid voxel filter. xyz (N, 3); attrs: dict name -> (N,) arrays averaged per voxel.
    Returns (xyz_out float64 (M, 3), attrs_out dict of float64 (M,), counts (M,))."""
    xyz = np.asarray(xyz, dtype=float)
    attrs = attrs or {}
    if len(xyz) == 0:
        return np.zeros((0, 3)), {k: np.zeros(0) for k in attrs}, np.zeros(0, dtype=np.int64)
    uniq, inv_idx, counts = np.unique(pack_voxel_keys(xyz, voxel), return_inverse=True, return_counts=True)
    out = np.empty((len(uniq), 3))
    for c in range(3):
        out[:, c] = np.bincount(inv_idx, weights=xyz[:, c], minlength=len(uniq)) / counts
    out_attrs = {}
    for name, v in attrs.items():
        out_attrs[name] = np.bincount(inv_idx, weights=np.asarray(v, dtype=float), minlength=len(uniq)) / counts
    return out, out_attrs, counts


def deskew_points(xyz, t_points, traj, t_ref, T_traj_scan=None, max_gap=0.5):
    """Motion-compensate points measured at times t_points (sensor frame at each time) into the sensor frame at t_ref.
    traj: Trajectory of frame F in a fixed frame; T_traj_scan: pose of the scan frame in F (identity if None).
    Points are grouped by unique timestamp (Ouster: one per column) to keep it cheap.
    Returns (xyz_deskewed, ok) where ok is False if the trajectory does not cover the scan."""
    xyz = np.asarray(xyz, dtype=float)
    tu, inv_idx = np.unique(np.asarray(t_points, dtype=float), return_inverse=True)
    Ts, valid = traj.interpolate(np.r_[tu, t_ref], max_gap=max_gap)
    if not valid.all():
        return xyz, False
    if T_traj_scan is not None:
        Ts = Ts @ T_traj_scan
    Trel = inv(Ts[-1])[None] @ Ts[:-1]  # (U, 4, 4): scan at t_i -> scan at t_ref
    R = Trel[inv_idx, :3, :3]
    t = Trel[inv_idx, :3, 3]
    return np.einsum("nij,nj->ni", R, xyz) + t, True
