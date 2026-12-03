"""Time buffers of the localizer (no ROS): odometry poses, the rolling local submap of deskewed scans, gravity."""
import bisect
import collections

import numpy as np

from map_session_logger.geometry import inv, matrix_to_tq, pose_matrix, rot_angle, slerp, transform, voxel_downsample

BUFFER_DEFAULTS = {
    "submap_window_m": 25.0,     # scans of the last N metres of path form the registration source
    "submap_max_scans": 40,
    "submap_step_m": 1.5,        # a scan is kept in the submap when the pose moved this much ...
    "submap_step_deg": 10.0,     # ... or turned this much since the last kept one
    "scan_max_points": 2500,     # stored scans are thinned to this many points (FAST-LIO's are 0.5 m-voxelised)
    "submap_voxel_m": 0.25,
    "submap_radius_m": 40.0,
    "recent_scans": 10,          # the latest N scans (1 s) are always used (and alone for Scan Context)
    "gravity_tau_s": 20.0,
    "accel_bias": [0.24, 0.0, 0.0],   # Ouster IMU horizontal bias (os_imu axes), ~(0.23-0.25, +-0.02) m/s^2
}


class PoseBuffer(object):
    """Stamped 4x4 poses (append in time order) with SE(3) interpolation."""

    def __init__(self, maxlen=6000):
        self.t = collections.deque(maxlen=maxlen)
        self.T = collections.deque(maxlen=maxlen)

    def __len__(self):
        return len(self.t)

    def clear(self):
        self.t.clear()
        self.T.clear()

    def add(self, t, T):
        if self.t and t <= self.t[-1]:
            if t == self.t[-1]:
                self.T[-1] = np.array(T, dtype=float)
            return
        self.t.append(float(t))
        self.T.append(np.array(T, dtype=float))

    def last(self):
        return (self.t[-1], self.T[-1]) if self.t else (None, None)

    def at(self, t, max_gap=0.5, max_extrap=0.0):
        """Pose at t (interpolated; exact stamps return the stored pose), or None outside / across a gap."""
        if not self.t:
            return None
        ts = self.t
        if t < ts[0] - 1e-9 or t > ts[-1] + max_extrap:
            return None
        if t >= ts[-1]:
            return self.T[-1]
        j = bisect.bisect_left(ts, t)
        if ts[j] - t < 1e-9:
            return self.T[j]
        i = j - 1
        if ts[j] - ts[i] > max_gap:
            return None
        a = (t - ts[i]) / (ts[j] - ts[i])
        (p0, q0), (p1, q1) = matrix_to_tq(self.T[i]), matrix_to_tq(self.T[j])
        return pose_matrix(p0 + a * (p1 - p0), slerp(q0[None], q1[None], np.array([a]))[0])


class ScanBuffer(object):
    """Deskewed scans (body frame) with their odometry poses: the rolling local submap used as registration source."""

    def __init__(self, params=None):
        self.p = dict(BUFFER_DEFAULTS)
        self.p.update(params or {})
        self.clear()

    def clear(self):
        self.kept = collections.deque()              # (t, T_ci_body, pts float32, path_m)
        self.recent = collections.deque(maxlen=int(self.p["recent_scans"]))
        self.path = 0.0
        self.last_T = None

    def add(self, t, T, pts):
        T = np.array(T, dtype=float)
        if self.last_T is not None:
            self.path += float(np.linalg.norm(T[:3, 3] - self.last_T[:3, 3]))
        self.last_T = T
        pts = np.asarray(pts, dtype=np.float32)
        if len(pts) > self.p["scan_max_points"]:
            pts = pts[np.sort(np.random.default_rng(len(pts)).choice(len(pts), int(self.p["scan_max_points"]), replace=False))]
        self.recent.append((float(t), T, pts))
        p = self.p
        if self.kept:
            K = self.kept[-1][1]
            d = np.linalg.norm(T[:3, 3] - K[:3, 3])
            a = np.degrees(rot_angle(K[:3, :3].T @ T[:3, :3]))
            if d < p["submap_step_m"] and a < p["submap_step_deg"]:
                return
        self.kept.append((float(t), T, pts, self.path))
        while len(self.kept) > p["submap_max_scans"] or (self.kept and self.path - self.kept[0][3] > p["submap_window_m"]):
            self.kept.popleft()

    def latest(self):
        return (self.recent[-1][0], self.recent[-1][1]) if self.recent else (None, None)

    def submap(self, T_ref, radius=None, voxel=None, max_points=None):
        """Kept + recent scans in the frame T_ref (camera_init -> body), voxel-filtered, within radius (float64),
        randomly thinned to max_points (fixed seed: deterministic)."""
        p = self.p
        radius = p["submap_radius_m"] if radius is None else radius
        voxel = p["submap_voxel_m"] if voxel is None else voxel
        Ti = inv(T_ref)
        seen, parts = set(), []
        for item in list(self.kept) + list(self.recent):
            if item[0] in seen:
                continue
            seen.add(item[0])
            parts.append(transform(Ti @ item[1], item[2].astype(np.float64)))
        if not parts:
            return np.zeros((0, 3))
        Q = np.concatenate(parts)
        Q = Q[np.einsum("ij,ij->i", Q, Q) <= radius * radius]
        if voxel:
            Q = voxel_downsample(Q, voxel)[0]
        if max_points and len(Q) > max_points:
            Q = Q[np.sort(np.random.default_rng(0).choice(len(Q), int(max_points), replace=False))]
        return Q

    def recent_points(self, T_ref):
        Ti = inv(T_ref)
        parts = [transform(Ti @ T, pts.astype(np.float64)) for _, T, pts in self.recent]
        return np.concatenate(parts) if parts else np.zeros((0, 3))


class GravityEstimator(object):
    """Gravity direction in the odometry (camera_init) frame: exponential average of R_ci_body (acc - bias) over
    ~tau seconds (motion accelerations average out); up_body(R) gives the 'up' vector in the body frame."""

    def __init__(self, params=None):
        self.p = dict(BUFFER_DEFAULTS)
        self.p.update(params or {})
        self.bias = np.asarray(self.p["accel_bias"], dtype=float)
        self.reset()

    def reset(self):
        self.acc = collections.deque(maxlen=200)
        self.g = None
        self.weight = 0.0
        self.last_t = None

    def on_imu(self, t, acc):
        self.acc.append((float(t), np.asarray(acc, dtype=float)))

    def on_odometry(self, t, R_ci_body):
        a = [v for tt, v in self.acc if t - 0.1 <= tt <= t + 0.02]
        if not a:
            return
        g = np.asarray(R_ci_body, dtype=float) @ (np.mean(a, axis=0) - self.bias)
        if self.g is None:
            self.g, self.last_t = g, t
            return
        dt = max(t - self.last_t, 0.0)
        self.last_t = t
        alpha = 1.0 - np.exp(-dt / self.p["gravity_tau_s"]) if self.weight > self.p["gravity_tau_s"] else dt / max(self.weight + dt, 1e-6)
        self.weight += dt
        self.g = (1 - alpha) * self.g + alpha * g

    def up_body(self, R_ci_body):
        if self.g is None:
            return None
        u = np.asarray(R_ci_body, dtype=float).T @ self.g
        return u / np.linalg.norm(u)
