"""Smoothing filter of the map <- odometry-frame correction (no ROS).

State: T_map_ci, the pose of FAST-LIO's world frame (camera_init) in the map, which drifts slowly as the LiDAR
odometry accumulates error. Its uncertainty is a 6x6 covariance P of a small correction delta = (rot, trans) applied
*about the robot's current position c* (map axes):

    T_true = A(delta, c) T_est,   A(delta, c) = Tr(c) [Exp(rot), trans] Tr(-c)

so P is directly the uncertainty of the robot pose (rotation about the robot, translation of the robot). Moving the
robot by D re-centres it (a yaw error becomes a lateral error: trans' = trans + rot x D), and the odometry drift adds
process noise per metre travelled (random walk). A scan-to-map registration measures delta directly (H = I).
Rotation-vector order is (rx, ry, rz); P / R blocks are [rot (3), trans (3)]."""
import numpy as np

from map_session_logger.geometry import inv, skew, so3_exp, so3_log

FILTER_DEFAULTS = {
    "q_xy_per_sqrt_m": 0.08,       # m / sqrt(m): FAST-LIO drift + local map distortion, per metre travelled
    "q_z_per_sqrt_m": 0.03,        # m / sqrt(m)
    "q_yaw_per_sqrt_m": 0.0015,    # rad / sqrt(m)  (night, 90 m outside the map on odometry only: 2.05 m error)
    "q_rp_per_sqrt_m": 0.0003,     # rad / sqrt(m): roll / pitch (FAST-LIO is gravity-referenced)
    "q_xy_per_sqrt_s": 0.002,      # m / sqrt(s): slow drift while standing still
    "q_yaw_per_sqrt_s": 0.0002,    # rad / sqrt(s)
    "gate_chi2": 22.46,            # chi2(6) at 99.9 %: innovation gate of a registration
}


def recentre_jacobian(D):
    """d(delta about c + D) / d(delta about c): trans' = trans - D x rot."""
    F = np.eye(6)
    F[3:, :3] = -skew(np.asarray(D, dtype=float))
    return F


def apply_about(T, delta, c):
    """A(delta, c) @ T."""
    A = np.eye(4)
    A[:3, :3] = so3_exp(np.asarray(delta[:3], dtype=float))
    c = np.asarray(c, dtype=float)
    A[:3, 3] = c + np.asarray(delta[3:], dtype=float) - A[:3, :3] @ c
    return A @ T


def delta_about(E, c):
    """Small transform E (4x4, map frame) as a delta about c: inverse of apply_about(I, ., c)."""
    c = np.asarray(c, dtype=float)
    return np.r_[so3_log(E[:3, :3]), E[:3, :3] @ c + E[:3, 3] - c]


class CorrectionFilter(object):
    def __init__(self, params=None):
        self.p = dict(FILTER_DEFAULTS)
        self.p.update(params or {})
        self.T = None            # T_map_ci
        self.P = None            # 6x6 about self.c
        self.c = np.zeros(3)     # current robot position (map frame) the covariance refers to

    @property
    def initialised(self):
        return self.T is not None

    def reset(self, T_map_ci, P, c):
        self.T = np.array(T_map_ci, dtype=float)
        self.P = np.array(P, dtype=float)
        self.c = np.array(c, dtype=float)

    def clear(self):
        self.T, self.P = None, None

    def predict(self, c_new, dist_m, dt_s):
        """Re-centre on the robot's new position and add the drift of dist_m metres / dt_s seconds."""
        if self.T is None:
            return
        c_new = np.asarray(c_new, dtype=float)
        F = recentre_jacobian(c_new - self.c)
        p = self.p
        d, t = max(float(dist_m), 0.0), max(float(dt_s), 0.0)
        qrp = p["q_rp_per_sqrt_m"] ** 2 * d
        qyaw = p["q_yaw_per_sqrt_m"] ** 2 * d + p["q_yaw_per_sqrt_s"] ** 2 * t
        qxy = p["q_xy_per_sqrt_m"] ** 2 * d + p["q_xy_per_sqrt_s"] ** 2 * t
        qz = p["q_z_per_sqrt_m"] ** 2 * d + p["q_xy_per_sqrt_s"] ** 2 * t
        self.P = F @ self.P @ F.T + np.diag([qrp, qrp, qyaw, qxy, qxy, qz])
        self.c = c_new

    def inflate(self, sig_xy, sig_yaw):
        """Add isotropic horizontal / yaw uncertainty (e.g. after bridging an odometry outage)."""
        if self.P is not None:
            self.P = self.P + np.diag([0.0, 0.0, sig_yaw ** 2, sig_xy ** 2, sig_xy ** 2, (0.5 * sig_xy) ** 2])

    def innovation(self, T_meas_map_body, T_ci_body):
        """(delta, E): the correction the measurement asks for, about self.c (which must be the body position)."""
        T_pred = self.T @ T_ci_body
        E = T_meas_map_body @ inv(T_pred)
        return delta_about(E, self.c), E

    def update(self, T_meas_map_body, T_ci_body, R, gate=True):
        """Fuse a registration (map pose of the body at the same instant as T_ci_body). R: 6x6 about self.c.
        Returns (accepted, mahalanobis^2, applied delta)."""
        y, _ = self.innovation(T_meas_map_body, T_ci_body)
        S = self.P + R
        Si = np.linalg.inv(S)
        d2 = float(y @ Si @ y)
        if gate and d2 > self.p["gate_chi2"]:
            return False, d2, np.zeros(6)
        K = self.P @ Si
        x = K @ y
        IK = np.eye(6) - K
        self.P = IK @ self.P @ IK.T + K @ R @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        self.T = apply_about(self.T, x, self.c)
        return True, d2, x

    def update_position(self, p_est, p_meas_xy, sigma, gate_chi2=13.8):
        """Fuse a horizontal position (a GNSS fix of the antenna): p_est = where the estimate puts that point (map frame),
        p_meas_xy = where it was measured, sigma (m). Only the correlation the motion builds between position and
        heading corrects the heading. Gate: chi2(2) at 99.9 %. Returns (accepted, mahalanobis^2, applied delta)."""
        H = np.hstack([-skew(np.asarray(p_est, dtype=float) - self.c), np.eye(3)])[:2]
        y = np.asarray(p_meas_xy, dtype=float)[:2] - np.asarray(p_est, dtype=float)[:2]
        R = np.eye(2) * float(sigma) ** 2
        Si = np.linalg.inv(H @ self.P @ H.T + R)
        d2 = float(y @ Si @ y)
        if d2 > gate_chi2:
            return False, d2, np.zeros(6)
        K = self.P @ H.T @ Si
        x = K @ y
        IK = np.eye(6) - K @ H
        self.P = IK @ self.P @ IK.T + K @ R @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        self.T = apply_about(self.T, x, self.c)
        return True, d2, x

    def pose(self, T_ci_body):
        return self.T @ T_ci_body

    def cov_at(self, p):
        """Covariance of the pose of a point p (map frame), e.g. base_link, [rot, trans] about p."""
        F = recentre_jacobian(np.asarray(p, dtype=float) - self.c)
        return F @ self.P @ F.T

    def sigmas(self):
        """(sigma_xy, sigma_z, sigma_yaw) at the robot: horizontal = sqrt of the largest eigenvalue."""
        if self.P is None:
            return float("inf"), float("inf"), float("inf")
        sxy = float(np.sqrt(np.max(np.linalg.eigvalsh(self.P[3:5, 3:5]))))
        return sxy, float(np.sqrt(self.P[5, 5])), float(np.sqrt(self.P[2, 2]))


def registration_covariance(info, n, rmse, centre_offset=None, n_eff=30.0, sigma_min=0.03, floor_t=0.05,
                            floor_r=np.radians(0.25), max_var=1e4):
    """Measurement covariance [rot, trans] of a point-to-plane registration from its information matrix (sum of
    J^T J, J = [q x n, n] with q relative to the target frame origin). The raw inverse Hessian is far too optimistic
    (thousands of correlated residuals): the per-point information is scaled to n_eff independent residuals of std
    max(rmse, sigma_min), then floors are added. Degenerate directions (corridors) keep a large variance.
    centre_offset: position of the robot relative to the target frame origin (re-centres the result about the robot)."""
    info = np.asarray(info, dtype=float)
    if n <= 0 or not np.all(np.isfinite(info)):
        return np.eye(6) * max_var
    s2 = max(float(rmse), sigma_min) ** 2
    A = info / float(n)
    w, V = np.linalg.eigh(0.5 * (A + A.T))
    w = np.maximum(w, s2 / max_var * n_eff)
    C = (V / w) @ V.T * s2 / n_eff
    if centre_offset is not None:
        F = recentre_jacobian(centre_offset)
        C = F @ C @ F.T
    C = C + np.diag([floor_r ** 2] * 3 + [floor_t ** 2] * 3)
    return C
