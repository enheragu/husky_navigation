"""LiDAR odometry for sparse, low-rate, narrow-FOV clouds (the multispectral sessions' ~1 Hz camera-FOV Ouster crops).

Scan-to-local-map point-to-plane ICP regularised by an odometry prior (a MAP estimate): the directions the wedge
cannot observe (sliding along a corridor, yaw against a lateral shift of far points) fall back to the wheel / IMU
motion instead of drifting. Results whose correction is implausible for the prior are rejected ("gated").
Plain numpy / scipy (Python 3.8); used by mult.generate_session (scripts/session_from_mult.py).
"""
import math

import numpy as np
from scipy.spatial import cKDTree

from .geometry import pack_voxel_keys, so3_exp, voxel_downsample

DEFAULTS = {
    "src_voxel_m": 0.3,          # source cloud voxel (centroid)
    "map_voxel_m": 0.15,         # local map voxel (newest observation kept: the closest for a forward-looking wedge)
    "window_m": 60.0,            # local map = frames of the last N m of path ...
    "window_frames": 120,        # ... and at most this many frames
    "max_range_m": 70.0,
    "min_range_m": 1.5,
    "corr_dist_m": (1.0, 0.6, 0.35),   # coarse-to-fine correspondence gates
    "iters": (6, 5, 5),
    "normal_k": 8,
    "planarity_min": 0.3,
    "huber_m": 0.1,
    # prior on the motion between consecutive frames (1 sigma), robot axes at the previous frame
    "prior_fwd_m": 0.05, "prior_fwd_rel": 0.05,       # + 5 % of the step
    "prior_lat_m": 0.05, "prior_lat_rel": 0.02,
    "prior_up_m": 0.08,
    "prior_yaw_deg": 1.0, "prior_yaw_rel": 0.1,       # + 10 % of the turn (overridden per frame by yaw_sigma_deg)
    "prior_tilt_deg": 0.7,
    "min_inlier_frac": 0.3,       # below: keep the prediction
    "gate_sigma": 3.0,            # correction farther than this many prior sigmas (yaw / translation) ...
    "gate_inlier_override": 0.8,  # ... is rejected unless the inlier fraction is at least this
    # the data information is scaled to n_eff points of data_sigma_m (errors of neighbouring points are correlated);
    # validated on the 2026-11-30 day session against the SLAM truth
    "data_sigma_m": 0.1, "n_eff": 20,
    "add_min_motion_m": 0.2,      # a frame enters the local map after this much motion
    "min_points": 100,
}


def voxel_first(P, voxel):
    """One point per voxel: the first one in the array (callers put the newest frame first), original order."""
    if len(P) == 0:
        return P
    _, first = np.unique(pack_voxel_keys(P, voxel), return_index=True)
    return P[np.sort(first)]


class SparseLidarOdometry(object):
    """Feed frames in time order: `step(points_scan, T_pred, step_m, turn_rad)` -> (T_odom_scan, info).

    T_pred is the prediction from the odometry prior (previous estimate composed with the wheel / IMU motion);
    info["used"] is "icp", "prior" (no map / few points / low overlap) or "gated" (implausible correction)."""

    def __init__(self, params=None):
        self.p = dict(DEFAULTS)
        unknown = set(params or {}) - set(DEFAULTS)
        if unknown:
            raise KeyError("unknown sparse_lo parameters: %s" % ", ".join(sorted(unknown)))
        self.p.update(params or {})
        self.frames = []     # (T, pts_scan, path_m), newest last
        self.path_m = 0.0
        self.T_last = None
        self.map_pts = None
        self.tree = None

    # ------------------------------------------------------------------ local map
    def _rebuild(self):
        pts = [f[1] @ f[0][:3, :3].T + f[0][:3, 3] for f in reversed(self.frames)]
        P = np.concatenate(pts) if pts else np.zeros((0, 3))
        self.map_pts = voxel_first(P, self.p["map_voxel_m"])
        self.tree = cKDTree(self.map_pts) if len(self.map_pts) else None

    def _add(self, T, pts):
        p = self.p
        if self.frames:
            self.path_m += float(np.linalg.norm(T[:3, 3] - self.frames[-1][0][:3, 3]))
        self.frames.append((T.copy(), pts, self.path_m))
        while len(self.frames) > p["window_frames"] or (len(self.frames) > 2 and
                                                       self.path_m - self.frames[0][2] > p["window_m"]):
            self.frames.pop(0)
        self._rebuild()

    # ------------------------------------------------------------------ registration
    def _normals(self, idx):
        """Unit normals and planarity of the local-map points idx (PCA of their k nearest neighbours)."""
        k = self.p["normal_k"]
        _, nn = self.tree.query(self.map_pts[idx], k=k)
        Q = self.map_pts[nn]
        Q = Q - Q.mean(axis=1, keepdims=True)
        w, v = np.linalg.eigh(np.einsum("nki,nkj->nij", Q, Q) / k)
        return v[:, :, 0], (w[:, 1] - w[:, 0]) / np.maximum(w[:, 2], 1e-12)

    def prior_sigmas(self, step_m, turn_rad, yaw_sigma_deg=None):
        """(forward, lateral, up, yaw) 1-sigma of the frame-to-frame motion prior."""
        p = self.p
        s_f = p["prior_fwd_m"] + p["prior_fwd_rel"] * abs(step_m)
        s_l = p["prior_lat_m"] + p["prior_lat_rel"] * abs(step_m)
        y0 = p["prior_yaw_deg"] if yaw_sigma_deg is None else yaw_sigma_deg
        return s_f, s_l, p["prior_up_m"], math.radians(y0) + p["prior_yaw_rel"] * abs(turn_rad)

    def _prior_info(self, R_prev, step_m, turn_rad, yaw_sigma_deg=None):
        """6x6 information of the prior in the (rotation about the sensor, translation) world-axes parametrisation."""
        s_f, s_l, s_u, s_y = self.prior_sigmas(step_m, turn_rad, yaw_sigma_deg)
        s_t = math.radians(self.p["prior_tilt_deg"])
        L = np.zeros((6, 6))
        L[:3, :3] = np.linalg.inv(R_prev @ np.diag([s_t ** 2, s_t ** 2, s_y ** 2]) @ R_prev.T)
        L[3:, 3:] = np.linalg.inv(R_prev @ np.diag([s_f ** 2, s_l ** 2, s_u ** 2]) @ R_prev.T)
        return L

    def register(self, pts, T_pred, L_prior):
        """Gauss-Newton point-to-plane ICP of pts (scan frame) to the local map, starting at T_pred, with the prior
        information L_prior on the correction. Returns (T, info: n_src overlap inlier_frac rmse min_eig_t corr_*)."""
        p = self.p
        src = voxel_downsample(pts, p["src_voxel_m"])[0]
        T = T_pred.copy()
        xi = np.zeros(6)          # accumulated correction (w, v) w.r.t. the prediction (small-angle)
        info = {"n_src": int(len(src))}
        H_data = np.zeros((6, 6))
        for dmax, iters in zip(p["corr_dist_m"], p["iters"]):
            for _ in range(iters):
                q = src @ T[:3, :3].T + T[:3, 3]
                d, j = self.tree.query(q, distance_upper_bound=dmax)
                ok = np.isfinite(d)
                if ok.sum() < 30:
                    break
                qi, ji = q[ok], j[ok]
                n, plan = self._normals(ji)
                pl = plan > p["planarity_min"]
                qi, ji, n = qi[pl], ji[pl], n[pl]
                r = np.einsum("ni,ni->n", qi - self.map_pts[ji], n)
                c = T[:3, 3]
                J = np.concatenate([np.cross(qi - c, n), n], axis=1)
                w = np.where(np.abs(r) <= p["huber_m"], 1.0, p["huber_m"] / np.maximum(np.abs(r), 1e-9))
                sc = min(1.0, p["n_eff"] / max(len(r), 1)) / p["data_sigma_m"] ** 2
                H_data = (J * w[:, None]).T @ J * sc
                g = (J * (w * r)[:, None]).sum(0) * sc + L_prior @ xi
                dx = -np.linalg.solve(H_data + L_prior, g)
                T_new = np.eye(4)
                T_new[:3, :3] = so3_exp(dx[:3]) @ T[:3, :3]
                T_new[:3, 3] = c + dx[3:]
                T = T_new
                xi = xi + dx
                if np.linalg.norm(dx[:3]) < 1e-5 and np.linalg.norm(dx[3:]) < 1e-4:
                    break
        q = src @ T[:3, :3].T + T[:3, 3]
        d, j = self.tree.query(q, distance_upper_bound=0.5)
        ok = np.isfinite(d)
        info["overlap"] = float(ok.mean()) if len(src) else 0.0
        if ok.sum() >= 30:
            n, _ = self._normals(j[ok])
            r = np.abs(np.einsum("ni,ni->n", q[ok] - self.map_pts[j[ok]], n))
            info["inlier_frac"] = float(np.mean(r < 0.1) * info["overlap"])
            info["rmse"] = float(np.sqrt(np.mean(r[r < 0.1] ** 2))) if np.any(r < 0.1) else float("inf")
        else:
            info["inlier_frac"], info["rmse"] = 0.0, float("inf")
        ev = np.linalg.eigvalsh(H_data[3:, 3:]) if np.any(H_data) else np.zeros(3)
        info["min_eig_t"] = float(ev[0])
        info["corr_t"] = [float(v) for v in xi[3:]]
        info["corr_r_deg"] = float(np.degrees(np.linalg.norm(xi[:3])))
        return T, info

    def step(self, pts, T_pred, step_m, turn_rad, yaw_sigma_deg=None):
        """pts (N, 3) in the scan frame (deskewed or near-instantaneous). step_m / turn_rad: predicted motion since the
        previous frame (they scale the prior). yaw_sigma_deg: per-frame yaw prior sigma (small with a gyro, larger with
        a magnetometer-held yaw). Returns (T_odom_scan, info)."""
        p = self.p
        pts = np.asarray(pts, dtype=float)
        r = np.linalg.norm(pts, axis=1)
        pts = pts[(r >= p["min_range_m"]) & (r <= p["max_range_m"])]
        if self.tree is None or len(pts) < p["min_points"]:
            T, info = T_pred.copy(), {"used": "prior", "reason": "no map" if self.tree is None else "few points",
                                      "inlier_frac": 0.0}
        else:
            R_prev = self.T_last[:3, :3] if self.T_last is not None else T_pred[:3, :3]
            T, info = self.register(pts, T_pred, self._prior_info(R_prev, step_m, turn_rad, yaw_sigma_deg))
            info["used"] = "icp"
            s_f, s_l, _, s_y = self.prior_sigmas(step_m, turn_rad, yaw_sigma_deg)
            C = np.linalg.solve(T_pred, T)
            info["gate_yaw"] = abs(math.atan2(C[1, 0], C[0, 0])) / s_y
            info["gate_t"] = float(np.linalg.norm(C[:2, 3])) / max(s_f, s_l)
            if info["inlier_frac"] < p["min_inlier_frac"]:
                T, info["used"] = T_pred.copy(), "prior"
            elif (info["gate_yaw"] > p["gate_sigma"] or info["gate_t"] > p["gate_sigma"]) and \
                    info["inlier_frac"] < p["gate_inlier_override"]:
                T, info["used"] = T_pred.copy(), "gated"
        if len(self.frames) < 2 or np.linalg.norm(T[:3, 3] - self.frames[-1][0][:3, 3]) >= p["add_min_motion_m"]:
            if len(pts):
                self._add(T, pts)
        self.T_last = T
        return T, info
