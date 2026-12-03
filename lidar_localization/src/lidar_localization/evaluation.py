"""Evaluation helpers (no ROS): ground truth from map versions and error statistics of a localization run.

Ground truth for a run localized in map version A comes from the corrected trajectory of that run in a later version
B (built with it). B may bend the old map smoothly (the night run moved the day keyframes by up to 3.4 m between v0001
and v0002, georeference), so the B trajectory is re-expressed in A locally: for a pose X_B near keyframes j of the
sessions common to A and B, X_A = T_A[j] inv(T_B[j]) X_B (the relative pose to those keyframes is what the loop
closures fixed); the k nearest keyframes within `radius` are averaged. Poses with no common keyframe within `radius`
have no ground truth in A (NaN)."""
import math

import numpy as np
from scipy.spatial import cKDTree

from map_session_logger.geometry import Trajectory, pose_matrix, rot_z, yaw_of


def load_tum(path):
    d = np.loadtxt(path, ndmin=2)
    return d[:, 0], pose_matrix(d[:, 1:4], d[:, 4:8])


def reexpress(T_B, kf_A, kf_B, radius=20.0, k=5):
    """Poses T_B (N,4,4) in version B -> version A through the common keyframes kf_A / kf_B (M,4,4, same order).
    Returns (T_A (N,4,4) with NaN where undefined, spread (N,) = std of the k estimates' positions)."""
    tree = cKDTree(kf_B[:, :2, 3])
    C = kf_A @ np.linalg.inv(kf_B)
    out = np.full_like(T_B, np.nan)
    spread = np.full(len(T_B), np.nan)
    for n, X in enumerate(T_B):
        d, j = tree.query(X[:2, 3], k=k, distance_upper_bound=radius)
        j = j[np.isfinite(d)]
        if len(j) == 0:
            continue
        E = C[j] @ X
        p = E[:, :3, 3]
        yaws = yaw_of(E[:, :3, :3])
        ym = math.atan2(np.mean(np.sin(yaws)), np.mean(np.cos(yaws)))
        # keep roll / pitch of the nearest estimate, average yaw and position
        R0 = E[0, :3, :3]
        out[n, :3, :3] = rot_z(ym - yaws[0]) @ R0
        out[n, :3, 3] = p.mean(axis=0)
        out[n, 3, :] = [0.0, 0.0, 0.0, 1.0]
        spread[n] = float(np.sqrt(((p - p.mean(axis=0)) ** 2).sum(axis=1).mean())) if len(j) > 1 else 0.0
    return out, spread


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def errors_at(gt_t, gt_T, est_t, est_T, max_gap=0.3, est_offset=0.0):
    """Errors of an estimate (est_T NaN where not available) at the ground-truth stamps. est_offset: the estimate
    stamped s refers to s + est_offset. Returns dict of arrays (xy, z, yaw_deg; NaN where no estimate)."""
    ok = np.all(np.isfinite(est_T.reshape(len(est_T), -1)), axis=1)
    n = len(gt_t)
    exy, ez, eyaw = np.full(n, np.nan), np.full(n, np.nan), np.full(n, np.nan)
    if ok.sum() < 2:
        return {"xy": exy, "z": ez, "yaw_deg": eyaw}
    tr = Trajectory(est_t[ok] + est_offset, est_T[ok])
    E, valid = tr.interpolate(gt_t, max_gap=max_gap)
    g = valid & np.all(np.isfinite(gt_T.reshape(n, -1)), axis=1)
    d = E[:, :3, 3] - gt_T[:, :3, 3]
    exy[g] = np.hypot(d[g, 0], d[g, 1])
    ez[g] = d[g, 2]
    eyaw[g] = np.degrees(np.abs(wrap(yaw_of(E[g, :3, :3]) - yaw_of(gt_T[g, :3, :3]))))
    return {"xy": exy, "z": ez, "yaw_deg": eyaw}


def stats(v):
    v = np.asarray(v, dtype=float)
    v = v[np.isfinite(v)]
    if not len(v):
        return {"n": 0}
    return {"n": int(len(v)), "median": float(np.median(v)), "p95": float(np.percentile(v, 95)), "max": float(v.max()),
            "mean": float(v.mean())}


def time_fractions(t, status):
    """Fraction of time per status (each sample holds until the next)."""
    t = np.asarray(t, dtype=float)
    if len(t) < 2:
        return {}
    dt = np.diff(t, append=t[-1])
    tot = dt.sum()
    out = {}
    for s in np.unique(status):
        out[str(s)] = float(dt[status == s].sum() / tot)
    return out
