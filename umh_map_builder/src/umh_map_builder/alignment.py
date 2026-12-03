"""Coarse alignment of a session's odometry frame to the map (ENU) frame from GNSS + gravity, and rigid-alignment
helpers used by the metrics."""
import numpy as np

from map_session_logger.geometry import rot_between, rot_z, transform


def gravity_rotation(sd):
    """Rotation R_g that maps the session odometry frame's mean 'up' (from the accelerometer) onto +z."""
    U = sd.up_body()
    ok = np.all(np.isfinite(U), axis=1)
    if ok.sum() < 3:
        return np.eye(3), 0
    up_odom = np.einsum("nij,nj->ni", sd.T_odom[ok, :3, :3], U[ok])
    m = up_odom.mean(axis=0)
    return rot_between(m, np.array([0.0, 0.0, 1.0])), int(ok.sum())


def weighted_rigid_2d(P, Q, w):
    """yaw, t (2,) minimising sum w |R P + t - Q|^2 for (N,2) arrays."""
    w = w / w.sum()
    mp, mq = (w[:, None] * P).sum(0), (w[:, None] * Q).sum(0)
    H = ((P - mp) * w[:, None]).T @ (Q - mq)
    yaw = np.arctan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
    R = rot_z(yaw)[:2, :2]
    return yaw, mq - R @ mp


def coarse_gnss_alignment(sd, enu, min_fixes=20, min_extent_m=20.0, iters=8, huber=1.5):
    """T_map_odom (4x4) that best fits the session's GNSS antenna track (yaw + translation after gravity levelling),
    robust (IRLS Huber). Returns (T or None, stats)."""
    t, E, S, _ = sd.gnss_fixes(enu)
    stats = {"n_fixes": int(len(t))}
    if len(t) < min_fixes:
        stats["reason"] = "too few fixes"
        return None, stats
    Tf, valid = sd.odom.interpolate(t, max_gap=1.0)
    P = np.array([transform(Tf[m], sd.lever[None])[0] for m in range(len(t))])[valid]
    E, S = E[valid], S[valid]
    if len(E) < min_fixes or np.ptp(E[:, 0]) + np.ptp(E[:, 1]) < min_extent_m:
        stats["reason"] = "track too short"
        return None, stats
    Rg, n_up = gravity_rotation(sd)
    Pg = P @ Rg.T
    sh = np.sqrt(S[:, 0] * S[:, 1])
    w = 1.0 / sh ** 2
    wr = np.ones(len(E))
    for _ in range(iters):
        yaw, t2 = weighted_rigid_2d(Pg[:, :2], E[:, :2], w * wr)
        R2 = rot_z(yaw)[:2, :2]
        r = np.linalg.norm(Pg[:, :2] @ R2.T + t2 - E[:, :2], axis=1) / sh
        wr = np.where(r <= huber, 1.0, huber / np.maximum(r, 1e-9))
    dz = E[:, 2] - Pg[:, 2]
    wz = w * wr / S[:, 2] ** 2
    o = np.argsort(dz)
    cw = np.cumsum(wz[o])
    tz = float(dz[o][np.searchsorted(cw, cw[-1] / 2)])
    T = np.eye(4)
    T[:3, :3] = rot_z(yaw) @ Rg
    T[:2, 3] = t2
    T[2, 3] = tz
    res = np.linalg.norm(Pg[:, :2] @ R2.T + t2 - E[:, :2], axis=1)
    stats.update({"n_used": int(len(E)), "n_gravity": n_up, "yaw_deg": float(np.degrees(yaw)),
                  "tilt_deg": float(np.degrees(np.arccos(np.clip(Rg[2, 2], -1, 1)))),
                  "rmse_h_m": float(np.sqrt(np.mean(res ** 2))), "median_h_m": float(np.median(res))})
    return T, stats


def umeyama(P, Q, with_scale=False):
    """Rigid (or similarity) transform T (4x4) minimising |T P - Q| for (N,3) arrays."""
    mp, mq = P.mean(0), Q.mean(0)
    H = (P - mp).T @ (Q - mq) / len(P)
    U, D, Vt = np.linalg.svd(H)
    S = np.eye(3)
    if np.linalg.det(U @ Vt) < 0:
        S[2, 2] = -1
    R = Vt.T @ S @ U.T
    s = 1.0
    if with_scale:
        s = np.trace(np.diag(D) @ S) / ((P - mp) ** 2).sum(1).mean()
    T = np.eye(4)
    T[:3, :3] = s * R
    T[:3, 3] = mq - s * R @ mp
    return T


def ate(P, Q, mode="3d"):
    """Absolute trajectory error after the best rigid alignment of P onto Q (mode '3d' or '2d' = yaw + xy only)."""
    if mode == "2d":
        yaw, t2 = weighted_rigid_2d(P[:, :2], Q[:, :2], np.ones(len(P)))
        A = P[:, :2] @ rot_z(yaw)[:2, :2].T + t2
        e = np.linalg.norm(A - Q[:, :2], axis=1)
    else:
        T = umeyama(P, Q)
        e = np.linalg.norm(transform(T, P) - Q, axis=1)
    return {"rmse_m": float(np.sqrt(np.mean(e ** 2))), "median_m": float(np.median(e)), "p95_m": float(np.percentile(e, 95)),
            "max_m": float(e.max()), "n": int(len(e))}
