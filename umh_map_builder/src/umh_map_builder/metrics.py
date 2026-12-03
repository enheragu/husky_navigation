"""Map quality metrics: GNSS residuals, loop residuals, inter-session overlap consistency (same vs opposite
direction) and trajectory comparisons."""
import numpy as np
from scipy.spatial import cKDTree

from map_session_logger.geometry import Trajectory, inv, rot_angle, transform, yaw_of

from .alignment import ate
from .loops import align_submaps, merged as loop_params
from .registration import Target, evaluate


def _stats(v):
    v = np.asarray(v, float)
    v = v[np.isfinite(v)]
    if len(v) == 0:
        return {"n": 0}
    return {"n": int(len(v)), "rmse": round(float(np.sqrt(np.mean(v ** 2))), 3), "median": round(float(np.median(v)), 3),
            "p95": round(float(np.percentile(v, 95)), 3), "max": round(float(v.max()), 3)}


def poses_at(sd, P_map, t):
    """Map poses at arbitrary times: nearest keyframe + odometry between them."""
    Tf, ok = sd.odom.interpolate(t, max_gap=1.0)
    k = np.clip(np.searchsorted(sd.stamps, t), 0, sd.n - 1)
    km = np.clip(k - 1, 0, sd.n - 1)
    k = np.where(np.abs(sd.stamps[km] - t) < np.abs(sd.stamps[k] - t), km, k)
    out = P_map[k] @ inv(sd.T_odom[k]) @ Tf
    return out, ok & (np.abs(sd.stamps[k] - t) < 10.0)


def gnss_residuals(sd, P_map, enu, bias=None, norm_floor=None):
    """Horizontal / vertical distance between every usable fix and the antenna position of the trajectory.
    bias: optional (M, 3) GNSS bias per fix (order of sd.gnss_fixes; NaN rows = fixes without a bias estimate, left
    out): residuals of fix - bias, i.e. the shape disagreement once the constant offset of each GNSS group is removed.
    norm_floor: optional floor (scalar or (M,)) of the sigma that normalises the horizontal residual."""
    t, E, S, st = sd.gnss_fixes(enu)
    if len(t) == 0:
        return {"n": 0}, None
    T, ok = poses_at(sd, P_map, t)
    A = np.einsum("nij,j->ni", T[:, :3, :3], sd.lever) + T[:, :3, 3]
    if bias is not None:
        ok = ok & np.all(np.isfinite(bias), axis=1)
        E = E - np.nan_to_num(bias)
    if not ok.any():
        return {"n": 0}, None
    dh = np.linalg.norm(A[ok, :2] - E[ok, :2], axis=1)
    dv = A[ok, 2] - E[ok, 2]
    sig = np.sqrt(S[ok, 0] * S[ok, 1])
    if norm_floor is not None:
        sig = np.maximum(sig, np.broadcast_to(np.asarray(norm_floor, float), (len(t),))[ok])
    norm = dh / sig
    return {"horizontal_m": _stats(dh), "vertical_m": _stats(dv), "normalised_h": _stats(norm),
            "mean_sigma_h_m": round(float(np.mean(sig)), 3)}, np.c_[t[ok], dh, dv]


def loop_residual_stats(residuals):
    out = {}
    for kind in ("intra", "inter"):
        sel = [(dt, dr) for info, dt, dr in residuals if info.get("kind") == kind]
        out[kind] = {"n": len(sel), "translation_m": _stats([a for a, _ in sel]), "rotation_deg": _stats([b for _, b in sel])}
    return out


def overlap_consistency(sessions, poses, sa, sb, step_m=6.0, radius_m=4.0, max_pairs=150, log=print):
    """Local map consistency where sessions sa and sb overlap: for keyframe pairs (i in sa, j nearest in sb within
    radius_m), the submaps are compared at the poses (no re-alignment): inlier ratio / RMSE, and the correction an ICP
    would still apply (translation, rotation). Split by same vs opposite driving direction."""
    A, B = sessions[sa], sessions[sb]
    PA, PB = poses[sa], poses[sb]
    tree = cKDTree(PB[:, :2, 3])
    rows = []
    last = -1e18
    for i in range(A.n):
        if A.path_m[i] - last < step_m:
            continue
        d, j = tree.query(PA[i, :2, 3])
        if d > radius_m:
            continue
        last = A.path_m[i]
        dyaw = (yaw_of(PA[i, :3, :3]) - yaw_of(PB[j, :3, :3]) + np.pi) % (2 * np.pi) - np.pi
        rows.append((i, int(j), float(d), abs(float(dyaw))))
    if len(rows) > max_pairs:
        rows = [rows[k] for k in np.linspace(0, len(rows) - 1, max_pairs).astype(int)]
    out = []
    for i, j, d, dyaw in rows:
        src = A.submap(i, 25.0)
        tgtp = B.submap(j, 35.0)
        if len(src) < 300 or len(tgtp) < 500:
            continue
        tgt = Target(tgtp)
        T0 = inv(PB[j]) @ PA[i]
        e0 = evaluate(src, tgt, T0)
        T1, e1 = align_submaps(src, tgt, T0, PA[i][:3, :3], PB[j][:3, :3], loop_params(None))
        D = inv(T0) @ T1
        out.append({"i": i, "j": j, "dist_m": round(d, 2), "dyaw_deg": round(float(np.degrees(dyaw)), 1),
                    "direction": "same" if dyaw < np.radians(45) else ("opposite" if dyaw > np.radians(135) else "crossing"),
                    "overlap": round(e0["overlap"], 3), "inlier_ratio": round(e0["inlier_ratio"], 3), "rmse_m": round(e0["rmse"], 3),
                    "icp_score": round(e1["score"], 3),
                    "corr_t_m": round(float(np.linalg.norm(D[:3, 3])), 3), "corr_xy_m": round(float(np.linalg.norm(D[:2, 3])), 3),
                    "corr_z_m": round(float(abs(D[2, 3])), 3), "corr_r_deg": round(float(np.degrees(rot_angle(D[:3, :3]))), 3)})
    summ = {}
    for dirn in ("same", "opposite", "crossing", "all"):
        sel = [r for r in out if dirn == "all" or r["direction"] == dirn]
        # only pairs where ICP converged to a good overlap are meaningful for the correction statistics
        good = [r for r in sel if r["icp_score"] >= 0.25]
        summ[dirn] = {"pairs": len(sel), "pairs_with_overlap": len(good),
                      "inlier_ratio_at_map_pose": _stats([r["inlier_ratio"] for r in sel]),
                      "residual_correction_t_m": _stats([r["corr_t_m"] for r in good]),
                      "residual_correction_xy_m": _stats([r["corr_xy_m"] for r in good]),
                      "residual_correction_z_m": _stats([r["corr_z_m"] for r in good]),
                      "residual_correction_r_deg": _stats([r["corr_r_deg"] for r in good])}
    return summ, out


def trajectory_vs(sd, P_map, other_stamps, other_T, max_dt=0.05):
    """Compare the corrected keyframe trajectory with another trajectory (e.g. the input odometry or FAST-LIO):
    ATE after a rigid 3D alignment and after a yaw+xy alignment, at the keyframe times."""
    tr = Trajectory(other_stamps, other_T)
    T, ok = tr.interpolate(sd.stamps, max_gap=0.5)
    if ok.sum() < 10:
        return {"n": int(ok.sum())}
    P, Q = T[ok, :3, 3], P_map[ok, :3, 3]
    return {"ate_3d": ate(P, Q, "3d"), "ate_2d": ate(P, Q, "2d"), "coverage": round(float(ok.mean()), 3)}
