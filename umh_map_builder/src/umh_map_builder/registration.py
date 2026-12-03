"""Scan(-submap)-to-submap registration for loop-closure verification: coarse-to-fine point-to-point ICP with a
robust kernel (KISS-ICP's C++ registration, multithreaded) + fitness / degeneracy checks with a KD-tree."""
import os

import numpy as np
from scipy.spatial import cKDTree

from map_session_logger.geometry import transform, voxel_downsample

_THREADS = int(os.environ.get("UMH_ICP_THREADS", "4"))


def _kiss():
    from kiss_icp.pybind import kiss_icp_pybind as k
    return k


class Target(object):
    """A target cloud prepared once: KISS voxel hash map + KD-tree for fitness."""

    def __init__(self, pts, voxel_map=1.0, max_points_per_voxel=20, eval_voxel=0.2):
        k = _kiss()
        self.pts = np.asarray(pts, dtype=np.float64)
        self.vmap = k._VoxelHashMap(voxel_size=voxel_map, max_distance=1e4, max_points_per_voxel=max_points_per_voxel)
        self.vmap._add_points(k._Vector3dVector(self.pts))
        self.tree = cKDTree(self.pts)
        self._normals = {}

    def normals_at(self, idx, k=10):
        """PCA normals (and planarity) of target points idx."""
        idx = np.asarray(idx)
        _, nn = self.tree.query(self.pts[idx], k=k)
        P = self.pts[nn] - self.pts[nn].mean(axis=1, keepdims=True)
        C = np.einsum("nki,nkj->nij", P, P) / k
        w, v = np.linalg.eigh(C)
        n = v[:, :, 0]
        planarity = (w[:, 1] - w[:, 0]) / np.maximum(w[:, 2], 1e-12)
        return n, planarity


def icp(src, target, T_init, stages=((2.5, 0.8), (1.2, 0.4), (0.6, 0.15)), src_voxel=0.4, max_iter=60):
    """Align src (N,3) to target; returns T_target_src (4x4)."""
    k = _kiss()
    s = voxel_downsample(np.asarray(src, dtype=np.float64), src_voxel)[0]
    reg = k._Registration(max_num_iterations=max_iter, convergence_criterion=1e-4, max_num_threads=_THREADS)
    T = np.array(T_init, dtype=np.float64)
    vs = k._Vector3dVector(s)
    for max_corr, kernel in stages:
        T = np.asarray(reg._align_points_to_map(points=vs, voxel_map=target.vmap, initial_guess=T,
                                                max_correspondance_distance=max_corr, kernel=kernel))
    return T


def evaluate(src, target, T, overlap_dist=1.0, inlier_dist=0.15, eval_voxel=0.3, max_eval=6000, seed=0):
    """Fitness of an alignment. overlap = fraction of the (sub-sampled) source with a target point within
    overlap_dist; among those, residuals are point-to-plane on planar target neighbourhoods (point-to-point
    elsewhere): inlier_ratio = fraction below inlier_dist, rmse of the inliers. Also a degeneracy measure (smallest
    eigenvalue of the normalised point-to-plane information, translation / rotation blocks)."""
    s = voxel_downsample(np.asarray(src, dtype=np.float64), eval_voxel)[0]
    if len(s) > max_eval:
        s = s[np.random.default_rng(seed).choice(len(s), max_eval, replace=False)]
    q = transform(T, s)
    d, j = target.tree.query(q, distance_upper_bound=overlap_dist)
    ov = np.isfinite(d)
    out = {"n_eval": int(len(s)), "overlap": float(ov.mean()) if len(s) else 0.0}
    # vertical structure of the source (normals far from vertical in the target frame): the ground plane matches
    # almost anywhere, so the overlap / inliers of walls, poles and trunks are what discriminates places
    struct = np.zeros(len(s), bool)
    if len(s) >= 20:
        _, nn = cKDTree(q).query(q, k=10)
        Pn = q[nn] - q[nn].mean(axis=1, keepdims=True)
        w_, v_ = np.linalg.eigh(np.einsum("nki,nkj->nij", Pn, Pn))
        struct = (np.abs(v_[:, 2, 0]) < 0.7) & ((w_[:, 1] - w_[:, 0]) > 0.3 * np.maximum(w_[:, 2], 1e-12))
    out["n_struct"] = int(struct.sum())
    out["overlap_struct"] = float(ov[struct].mean()) if struct.any() else 0.0
    if ov.sum() < 50:
        out.update({"inlier_ratio": 0.0, "rmse": float("inf"), "min_eig_t": 0.0, "min_eig_r": 0.0, "info": np.zeros((6, 6)),
                    "score": 0.0, "inlier_struct": 0.0})
        return out
    qi, ji = q[ov], j[ov]
    n, planarity = target.normals_at(ji)
    planar = planarity > 0.3
    res = np.where(planar, np.abs(np.einsum("ni,ni->n", qi - target.pts[ji], n)), d[ov])
    inl = res < inlier_dist
    out["inlier_ratio"] = float(inl.mean())
    out["rmse"] = float(np.sqrt(np.mean(res[inl] ** 2))) if inl.any() else float("inf")
    st_ov = struct[ov]
    out["inlier_struct"] = float(inl[st_ov].mean()) if st_ov.any() else 0.0
    out["score"] = out["overlap_struct"] * out["inlier_struct"]
    g = inl & planar
    if g.sum() < 30:
        out.update({"min_eig_t": 0.0, "min_eig_r": 0.0, "info": np.zeros((6, 6))})
        return out
    # residual r = n . (R p + t - q); Jacobian w.r.t. [rot (left), trans]: [ (p' x n)^T , n^T ] with p' = R p + t
    J = np.concatenate([np.cross(qi[g], n[g]), n[g]], axis=1)
    info = J.T @ J
    out["min_eig_t"] = float(np.linalg.eigvalsh(info[3:, 3:] / g.sum())[0])
    out["min_eig_r"] = float(np.linalg.eigvalsh(info[:3, :3] / g.sum())[0])
    out["info"] = info
    out["n_inliers"] = int(g.sum())
    return out


def bev_grid(pts, half, res, zmin, zmax):
    """Occupancy of vertical structure (points with zmin <= z <= zmax in a levelled, sensor-centred frame) on a
    (2n, 2n) zero-padded grid covering [-half, half)^2 (padding avoids circular correlation)."""
    n = int(round(2 * half / res))
    m = (pts[:, 2] >= zmin) & (pts[:, 2] <= zmax) & (np.abs(pts[:, 0]) < half) & (np.abs(pts[:, 1]) < half)
    ix = ((pts[m, 0] + half) / res).astype(np.int64)
    iy = ((pts[m, 1] + half) / res).astype(np.int64)
    g = np.bincount(iy * (2 * n) + ix, minlength=4 * n * n).astype(np.float32).reshape(2 * n, 2 * n)
    return np.minimum(g, 3.0) / 3.0


def bev_search(src_level, tgt_level, yaw0, yaw_range_deg=8.0, yaw_step_deg=1.0, max_shift_m=12.0, half=40.0, res=0.5,
               zmin=-0.3, zmax=2.5):
    """Correlative 2D search of the yaw / xy offset that best overlays the vertical structure of a levelled source
    on a levelled target (FFT cross-correlation per yaw). Returns (yaw, t_xy, score, peak_ratio): the source must be
    rotated by Rz(yaw) and shifted by t_xy; peak_ratio = best / best score more than 2 m away (ambiguity)."""
    Gt = bev_grid(tgt_level, half, res, zmin, zmax)
    nt = float(np.sqrt((Gt ** 2).sum()))
    if nt == 0:
        return yaw0, np.zeros(2), 0.0, 1.0
    Ft = np.fft.rfft2(Gt)
    N = Gt.shape[0]
    ms = int(max_shift_m / res)
    shifts = np.r_[np.arange(0, ms + 1), np.arange(-ms, 0)]
    best = (-1.0, yaw0, 0, 0)
    second = -1.0
    results = []
    for dy in np.arange(-yaw_range_deg, yaw_range_deg + 1e-9, yaw_step_deg):
        yaw = yaw0 + np.radians(dy)
        c, s = np.cos(yaw), np.sin(yaw)
        P = src_level @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]).T
        Gs = bev_grid(P, half, res, zmin, zmax)
        ns = float(np.sqrt((Gs ** 2).sum()))
        if ns == 0:
            continue
        corr = np.fft.irfft2(Ft * np.conj(np.fft.rfft2(Gs)), s=Gt.shape)
        sub = corr[np.ix_(shifts % N, shifts % N)] / (nt * ns)  # [dy_index, dx_index]
        k = np.unravel_index(np.argmax(sub), sub.shape)
        results.append((float(sub[k]), yaw, shifts[k[1]] * res, shifts[k[0]] * res, sub))
    if not results:
        return yaw0, np.zeros(2), 0.0, 1.0
    results.sort(key=lambda r: -r[0])
    sc, yaw, tx, ty, sub = results[0]
    # ambiguity: best peak of the best-yaw map farther than 2 m from the winner
    yy, xx = np.meshgrid(shifts * res, shifts * res, indexing="ij")
    far = np.hypot(xx - tx, yy - ty) > 2.0
    second = float(sub[far].max()) if far.any() else 0.0
    return yaw, np.array([tx, ty]), sc, sc / max(second, 1e-9)


def relative_info_to_sigmas(ev, rmse, floor_t=0.05, floor_r=np.radians(0.3), scale=3.0):
    """Conservative diagonal sigmas (rot xyz, trans xyz) for a loop edge from ICP statistics."""
    s_t = max(floor_t, scale * rmse)
    s_r = max(floor_r, scale * rmse / 10.0)
    return np.array([s_r, s_r, s_r, s_t, s_t, s_t])

