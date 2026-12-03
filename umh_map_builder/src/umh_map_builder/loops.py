"""Loop-closure candidates (proximity in the current GNSS-anchored estimate + Scan Context retrieval) and their
verification by submap-to-submap ICP with fitness / degeneracy / consistency checks."""
import collections

import numpy as np
from scipy.spatial import cKDTree

from map_session_logger.geometry import inv, rot_angle, rot_between, rot_z

from .registration import Target, bev_search, evaluate, icp
from .scancontext import ScanContext

LOOP_DEFAULTS = {
    "query_step_m": 3.0,          # one query keyframe every N m of path (per session pair)
    "prox_radius_m": 10.0,        # proximity candidates: horizontal distance in the current estimate
    "intra_min_path_m": 40.0,     # intra-session candidates must be this far apart along the path
    "sc_enable": True,
    "sc_threshold": 0.22,         # Scan Context distance accepted as a candidate
    "sc_topk": 8,
    "sc_max_dist_m": 40.0,        # sanity gate on Scan Context candidates (current estimate)
    "src_radius_m": 25.0, "tgt_radius_m": 35.0,   # submap radii around the two keyframes
    "min_overlap": 0.35,          # fraction of the source submap with a target point within 1 m after ICP
    "min_inlier_ratio": 0.6,      # of the overlapping part: point-to-plane residual < 0.15 m
    "max_rmse_m": 0.10,           # inlier RMSE; vegetated places reach 0.08-0.09 m with correct alignments
    "min_struct_points": 150,     # vertical-structure points in the evaluated source
    "min_overlap_struct": 0.3, "min_inlier_struct": 0.6,
    "min_eig_t": 0.03,            # normalised point-to-plane information, translation block (degeneracy)
    "max_init_dev_m": 15.0,       # ICP result vs the current estimate
    "bev_yaw_range_deg": 8.0, "bev_max_shift_m": 10.0, "bev_max_shift_sc_m": 15.0,
    "icp_stages": ((1.5, 0.5), (0.8, 0.2), (0.4, 0.1)),
    "early_exit_score": 0.6,      # overlap_struct * inlier_struct good enough to skip the other initialisations
    "min_spacing_m": 3.0,         # keep accepted loops at least this far apart along the query path
    "max_targets_cached": 40,
}

Candidate = collections.namedtuple("Candidate", "sa i sb j source sc_dist yaw")
Loop = collections.namedtuple("Loop", "sa i sb j T_ji stats source")
"""A verified loop: T_ji = pose of keyframe i (session sa) in the scan frame of keyframe j (session sb)."""


def merged(params):
    p = dict(LOOP_DEFAULTS)
    p.update(params or {})
    return p


def level_from_up(up):
    """Levelling rotation of a scan frame from its body 'up' vector (identity if unknown)."""
    if up is None or not np.all(np.isfinite(up)):
        return np.eye(3)
    return rot_between(up, np.array([0.0, 0.0, 1.0]))


def session_descriptors(sd, sc=None):
    """Scan Context descriptors of every keyframe from its range image, levelled with the accelerometer
    (session-intrinsic, so they can be cached across map versions). Returns (descs (N,R,S) float32, valid (N,))."""
    sc = sc or ScanContext()
    model = sd.rimg_model
    U = sd.up_body()
    D = np.zeros((sd.n, sc.rings, sc.sectors), np.float32)
    ok = np.zeros(sd.n, bool)
    if model is None:
        return D, ok
    for k in range(sd.n):
        img = sd.rimg(k)
        if img is None:
            continue
        pts = model.to_points(img)
        L = level_from_up(U[k])
        d = sc.describe(pts @ L.T)
        if d is not None:
            D[k], ok[k] = d, True
    return D, ok


def _query_indices(path_m, step):
    out, last = [], -1e18
    for k, p in enumerate(path_m):
        if p - last >= step:
            out.append(k)
            last = p
    return np.array(out, dtype=np.int64)


def find_candidates(sessions, est, descs, params, pairs=None, log=print):
    """sessions: list of SessionData; est: list of (N,4,4) map poses; descs: list of (D, ok) or None.
    pairs: iterable of (sa, sb) with sa <= sb to search (default all). Returns a list of Candidate."""
    p = merged(params)
    sc = ScanContext()
    out = []
    pairs = pairs if pairs is not None else [(a, b) for a in range(len(sessions)) for b in range(a, len(sessions))]
    for sa, sb in pairs:
        A, B = sessions[sa], sessions[sb]
        xa, xb = est[sa][:, :2, 3], est[sb][:, :2, 3]
        tree = cKDTree(xb)
        q_idx = _query_indices(A.path_m, p["query_step_m"])
        n_prox = n_sc = 0
        rk_tree = None
        if p["sc_enable"] and descs is not None and descs[sa] is not None and descs[sb] is not None:
            Db, okb = descs[sb]
            idx_b = np.where(okb)[0]
            if len(idx_b) > p["sc_topk"]:
                rk_tree = (cKDTree(np.array([ScanContext.ring_key(Db[k]) for k in idx_b])), idx_b)
        for i in q_idx:
            found = set()
            # proximity
            for j in tree.query_ball_point(xa[i], p["prox_radius_m"]):
                if sa == sb and abs(A.path_m[i] - B.path_m[j]) < p["intra_min_path_m"]:
                    continue
                found.add(j)
            if found:
                js = np.array(sorted(found))
                j = int(js[np.argmin(np.linalg.norm(xb[js] - xa[i], axis=1))])
                out.append(Candidate(sa, int(i), sb, j, "proximity", np.nan, np.nan))
                n_prox += 1
            # scan context
            if rk_tree is not None and descs[sa][1][i]:
                da = descs[sa][0][i]
                _, nn = rk_tree[0].query(ScanContext.ring_key(da), k=p["sc_topk"])
                best = None
                for jj in np.atleast_1d(nn):
                    j = int(rk_tree[1][jj])
                    if sa == sb and abs(A.path_m[i] - B.path_m[j]) < p["intra_min_path_m"]:
                        continue
                    if np.linalg.norm(xb[j] - xa[i]) > p["sc_max_dist_m"]:
                        continue
                    dist, shift = sc.distance(da, descs[sb][0][j])
                    if dist < p["sc_threshold"] and (best is None or dist < best[0]):
                        best = (dist, j, sc.yaw_from_shift(shift))
                if best is not None and best[1] not in found:
                    out.append(Candidate(sa, int(i), sb, best[1], "scancontext", best[0], best[2]))
                    n_sc += 1
        log("  candidates %s <-> %s: %d proximity, %d scan context (%d queries)" % (A.name, B.name, n_prox, n_sc, len(q_idx)))
    return out


class TargetCache(object):
    def __init__(self, sessions, p):
        self.sessions = sessions
        self.p = p
        self.d = collections.OrderedDict()

    def get(self, s, j):
        k = (s, j)
        t = self.d.get(k)
        if t is None:
            sd = self.sessions[s]
            pts = sd.submap(j, self.p["tgt_radius_m"])
            t = Target(pts) if len(pts) > 500 else None
            self.d[k] = t
            while len(self.d) > self.p["max_targets_cached"]:
                self.d.popitem(last=False)
        else:
            self.d.move_to_end(k)
        return t


def _level(R_map_scan):
    yaw = np.arctan2(R_map_scan[1, 0], R_map_scan[0, 0])
    return rot_z(-yaw) @ R_map_scan


def align_submaps(src, tgt, T_est, R_map_src, R_map_tgt, p, sc_yaw=None):
    """Best alignment T_tgt_src of two submaps near an estimate: correlative bird's-eye search (yaw + xy) of the
    vertical structure around the estimate (and around a Scan Context yaw if given), then coarse-to-fine ICP from each
    result and from the estimate itself. Returns (T, evaluation dict incl. bev_score / bev_peak_ratio / init)."""
    Li, Lj = _level(R_map_src), _level(R_map_tgt)
    # levelled frames: p_jl = Lj p_j ; the estimate maps p_il -> Rz(yaw0) p_il + t0
    M = Lj @ T_est[:3, :3] @ Li.T
    yaw0 = np.arctan2(M[1, 0], M[0, 0])
    inits = [("estimate", T_est)]
    t_est = Lj @ T_est[:3, 3]
    searches = [(yaw0, p["bev_yaw_range_deg"], p["bev_max_shift_m"], t_est)]
    if sc_yaw is not None:
        searches.append((sc_yaw, p["bev_yaw_range_deg"], p["bev_max_shift_sc_m"], np.zeros(3)))
    src_l, tgt_l = src @ Li.T, tgt.pts @ Lj.T
    bev = None
    for y0, yr, ms, t0 in searches:
        # search around the initial translation: shift the target by -t0 first
        yaw, txy, score, ratio = bev_search(src_l, tgt_l - np.r_[t0[:2], 0.0], y0, yr, 1.0, ms)
        if bev is None or score > bev[2]:
            bev = (yaw, txy + t0[:2], score, ratio)
        T0 = np.eye(4)
        T0[:3, :3] = Lj.T @ rot_z(yaw) @ Li
        T0[:3, 3] = Lj.T @ np.r_[txy + t0[:2], t0[2]]
        inits.append(("bev", T0))
    best = None
    # bird's-eye initialisations first; stop as soon as one result is clearly good (ICP is ~90 % of the cost)
    for name, T0 in inits[1:] + inits[:1]:
        T = icp(src, tgt, T0, stages=p["icp_stages"])
        ev = evaluate(src, tgt, T)
        ev["init"] = name
        if best is None or ev["score"] > best[1]["score"]:
            best = (T, ev)
        if ev["score"] >= p["early_exit_score"] and ev["rmse"] <= p["max_rmse_m"]:
            break
    T, ev = best
    ev["bev_score"], ev["bev_peak_ratio"] = float(bev[2]), float(bev[3])
    return T, ev


def verify(cand, sessions, est, params, cache):
    """Verification of one candidate (align_submaps + fitness checks). Returns (Loop or None, stats).
    When only the target session is narrow-FOV (SessionData.narrow_fov), the roles are swapped: the inlier test
    takes its planes from the target, and a swept wedge corridor gives poor planes against a full-FOV source (same
    run of 2026-11-30, camera-FOV session as target: 16/16 rejected, inliers median 0.49; as source: 16/16 accepted,
    0.96). The loop then has sa / sb swapped (loops are symmetric for the graph)."""
    p = merged(params)
    swapped = getattr(sessions[cand.sb], "narrow_fov", False) and not getattr(sessions[cand.sa], "narrow_fov", False)
    if swapped:
        cand = Candidate(cand.sb, cand.j, cand.sa, cand.i, cand.source, cand.sc_dist,
                         -cand.yaw if np.isfinite(cand.yaw) else cand.yaw)
    A, B = sessions[cand.sa], sessions[cand.sb]
    tgt = cache.get(cand.sb, cand.j)
    if tgt is None:
        return None, {"reject": "empty target"}
    src = A.submap(cand.i, p["src_radius_m"])
    if len(src) < 300:
        return None, {"reject": "empty source"}
    Ti, Tj = est[cand.sa][cand.i], est[cand.sb][cand.j]
    T_est = inv(Tj) @ Ti
    T, ev = align_submaps(src, tgt, T_est, Ti[:3, :3], Tj[:3, :3], p,
                          sc_yaw=cand.yaw if cand.source == "scancontext" else None)
    dev = inv(T_est) @ T
    ev["dev_from_estimate_m"] = float(np.linalg.norm(dev[:3, 3]))
    ev["dev_from_estimate_deg"] = float(np.degrees(rot_angle(dev[:3, :3])))
    ev["sc_dist"] = float(cand.sc_dist) if np.isfinite(cand.sc_dist) else None
    reason = None
    if ev["overlap"] < p["min_overlap"]:
        reason = "overlap"
    elif ev["inlier_ratio"] < p["min_inlier_ratio"]:
        reason = "inlier_ratio"
    elif ev["rmse"] > p["max_rmse_m"]:
        reason = "rmse"
    elif ev["n_struct"] < p["min_struct_points"]:
        reason = "no_structure"
    elif ev["overlap_struct"] < p["min_overlap_struct"] or ev["inlier_struct"] < p["min_inlier_struct"]:
        reason = "structure_mismatch"
    elif ev["min_eig_t"] < p["min_eig_t"]:
        reason = "degenerate"
    elif ev["dev_from_estimate_m"] > p["max_init_dev_m"]:
        reason = "far_from_estimate"
    ev["reject"] = reason
    if swapped:
        ev["roles_swapped"] = True
    info = ev.pop("info", None)
    if reason:
        return None, ev
    ev["info_diag"] = [float(v) for v in np.diag(info)] if info is not None else None
    return Loop(cand.sa, cand.i, cand.sb, cand.j, T, ev, cand.source), ev


def thin_loops(loops, sessions, min_spacing_m):
    """Keep the best loops at least min_spacing_m apart along the query session's path (per session pair)."""
    by_pair = collections.defaultdict(list)
    for lp in loops:
        by_pair[(lp.sa, lp.sb)].append(lp)
    out = []
    for (sa, sb), lst in by_pair.items():
        lst = sorted(lst, key=lambda l: -l.stats["score"])
        kept = []
        for lp in lst:
            pa = sessions[sa].path_m[lp.i]
            if all(abs(pa - sessions[sa].path_m[k.i]) >= min_spacing_m for k in kept):
                kept.append(lp)
        out.extend(sorted(kept, key=lambda l: l.i))
    return out
