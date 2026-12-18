"""Global / local (re)localization in the prior map (no ROS).

A query is the robot's recent LiDAR data: a local submap accumulated from the odometry (body frame, ~40 m) for
registration, a Scan Context descriptor of the latest scans (range image -> levelled points, as the map's
keyframes) and the gravity direction.

Hypotheses come from
  - priors (GNSS fix, operator pose, odometry prediction): a correlative bird's-eye search of the vertical structure
    over the prior region (full 360 deg when the heading is unknown), several distinct peaks kept;
  - Scan Context: the map keyframes whose descriptor matches (inside the prior region when there is one, else the
    ring-key top-k of the whole map), refined by a bird's-eye search around the keyframe pose.
Each hypothesis is verified like a loop closure of umh_map_builder: coarse-to-fine robust ICP (KISS-ICP core) of the
query submap against the map points, then overlap / inlier / RMSE checks on all points AND on vertical structure
only, and the degeneracy of the translation. A lock is refused when two distinct poses verify with similar scores
(ambiguous place), when the best one is inconsistent with GNSS, or when nothing verifies."""
import collections
import math
import time

import numpy as np

from map_session_logger.geometry import inv, rot_z, transform, voxel_downsample
from map_session_logger.keyframes import RangeImage
from umh_map_builder.loops import level_from_up
from umh_map_builder.registration import Target, bev_grid, evaluate
from umh_map_builder.scancontext import ScanContext

RELOC_DEFAULTS = {
    # map target around a hypothesis
    "tgt_radius_m": 50.0,
    "target_cell_m": 10.0,          # targets are cached per cell of this size
    "max_targets_cached": 6,
    # bird's-eye correlative search (vertical structure between zmin and zmax relative to the sensor)
    "bev_half_m": 40.0, "bev_res_m": 0.5, "bev_zmin": -0.3, "bev_zmax": 2.5,
    "bev_yaw_step_deg": 2.0,        # (3 deg when the heading is unknown: full circle)
    "bev_peaks": 4,                 # distinct peaks verified per search
    "bev_refine_yaw_deg": 8.0, "bev_refine_shift_m": 10.0,   # around Scan Context hypotheses
    "prior_sigmas": 3.0, "prior_margin_m": 3.0, "max_prior_shift_m": 25.0,
    # Scan Context
    "sc_topk": 25, "sc_max_dist": 0.30, "sc_region_max_dist": 0.40, "sc_max_hypotheses": 6,
    # verification (umh_map_builder loop checks)
    "icp_stages": ((1.5, 0.5), (0.8, 0.2), (0.4, 0.1)), "icp_src_voxel_m": 0.5, "icp_iterations": 30,
    "icp_threads": 2, "icp_src_max_points": 5000,
    "early_reject_overlap": 0.2,    # after the coarse ICP stage (the full check needs >= min_overlap)
    "min_overlap": 0.35, "min_inlier_ratio": 0.6, "max_rmse_m": 0.10, "min_struct_points": 150,
    "min_overlap_struct": 0.3, "min_inlier_struct": 0.6, "min_eig_t": 0.03,
    "max_verify": 10,               # hypotheses verified per attempt (all of them: ambiguity needs the alternatives)
    # a Scan Context hypothesis whose registration overlaps but fails on the inliers is verified again from its pose
    # turned by these angles (the bird's-eye refinement can be ~8 deg off in repetitive places, the ICP converges
    # within ~6 deg), at most verify_max_retries times per attempt; each retry is one more fully checked hypothesis
    "verify_retry_yaw_deg": (6.0, -6.0), "verify_max_retries": 4,
    # ambiguity
    "distinct_m": 3.0, "distinct_deg": 15.0,
    "ambiguity_ratio": 1.25,        # best verified score must exceed the best distinct fitting alternative by this factor
    "min_lock_score": 0.7,          # overlap_struct x inlier_struct of the lock
    "min_peak_ratio": 1.05,         # bird's-eye peak of the winner vs the best peak > 2 m away (repetitive places)
    # operator pose below min_peak_ratio: the bird's-eye rivals inside its window (operator_window_sigmas x its sigmas)
    # that score within min_peak_ratio of the winner are verified (at most operator_max_rivals; more -> refused); the
    # lock is taken only when none of them fits. Rivals outside the window do not count (the operator ruled them out)
    "operator_window_sigmas": 3.0, "operator_max_rivals": 8,
    # GNSS consistency of a result (antenna position vs fix)
    "gnss_gate_sigmas": 3.0, "gnss_gate_margin_m": 10.0,
}

Prior = collections.namedtuple("Prior", "xy sigma_xy yaw sigma_yaw source")
"""A pose prior of the body (sensor) frame: xy (2,), sigma_xy (m), yaw (rad or None = unknown), sigma_yaw (rad)."""

Query = collections.namedtuple("Query", "t src up desc")
"""t: stamp; src: (N,3) body-frame submap; up: (3,) gravity 'up' in the body frame; desc: Scan Context (R,S) or None."""

Hypothesis = collections.namedtuple("Hypothesis", "T source score info")


def icp(src, target, T_init, stages, src_voxel=0.5, max_iter=20, convergence=1e-3, threads=2):
    """Coarse-to-fine robust point-to-point ICP of src (N,3) on a umh_map_builder Target (KISS-ICP C++ core, like
    umh_map_builder.registration.icp but with an exposed convergence criterion). Returns T_target_src."""
    from kiss_icp.pybind import kiss_icp_pybind as k
    s = voxel_downsample(np.asarray(src, dtype=np.float64), src_voxel)[0] if src_voxel else np.asarray(src, np.float64)
    reg = k._Registration(max_num_iterations=int(max_iter), convergence_criterion=float(convergence),
                          max_num_threads=int(threads))
    T = np.array(T_init, dtype=np.float64)
    vs = k._Vector3dVector(s)
    for max_corr, kernel in stages:
        T = np.asarray(reg._align_points_to_map(points=vs, voxel_map=target.vmap, initial_guess=T,
                                                max_correspondance_distance=max_corr, kernel=kernel))
    return T


def merged(params):
    p = dict(RELOC_DEFAULTS)
    p.update(params or {})
    return p


def scan_context_query(pts_body, up, rimg=None, sc=None):
    """Scan Context of recent scans exactly like the map keyframes: min-range image (64 x 360) -> pixel centres ->
    levelled -> max height per (ring, sector)."""
    rimg = rimg or RangeImage()
    sc = sc or ScanContext()
    if len(pts_body) < 50:
        return None
    pts = rimg.to_points(rimg.encode(pts_body))
    return sc.describe(pts @ level_from_up(up).T)


def bev_search_multi(src_level, tgt_level, yaw0, yaw_range_deg, yaw_step_deg, max_shift_m, half, res, zmin, zmax,
                     n_peaks=4, nms_m=2.0, nms_deg=10.0, window_m=None):
    """Correlative search of yaw / xy (vertical-structure occupancy, FFT cross-correlation per yaw) returning up to
    n_peaks distinct peaks [(score, yaw, tx, ty)] (source rotated by Rz(yaw), then shifted by t), the peak ratio of
    the best one (best / best score more than nms_m away, any yaw) and, with window_m, the local peaks within window_m
    of the centre (up to 3 per yaw, like the ratio's, picked inside the window only; [] without window_m)."""
    Gt = bev_grid(tgt_level, half, res, zmin, zmax)
    nt = float(np.sqrt((Gt ** 2).sum()))
    if nt == 0:
        return [], 1.0, []
    Ft = np.fft.rfft2(Gt)
    N = Gt.shape[0]
    ms = int(max_shift_m / res)
    shifts = np.r_[np.arange(0, ms + 1), np.arange(-ms, 0)]
    peaks, wpeaks = [], []
    inside = None
    if window_m is not None:
        inside = np.hypot(*np.meshgrid(shifts * res, shifts * res)) <= window_m
    if yaw_range_deg >= 180.0:
        yaws = np.arange(0.0, 360.0, yaw_step_deg) - 180.0
    else:
        yaws = np.arange(-yaw_range_deg, yaw_range_deg + 1e-9, yaw_step_deg)
    for dy in yaws:
        yaw = yaw0 + math.radians(dy)
        P = src_level @ np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1.0]]).T
        Gs = bev_grid(P, half, res, zmin, zmax)
        ns = float(np.sqrt((Gs ** 2).sum()))
        if ns == 0:
            continue
        corr = np.fft.irfft2(Ft * np.conj(np.fft.rfft2(Gs)), s=Gt.shape)
        sub = corr[np.ix_(shifts % N, shifts % N)] / (nt * ns)
        # up to 3 local peaks per yaw (suppress a 2 m neighbourhood around each)
        s2 = sub.copy()
        r = int(nms_m / res)
        for _ in range(3):
            k = np.unravel_index(np.argmax(s2), s2.shape)
            v = float(s2[k])
            if v <= 0:
                break
            peaks.append((v, yaw, shifts[k[1]] * res, shifts[k[0]] * res))
            s2[max(k[0] - r, 0):k[0] + r + 1, max(k[1] - r, 0):k[1] + r + 1] = -1.0
        if inside is not None:
            s2 = np.where(inside, sub, -1.0)
            for _ in range(3):
                k = np.unravel_index(np.argmax(s2), s2.shape)
                v = float(s2[k])
                if v <= 0:
                    break
                wpeaks.append((v, yaw, shifts[k[1]] * res, shifts[k[0]] * res))
                s2[max(k[0] - r, 0):k[0] + r + 1, max(k[1] - r, 0):k[1] + r + 1] = -1.0
    if not peaks:
        return [], 1.0, wpeaks
    peaks.sort(key=lambda q: -q[0])
    best = peaks[0]
    far = [q[0] for q in peaks if math.hypot(q[2] - best[2], q[3] - best[3]) > nms_m]
    ratio = best[0] / max(max(far) if far else 0.0, 1e-9)
    out = []
    for q in peaks:
        if all(math.hypot(q[2] - o[2], q[3] - o[3]) > nms_m or
               abs((q[1] - o[1] + math.pi) % (2 * math.pi) - math.pi) > math.radians(nms_deg) for o in out):
            out.append(q)
        if len(out) >= n_peaks:
            break
    return out, ratio, wpeaks


class Relocalizer(object):
    def __init__(self, mapv, placedb=None, params=None, log=print):
        self.map = mapv
        self.db = placedb
        self.p = merged(params)
        self.log = log
        self.targets = collections.OrderedDict()

    # ------------------------------------------------------------------ map targets
    def target(self, xy):
        """(Target, origin (3,)): map points within tgt_radius of the cell centre near xy, in a frame translated to
        that centre (keeps ICP / information matrices well conditioned)."""
        cm = self.p["target_cell_m"]
        key = (int(math.floor(xy[0] / cm)), int(math.floor(xy[1] / cm)))
        v = self.targets.get(key)
        if v is None:
            c = np.array([(key[0] + 0.5) * cm, (key[1] + 0.5) * cm, 0.0])
            pts = self.map.points_near(c[:2], self.p["tgt_radius_m"])
            c[2] = self.map.sensor_z_near(c[:2]) if len(pts) else 0.0
            v = (Target(pts - c, voxel_map=1.0, max_points_per_voxel=8) if len(pts) > 500 else None, c)
            self.targets[key] = v
            while len(self.targets) > self.p["max_targets_cached"]:
                self.targets.popitem(last=False)
        else:
            self.targets.move_to_end(key)
        return v

    # ------------------------------------------------------------------ hypotheses
    def _bev(self, src_level, L, centre_xy, yaw0, yaw_range_deg, step_deg, max_shift, tag, n_peaks, window=None):
        p = self.p
        z = self.map.sensor_z_near(centre_xy)
        c = np.array([centre_xy[0], centre_xy[1], z])
        reach = p["bev_half_m"] + max_shift
        tgt = self.map.points_near(c[:2], reach)
        if len(tgt) < 500:
            return [], 1.0
        peaks, ratio, wpeaks = bev_search_multi(src_level, tgt - c, yaw0, yaw_range_deg, step_deg, max_shift,
                                                p["bev_half_m"], p["bev_res_m"], p["bev_zmin"], p["bev_zmax"],
                                                n_peaks=n_peaks, window_m=None if window is None else window[0])
        out = []
        for score, yaw, tx, ty in peaks:
            out.append(Hypothesis(self._pose(L, c, yaw, tx, ty), tag, score, {"bev_score": score, "bev_peak_ratio": ratio}))
        if window is not None:
            # the operator's window: centre (map xy), radius, yaw and half-range (yaw None: heading unknown) and the
            # bird's-eye peaks inside it [(score, T)]
            win = {"xy": c[:2].copy(), "radius_m": float(window[0]),
                   "yaw": yaw0 if yaw_range_deg < 180.0 else None, "yaw_half_deg": float(window[1]),
                   "peaks": [(s, self._pose(L, c, yaw, tx, ty)) for s, yaw, tx, ty in wpeaks]}
            for h in out:
                h.info["operator_window"] = win
        return out, ratio

    @staticmethod
    def _pose(L, c, yaw, tx, ty):
        T = np.eye(4)
        T[:3, :3] = rot_z(yaw) @ L
        T[:3, 3] = c + np.array([tx, ty, 0.0])
        return T

    def hypotheses(self, q, priors, use_sc=True):
        p = self.p
        L = level_from_up(q.up)
        src_l = q.src @ L.T
        H = []
        regions = []
        for pr in priors:
            shift = min(p["prior_sigmas"] * pr.sigma_xy + p["prior_margin_m"], p["max_prior_shift_m"])
            step = p["bev_yaw_step_deg"]
            if pr.yaw is None or pr.sigma_yaw is None or pr.sigma_yaw > math.radians(60):
                yr, y0, step = 180.0, 0.0, max(step, 3.0)
            else:
                yr, y0 = max(math.degrees(p["prior_sigmas"] * pr.sigma_yaw), 5.0), pr.yaw
            win = None
            if pr.source == "operator":
                win = (min(p["operator_window_sigmas"] * pr.sigma_xy, shift),
                       yr if yr >= 180.0 else min(yr, max(math.degrees(p["operator_window_sigmas"] * pr.sigma_yaw), 5.0)))
            hs, _ = self._bev(src_l, L, pr.xy, y0, yr, step, shift, pr.source, p["bev_peaks"], window=win)
            H.extend(hs)
            regions.append((np.asarray(pr.xy, float), shift + 5.0))
        if use_sc and self.db is not None and q.desc is not None:
            cands = []
            if regions:
                for xy, r in regions:
                    cands.extend(self.db.query(q.desc, region=(xy, r), max_dist=p["sc_region_max_dist"]))
            else:
                cands = self.db.query(q.desc, k=p["sc_topk"], max_dist=p["sc_max_dist"])
            cands.sort(key=lambda c: c[1])
            used = []
            for j, d, yaw_rel in cands:
                xy = self.db.T[j, :2, 3]
                if any(np.hypot(*(xy - u)) < 5.0 for u in used):
                    continue
                used.append(xy)
                yaw = self.db.yaw[j] + yaw_rel
                hs, _ = self._bev(src_l, L, xy, yaw, p["bev_refine_yaw_deg"], 1.0, p["bev_refine_shift_m"], "scancontext", 1)
                for h in hs:
                    h.info.update({"sc_dist": d, "kf": j})
                    H.append(h)
                if len(used) >= p["sc_max_hypotheses"]:
                    break
        return H

    # ------------------------------------------------------------------ verification
    def verify(self, src, T_init):
        """ICP of the body-frame submap against the map near T_init; returns (T_map_body, evaluation, reason)."""
        p = self.p
        tgt, c = self.target(T_init[:2, 3])
        if tgt is None:
            return T_init, {}, "no_map"
        T0 = np.array(T_init)
        T0[:3, 3] -= c
        s = voxel_downsample(np.asarray(src, dtype=np.float64), p["icp_src_voxel_m"])[0]
        if len(s) > p["icp_src_max_points"]:
            s = s[np.sort(np.random.default_rng(1).choice(len(s), int(p["icp_src_max_points"]), replace=False))]
        stages = p["icp_stages"]
        T = icp(s, tgt, T0, stages[:1], None, p["icp_iterations"], threads=p["icp_threads"])
        # early rejection after the coarse stage (most wrong hypotheses): overlap of a subsample within 1 m
        sub = s[np.random.default_rng(2).choice(len(s), min(len(s), 800), replace=False)]
        d, _ = tgt.tree.query(transform(T, sub), distance_upper_bound=1.0)
        ov = float(np.isfinite(d).mean()) if len(sub) else 0.0
        if ov < p["early_reject_overlap"]:
            T[:3, 3] += c
            return T, {"overlap": ov, "score": 0.0, "target_origin": c}, "overlap"
        T = icp(s, tgt, T, stages[1:], None, p["icp_iterations"], threads=p["icp_threads"])
        ev = evaluate(src, tgt, T)
        T[:3, 3] += c
        ev["target_origin"] = c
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
        return T, ev, reason

    def search(self, q, priors=(), gnss=None, use_sc=True, lever_body=None, alternatives=True):
        """Full relocalization attempt. gnss: (antenna xy (2,), sigma (m)) or None; lever_body: GNSS antenna in the
        body frame.

        A hypothesis *fits* when the registration passes every check except possibly the degeneracy one (it explains
        the scan as well as the truth would), and *verifies* when it passes them all. The lock is the best verified
        hypothesis inside the prior regions (anywhere without a prior) that agrees with GNSS. It is refused when
        another distinct fitting, GNSS-consistent hypothesis scores within `ambiguity_ratio` of it; with
        `alternatives` and an operator prior (a human guess, unlike the GNSS gate or the odometry bridge), whole-map
        Scan Context candidates are verified as well, so that a prior pointing at a place that merely resembles the
        true one cannot produce a lock. With an operator prior, a bird's-eye peak ratio below min_peak_ratio is
        checked by verifying the rival peaks inside the operator's window (_operator_rivals_rejected). Returns a dict:
        ok, T (map <- body), ev, reason,
        unique (no fitting alternative at all), n_hypotheses, verified, rejected, time_s."""
        t0 = time.time()
        p = self.p
        H = self.hypotheses(q, priors, use_sc=use_sc)
        H.sort(key=lambda h: -h.score if h.source != "scancontext" else -(1.0 - h.info.get("sc_dist", 1.0)))
        by_src = collections.OrderedDict()
        for h in H:
            by_src.setdefault(h.source, []).append(h)
        order = []
        while any(by_src.values()) and len(order) < p["max_verify"]:
            for k in list(by_src):
                if by_src[k]:
                    order.append(by_src[k].pop(0))
        n_alt = 0
        if alternatives and any(pr.source == "operator" for pr in priors) and use_sc and self.db is not None and \
                q.desc is not None:
            alt = [h._replace(source="alternative") for h in self.hypotheses(q, [], use_sc=True)]
            n_alt = len(alt)
            order += alt
        regions = [(np.asarray(pr.xy, float), min(p["prior_sigmas"] * pr.sigma_xy + p["prior_margin_m"],
                                                   p["max_prior_shift_m"]) + 5.0) for pr in priors]
        results, rejected = [], collections.Counter()

        def check(h, T_init, retry=None):
            T, ev, reason = self.verify(q.src, T_init)
            r = {"T": T, "ev": ev, "source": h.source, "score": float(ev.get("score", 0.0)),
                 "hyp": h.info if retry is None else dict(h.info, retry_yaw_deg=retry),
                 "reason": reason, "fit": reason in (None, "degenerate"), "gnss_ok": True,
                 "in_region": not regions or any(np.hypot(*(T[:2, 3] - c)) <= rad for c, rad in regions)}
            if r["fit"] and gnss is not None and lever_body is not None:
                ant = transform(T, np.asarray(lever_body, float)[None])[0, :2]
                dev = float(np.hypot(*(ant - np.asarray(gnss[0], float))))
                ev["gnss_dev_m"] = dev
                r["gnss_ok"] = dev <= p["gnss_gate_sigmas"] * gnss[1] + p["gnss_gate_margin_m"]
            if not r["fit"]:
                if retry is None:
                    rejected[reason] += 1
            elif not r["gnss_ok"]:
                rejected["gnss_inconsistent"] += 1
            elif reason is not None:
                rejected[reason] += 1
            elif not r["in_region"]:
                rejected["outside_prior"] += 1
            results.append(r)
            return r

        n_retries = 0
        for h in order:
            if any(r["fit"] and self._same(h.T, r["T"]) for r in results):
                continue
            r = check(h, h.T)
            if r["fit"] or h.source not in ("scancontext", "alternative") or \
                    r["reason"] not in ("inlier_ratio", "rmse", "structure_mismatch") or \
                    r["ev"].get("overlap_struct", 0.0) < p["min_overlap_struct"]:
                continue
            for d in p["verify_retry_yaw_deg"]:
                if n_retries >= p["verify_max_retries"]:
                    break
                Ti = np.array(h.T)
                Ti[:3, :3] = rot_z(math.radians(d)) @ Ti[:3, :3]
                if any(r["fit"] and self._same(Ti, r["T"]) for r in results):
                    break
                n_retries += 1
                if check(h, Ti, retry=d)["fit"]:
                    break
        # alternatives that explain the scan: GNSS-consistent, and inside the prior regions unless the prior is an
        # operator's guess (GNSS / odometry-bridge / tracking priors are measurements: a look-alike outside their
        # region is not a competitor)
        operator = any(pr.source == "operator" for pr in priors)
        fitting = [r for r in results if r["fit"] and r["gnss_ok"] and (r["in_region"] or operator)]
        lockable = sorted([r for r in fitting if r["reason"] is None and r["in_region"]], key=lambda r: -r["score"])
        res = {"ok": False, "unique": False, "n_hypotheses": len(order), "n_alternatives": n_alt, "n_retries": n_retries,
               "rejected": dict(rejected),
               "verified": [(r["source"], round(r["score"], 3), [round(x, 2) for x in r["T"][:2, 3]],
                             r["reason"] or "ok") for r in sorted(fitting, key=lambda r: -r["score"])]}
        if not lockable:
            res["reason"] = ("no_verified_hypothesis" if fitting or order else "no_hypothesis")
            if fitting:
                res["reason"] = "no_lockable_hypothesis (%d fit: %s)" % (len(fitting), ", ".join(
                    sorted(set(r["reason"] or ("outside_prior" if not r["in_region"] else "ok") for r in fitting))))
        else:
            best = lockable[0]
            others = [r for r in fitting if not self._same(r["T"], best["T"])]
            res.update({"T": best["T"], "ev": best["ev"], "source": best["source"], "score": best["score"],
                        "hyp": best["hyp"], "unique": not others})
            pr = best["hyp"].get("bev_peak_ratio")
            second = max(others, key=lambda r: r["score"]) if others else None
            if second is not None and best["score"] < p["ambiguity_ratio"] * second["score"]:
                res["reason"] = "ambiguous (%d distinct poses fit, scores %.2f / %.2f at %.0f m)" % (
                    len(others) + 1, best["score"], second["score"], np.hypot(*(second["T"][:2, 3] - best["T"][:2, 3])))
            elif best["score"] < p["min_lock_score"]:
                res["reason"] = "weak (score %.2f)" % best["score"]
            elif pr is not None and best["source"] != "scancontext" and pr < p["min_peak_ratio"] and not (
                    best["source"] == "operator" and self._operator_rivals_rejected(q.src, best, res)):
                res["reason"] = res.get("reason") or "ambiguous (bird's-eye peak ratio %.2f)" % pr
            else:
                res["ok"] = True
                res["reason"] = "verified (%s, score %.2f%s%s)" % (best["source"], best["score"],
                                                                    ", unique" if res["unique"] else "",
                                                                    res.pop("rivals_note", ""))
        res["time_s"] = time.time() - t0
        return res

    def _operator_rivals_rejected(self, src, best, res):
        """Low bird's-eye peak ratio of an operator hypothesis: True when the winner is inside the operator's window,
        nothing else fits, and every distinct bird's-eye rival inside the window that scores within min_peak_ratio of
        the winner's peak was verified and does not fit (ICP from it fails the checks or converges onto the winner).
        Rivals outside the window are ignored: the operator placed the robot inside it. Sets res["reason"] when not."""
        p = self.p
        win = best["hyp"].get("operator_window")
        if win is None or not res["unique"]:
            return False
        T = best["T"]

        def dyaw(A, yaw):
            return abs((math.atan2(A[1, 0], A[0, 0]) - yaw + math.pi) % (2 * math.pi) - math.pi)

        def in_window(A):
            return (np.hypot(*(A[:2, 3] - win["xy"])) <= win["radius_m"] and
                    (win["yaw"] is None or math.degrees(dyaw(A, win["yaw"])) <= win["yaw_half_deg"] + 1e-6))
        if not in_window(T):
            return False
        peaks = [(s, A) for s, A in win["peaks"] if in_window(A)]
        yaw_T = math.atan2(T[1, 0], T[0, 0])
        near = [s for s, A in peaks if np.hypot(*(A[:2, 3] - T[:2, 3])) <= 2.0 and math.degrees(dyaw(A, yaw_T)) <= 10.0]
        if not near:
            return False
        ref = max(near)          # the winner's bird's-eye peak (the best one within 2 m / 10 deg of the registered pose)
        rivals = []
        for s, A in sorted(peaks, key=lambda q: -q[0]):
            if s * p["min_peak_ratio"] < ref or np.hypot(*(A[:2, 3] - T[:2, 3])) <= 2.0:
                continue
            if all(np.hypot(*(A[:2, 3] - B[:2, 3])) > 2.0 or math.degrees(dyaw(A, math.atan2(B[1, 0], B[0, 0]))) > 10.0
                   for _, B in rivals):
                rivals.append((s, A))
        if len(rivals) > p["operator_max_rivals"]:
            res["reason"] = "ambiguous (bird's-eye peak ratio %.2f, %d rivals in the operator's window)" % (
                best["hyp"].get("bev_peak_ratio", 0.0), len(rivals))
            return False
        for s, A in rivals:
            Tr, ev, reason = self.verify(src, A)
            if reason in (None, "degenerate") and not self._same(Tr, T):
                res["reason"] = "ambiguous (bird's-eye rival %.1f m away fits, score %.2f / %.2f)" % (
                    np.hypot(*(Tr[:2, 3] - T[:2, 3])), float(ev.get("score", 0.0)), best["score"])
                return False
        res["rivals_note"] = ", %d bird's-eye rivals in the operator's window rejected" % len(rivals)
        return True

    def _same(self, A, B):
        D = inv(A) @ B
        return (np.linalg.norm(D[:2, 3]) < self.p["distinct_m"] and
                math.degrees(abs(math.atan2(D[1, 0], D[0, 0]))) < self.p["distinct_deg"])
