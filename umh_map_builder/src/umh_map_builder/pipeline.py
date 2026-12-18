"""Map build / incremental add: sessions -> pose graph -> loops -> optimised poses -> products + metrics, written as
a new version folder <map_root>/vNNNN (never modifies an existing version)."""
import copy
import csv
import datetime
import json
import os
import shutil
import time

import numpy as np
import yaml

from map_session_logger.geometry import inv, matrix_to_tq, pose_matrix, rot_angle, transform, yaw_of
from map_session_logger.session_format import to_plain, write_yaml_atomic

from . import __version__
from . import anchoring as AN
from . import annotations as ANN
from . import loops as L
from . import mapgen
from . import metrics as M
from . import surface_map
from .alignment import coarse_gnss_alignment
from .geodesy import EnuFrame, Georef, utm_zone
from .graph import PoseGraph, bias_key, key, odometry_sigmas
from .sessions import SessionData

DEFAULTS = {
    "graph": {"odom_base_t": 0.02, "odom_rel_t": 0.01, "odom_base_r": 0.002, "odom_rel_r": 0.002, "odom_rel_r_ang": 0.05,
              "jump_speed_mps": 3.0, "jump_rate_dps": 120.0, "jump_inflate": 20.0,
              "attitude_sigma_deg": 2.0, "gnss_min_dt_s": 5.0, "gnss_still_dt_s": 30.0, "gnss_sigma_floor_m": 1.0,
              "gnss_sigma_scale": 1.0, "gnss_huber": 1.345, "loop_robust": "cauchy", "loop_robust_c": 1.0,
              "loop_sigma_t_m": 0.08, "loop_sigma_r_deg": 0.5, "max_iterations": 100,
              "loop_max_residual_t_m": 1.0, "loop_max_residual_r_deg": 3.0, "outlier_rounds": 3,
              # GNSS under roofs (keyframe range-image covered fraction): sigma x (1 + inflate * covered), fixes at
              # keyframes with covered >= ignore dropped. Off by default (0 / null).
              "gnss_covered_inflate": 0.0, "gnss_covered_ignore": None,
              # GNSS bias: one constant (E, N, U) variable per session and GNSS group (gnss_groups: "std" = no RTK,
              # "rtk<k>" = RTK fixed segment k); prior: horizontal 0 +- sigma_h (x sqrt(segments) for RTK), vertical
              # from the reference DTM (alt - DTM - geoid N - antenna height) or 0 +- sigma_u without it
              "gnss_bias": True, "gnss_bias_sigma_h_std_m": 2.5, "gnss_bias_sigma_h_rtk_m": 5.0,
              "gnss_bias_sigma_u_m": 5.0,
              # RTK sigma floors: the reported 1-2 cm is not used as is. Horizontal 0.1 m: the robot's network RTK
              # (VRS) agrees with the LiDAR odometry to 2.5-3 cm rms in 30-60 s windows. Runs with worse time stamps or
              # lever arm need 1 m: the RTK of the 2024 lab bags agrees with the loop-consistent trajectories only to
              # ~0.15 m median / 0.3 m p95 and a small floor strains the loops and smears their map (driven cells
              # blocked: 0.01 m -> 42 %, 0.5 m -> 8 %, 1 m -> 2.2 %; horizontal 0.1 m with vertical 1 m -> 4.3 %).
              # Report: gnss_residual_bias_removed.
              "gnss_rtk_status_min": 2, "gnss_rtk_max_sigma_m": 0.05, "gnss_rtk_sigma_floor_m": 0.10,
              "gnss_rtk_sigma_floor_up_m": 1.0,
              "gnss_rtk_hop_m": 0.3, "gnss_rtk_hop_rel": 0.01, "gnss_rtk_gap_s": 120.0},
    "loops": dict(L.LOOP_DEFAULTS),
    "map": dict(mapgen.MAP_DEFAULTS),
    "metrics": {"overlap_step_m": 6.0, "overlap_radius_m": 4.0, "overlap_max_pairs": 150},
    "acceptance": {"min_inter_loops": 5, "distortion_segment_m": 10.0, "max_old_distortion_p95_m": 0.15,
                   "max_old_distortion_max_m": 0.5, "max_old_shift_p95_m": 5.0, "max_old_shift_max_m": 8.0,
                   "max_new_loop_residual_median_m": 0.3, "max_gnss_normalised_median": 2.5,
                   "gnss_check_rtk_sigma_m": 0.3,    # normaliser floor of RTK residuals: 2024 RTK vs the loop-
                                                     # consistent runs 0.12-0.16 m median, 0.3 m p95 (time sync)
                   "no_overlap_ok": True},
    "reuse_tol_m": 0.05,
    "surface": dict(surface_map.SURFACE_MAP_DEFAULTS),   # close-range surface cells (sessions with the stream)
    "anchoring": dict(AN.ANCHOR_DEFAULTS),               # T_etrs89_map + DTM vertical GNSS prior (anchoring.py)
    "georef_origin": "root",     # full build: ENU origin of the map root's LATEST version (keeps map coordinates
                                 # comparable); "new": median of the sessions' fixes
    "annotations_from": None,    # full build: version whose annotations are re-projected (default: the root's LATEST)
    "reuse_loops_from": None,    # full build: take the verified loops of this version among its identical sessions
}


def merged_params(user=None):
    p = copy.deepcopy(DEFAULTS)
    for k, v in (user or {}).items():
        if isinstance(v, dict) and isinstance(p.get(k), dict):
            p[k].update(v)
        else:
            p[k] = v
    return p


# ------------------------------------------------------------------------------------------------- versions
def next_version_dir(map_root):
    os.makedirs(map_root, exist_ok=True)
    n = [int(d[1:]) for d in os.listdir(map_root) if d.startswith("v") and d[1:].isdigit()]
    v = "v%04d" % ((max(n) if n else 0) + 1)
    return v, os.path.join(map_root, v)


def latest_version(map_root):
    f = os.path.join(map_root, "LATEST")
    if os.path.exists(f):
        with open(f) as fh:
            return fh.read().strip()
    n = [d for d in os.listdir(map_root) if d.startswith("v") and d[1:].isdigit()] if os.path.isdir(map_root) else []
    return sorted(n)[-1] if n else None


def load_version(vdir):
    with open(os.path.join(vdir, "manifest.yaml")) as f:
        man = yaml.safe_load(f)
    with open(os.path.join(vdir, "georef.yaml")) as f:
        geo = yaml.safe_load(f)
    poses = {s["name"]: np.load(os.path.join(vdir, "graph", "poses_%s.npy" % s["name"])) for s in man["sessions"]}
    loops = []
    lp = os.path.join(vdir, "graph", "loops.csv")
    if os.path.exists(lp):
        with open(lp) as f:
            for r in csv.DictReader(f):
                loops.append(r)
    return man, geo, poses, loops


def anchor_version(vdir, map_root=None, params=None, log=print):
    """T_etrs89_map of an existing version (read-only: nothing is written into the version): its base_link
    trajectories, voxel tiles (open-sky test) and inter-session loops (components). anchoring params as in the build;
    reference data from anchoring.reference_dir or <map_root>/cache/reference."""
    ap = AN.merged((params or {}).get("anchoring"))
    map_root = map_root or os.path.dirname(os.path.normpath(vdir))
    ref = AN.Reference.find(ap["reference_dir"] or os.path.join(map_root, "cache", "reference"))
    if ref is None:
        raise SystemExit("no reference data (reference.yaml) in %s" % (ap["reference_dir"] or os.path.join(
            map_root, "cache", "reference")))
    man, geo, _, loops = load_version(vdir)
    names = [s["name"] for s in man["sessions"]]
    trajs = []
    for n in names:
        with open(os.path.join(vdir, "trajectories", "%s_base_link.csv" % n)) as f:
            rows = list(csv.DictReader(f))
        T = np.tile(np.eye(4), (len(rows), 1, 1))
        for k, r in enumerate(rows):
            a = np.radians(float(r["yaw_deg"]))
            T[k, :2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
            T[k, :3, 3] = [float(r["x"]), float(r["y"]), float(r["z"])]
        trajs.append((n, T))
    with open(os.path.join(vdir, "tiles", "index.yaml")) as f:
        tiles = yaml.safe_load(f)["tiles"]
    tiles = tiles.values() if isinstance(tiles, dict) else tiles
    S = [np.c_[pc["x"], pc["y"], pc["z"]] for pc in (mapgen.read_pcd(os.path.join(vdir, "tiles", t["file"])) for t in tiles)]
    S = np.concatenate(S) if S else np.zeros((0, 3))
    links = sorted(set((names.index(r["session_a"]), names.index(r["session_b"])) for r in loops
                       if r["session_a"] != r["session_b"]))
    return AN.estimate_T(ref, EnuFrame.from_dict(geo["enu_origin"]), trajs, S, links, ap, log=log)


# ------------------------------------------------------------------------------------------------- graph
def odometry_glitches(sd, gp):
    """Boolean per odometry edge (k-1 -> k, index k): implausible speed or turn rate (odometry glitch)."""
    out = np.zeros(sd.n, bool)
    for k in range(1, sd.n):
        Trel = inv(sd.T_odom[k - 1]) @ sd.T_odom[k]
        d, a = float(np.linalg.norm(Trel[:3, 3])), float(rot_angle(Trel[:3, :3]))
        dt = max(sd.stamps[k] - sd.stamps[k - 1], 1e-3)
        out[k] = (d > 0.5 and d / dt > gp["jump_speed_mps"]) or np.degrees(a) / dt > gp["jump_rate_dps"]
    return out


def add_session_factors(pg, s, sd, gnss_obs, gp, log, bias_keys=None):
    """Odometry chain, attitude priors, GNSS priors and a weak gauge prior for session index s. bias_keys: dict
    (s, group) -> key of the GNSS bias variable of that group (None: no bias variables)."""
    n_jump = 0
    glitch = odometry_glitches(sd, gp)
    for k in range(1, sd.n):
        Trel = inv(sd.T_odom[k - 1]) @ sd.T_odom[k]
        d, a = float(np.linalg.norm(Trel[:3, 3])), float(rot_angle(Trel[:3, :3]))
        sig = odometry_sigmas(d, a, gp["odom_base_t"], gp["odom_rel_t"], gp["odom_base_r"], gp["odom_rel_r"], gp["odom_rel_r_ang"])
        if glitch[k]:
            sig = sig * gp["jump_inflate"]
            n_jump += 1
        pg.add_odometry(key(s, k - 1), key(s, k), Trel, sig, {"s": s, "k": k})
    U = sd.up_body()
    n_att = 0
    for k in range(sd.n):
        if np.all(np.isfinite(U[k])):
            pg.add_attitude(key(s, k), U[k], np.radians(gp["attitude_sigma_deg"]), info={"s": s, "k": k})
            n_att += 1
    for o in gnss_obs:
        bk = (bias_keys or {}).get((s, o.group))
        pg.add_gnss(key(s, o.kf), o.lever_kf, o.enu, o.sigma, huber=gp["gnss_huber"],
                    info={"s": s, "k": o.kf, "t": o.t, "group": o.group}, bias=bk)
    return {"odometry_edges": sd.n - 1, "odometry_jumps_downweighted": n_jump, "attitude_priors": n_att,
            "gnss_priors": len(gnss_obs)}


def add_loop_factors(pg, sessions, loops, gp):
    for lp in loops:
        sig = np.r_[[np.radians(gp["loop_sigma_r_deg"])] * 3, [gp["loop_sigma_t_m"]] * 3]
        rm = lp.stats.get("rmse", 0.05) if isinstance(lp.stats, dict) else 0.05
        sig = sig * max(1.0, rm / 0.05)
        kind = "intra" if lp.sa == lp.sb else "inter"
        pg.add_loop(key(lp.sb, lp.j), key(lp.sa, lp.i), lp.T_ji, sig, gp["loop_robust"], gp["loop_robust_c"],
                    info={"kind": kind, "loop": lp})


def optimise_with_outliers(sessions, init, gnss_obs, loops, gp, log, biases=None):
    """Build + optimise; drop loops whose residual exceeds the thresholds, re-optimise. biases: list of GNSS bias
    variables (dicts with s, group, key, init, prior_mean, prior_sigma; estimates written back to "estimate").
    Returns (pg, poses, kept, dropped, info)."""
    kept, dropped = list(loops), []
    info = {}
    bias_keys = {(b["s"], b["group"]): b["key"] for b in (biases or [])}
    for rnd in range(int(gp["outlier_rounds"]) + 1):
        pg = PoseGraph()
        info["factors"] = {}
        for b in biases or []:
            pg.insert_bias(b["key"], b["init"])
            pg.add_bias_prior(b["key"], b["prior_mean"], b["prior_sigma"], {"session": b["session"], "group": b["group"]})
        for s, sd in enumerate(sessions):
            for k in range(sd.n):
                pg.insert(key(s, k), init[s][k])
            info["factors"][sd.name] = add_session_factors(pg, s, sd, gnss_obs[s], gp, log, bias_keys)
            pg.add_prior(key(s, 0), init[s][0], np.r_[[np.radians(30)] * 3, [100.0] * 3])
        add_loop_factors(pg, sessions, kept, gp)
        t0 = time.time()
        info["optimisation"] = pg.optimize(gp["max_iterations"])
        info["optimisation"]["wall_s"] = round(time.time() - t0, 1)
        res = pg.loop_residuals()
        bad = [r[0]["loop"] for r in res if r[1] > gp["loop_max_residual_t_m"] or r[2] > gp["loop_max_residual_r_deg"]]
        log("  optimisation round %d: %d loops, error %.1f -> %.1f (%d it, %.1f s), %d loops over the residual limits" % (
            rnd, len(kept), info["optimisation"]["error_initial"], info["optimisation"]["error_final"],
            info["optimisation"]["iterations"], info["optimisation"]["wall_s"], len(bad)))
        if not bad or rnd == int(gp["outlier_rounds"]):
            break
        # drop the worst half of the offenders each round (robust kernels already limit their influence)
        bad_set = set(id(b) for b in sorted(bad, key=lambda l: -max([r[1] for r in res if r[0]["loop"] is l]))[:max(1, len(bad) // 2 + 1)])
        dropped += [l for l in kept if id(l) in bad_set]
        kept = [l for l in kept if id(l) not in bad_set]
    poses = [pg.poses([key(s, k) for k in range(sd.n)]) for s, sd in enumerate(sessions)]
    for b in biases or []:
        b["estimate"] = pg.bias(b["key"])
    return pg, poses, kept, dropped, info


def gnss_bias_variables(sessions, gnss_obs, labels, enu, init, gp, ref, ap, log):
    """One GNSS bias variable per (session, group) with decimated observations: prior (horizontal 0, vertical from the
    DTM where available) and initial value (median residual of the group's observations at the initial poses)."""
    out = []
    for s, sd in enumerate(sessions):
        groups = sorted(set(o.group for o in gnss_obs[s]), key=lambda g: (g != "std", g))
        n_rtk = sum(1 for g in groups if str(g).startswith("rtk"))
        t, E, S, st = sd.gnss_fixes(enu)
        for g in groups:
            rtk = str(g).startswith("rtk")
            sh = gp["gnss_bias_sigma_h_rtk_m"] * np.sqrt(max(1, n_rtk)) if rtk else gp["gnss_bias_sigma_h_std_m"]
            m = labels[s] == g
            obs = [o for o in gnss_obs[s] if o.group == g]
            # vertical prior from the DTM over the observations the graph uses, weighted like its factors
            la_o, lo_o, al_o = enu.to_geodetic(np.array([o.enu for o in obs]))
            dtm = AN.gnss_vertical_prior(ref, np.array([o.t for o in obs]), la_o, lo_o, al_o,
                                         sd.antenna_height_m(ap["base_height_m"]), ap,
                                         sigma_u=np.array([o.sigma[2] for o in obs]))
            mean = np.array([0.0, 0.0, dtm["mean"] if dtm else 0.0])
            sig = np.array([sh, sh, dtm["sigma"] if dtm else gp["gnss_bias_sigma_u_m"]])
            r = np.array([o.enu - (init[s][o.kf][:3, :3] @ o.lever_kf + init[s][o.kf][:3, 3]) for o in obs])
            out.append({"s": s, "session": sd.name, "group": g, "class": "rtk" if rtk else "std", "key": bias_key(len(out)),
                        "n_fixes": int(m.sum()), "n_priors": len(obs), "t_range_s": [round(float(t[m].min() - sd.stamps[0]), 1),
                                                                                    round(float(t[m].max() - sd.stamps[0]), 1)],
                        "prior_mean": mean, "prior_sigma": sig, "dtm": dtm, "init": np.median(r, axis=0)})
            log("  GNSS bias %s/%s: %d fixes (%d priors), prior (0, 0, %.2f) +- (%.1f, %.1f, %.2f) m%s" % (
                sd.name, g, m.sum(), len(obs), mean[2], sig[0], sig[1], sig[2],
                " (DTM, %d fixes)" % dtm["n"] if dtm else ""))
    return out


def fix_biases(sd, enu, labels, biases, s):
    """(M, 3) bias per usable fix of session s (NaN for groups without a bias variable)."""
    t, _, _, _ = sd.gnss_fixes(enu)
    B = np.full((len(t), 3), np.nan)
    for b in biases:
        if b["s"] == s and b.get("estimate") is not None:
            B[labels == b["group"]] = b["estimate"]
    return B


# ------------------------------------------------------------------------------------------------- main entry
def run(session_paths, map_root, params=None, parent=None, compare=None, log=print, skip_overlap_metrics=False,
        force=False):
    """Build a new map version from session_paths (full build), or add session_paths to the parent version
    (incremental). compare: dict session name -> list of (label, stamps, T) trajectories to compare with."""
    p = merged_params(params)
    gp = p["graph"]
    tic = time.time()
    vname, vdir = next_version_dir(map_root)
    parent_dir = os.path.join(map_root, parent) if parent else None
    parent_man, parent_geo, parent_poses, parent_loops = (None, None, {}, [])
    if parent_dir:
        parent_man, parent_geo, parent_poses, parent_loops = load_version(parent_dir)
        old_paths = [s["path"] for s in parent_man["sessions"]]
        new_paths = [sp for sp in session_paths if os.path.abspath(sp) not in old_paths]
        all_paths = old_paths + new_paths
    else:
        new_paths = list(session_paths)
        all_paths = list(session_paths)
    if not new_paths and parent_dir:
        raise SystemExit("nothing to add: all sessions are already in %s" % parent)
    log("== %s: %d sessions (%d new)%s" % (vname, len(all_paths), len(new_paths), " parent " + parent if parent else ""))
    sessions = [SessionData(sp) for sp in all_paths]
    names = [sd.name for sd in sessions]
    if len(set(names)) != len(names):
        raise SystemExit("duplicate session names: %s" % names)
    is_new = [sp in new_paths for sp in all_paths]
    # ---- georeference
    root_latest = latest_version(map_root)
    root_geo = None
    if not parent_geo and p.get("georef_origin", "root") == "root" and root_latest and \
            os.path.exists(os.path.join(map_root, root_latest, "georef.yaml")):
        with open(os.path.join(map_root, root_latest, "georef.yaml")) as f:
            root_geo = yaml.safe_load(f)
    if parent_geo or root_geo:
        enu = EnuFrame.from_dict((parent_geo or root_geo)["enu_origin"])
        if root_geo:
            log("  ENU origin of the map root's %s kept (georef_origin: root)" % root_latest)
    else:
        fx = []
        for sd in sessions:
            g = sd.s.gnss()
            if len(g["stamp"]):
                ok = (g["status"] >= 0) & np.isfinite(g["lat"])
                fx.append(np.c_[g["lat"][ok], g["lon"][ok], g["alt"][ok]])
        fx = np.concatenate(fx) if fx else np.zeros((0, 3))
        if len(fx) == 0:
            raise SystemExit("no GNSS fix in any session: cannot georeference the first map version")
        o = np.median(fx, axis=0)
        enu = EnuFrame(round(o[0], 5), round(o[1], 5), round(o[2], 1))
    log("  ENU origin lat %.5f lon %.5f alt %.1f" % (enu.lat0, enu.lon0, enu.h0))
    ap = AN.merged(p["anchoring"])
    ref = None
    if ap["enable"]:
        ref_dir = ap["reference_dir"] or os.path.join(map_root, "cache", "reference")
        ref = AN.Reference.find(ref_dir)
        log("  reference data: %s" % (ref.describe() if ref else "none in %s (no absolute anchoring)" % ref_dir))
    # ---- GNSS observations, coarse alignment, initial values
    gnss_obs, labels, coarse, init, report = [], [], [], [], {"sessions": {}}
    use_cov = gp.get("gnss_covered_inflate", 0.0) > 0 or gp.get("gnss_covered_ignore") is not None
    use_bias = bool(gp.get("gnss_bias", True))
    for s, sd in enumerate(sessions):
        cov = sd.covered_fractions(os.path.join(map_root, "cache", sd.fingerprint)) if use_cov else None
        if use_bias:
            lab, ginfo = sd.gnss_groups(enu, gp["gnss_rtk_status_min"], gp["gnss_rtk_max_sigma_m"], gp["gnss_rtk_hop_m"],
                                        gp["gnss_rtk_hop_rel"], gp["gnss_rtk_gap_s"])
        else:
            lab, ginfo = None, {}
        labels.append(lab)
        obs = sd.gnss_observations(enu, gp["gnss_min_dt_s"], gp["gnss_still_dt_s"], 1.0, 5.0, gp["gnss_sigma_floor_m"],
                                   gp["gnss_sigma_scale"], covered=cov, covered_inflate=gp.get("gnss_covered_inflate", 0.0),
                                   covered_ignore=gp.get("gnss_covered_ignore"), groups=lab,
                                   rtk_sigma_floor=np.array([gp["gnss_rtk_sigma_floor_m"]] * 2 + [
                                       gp["gnss_rtk_sigma_floor_up_m"]]) if use_bias else None)
        if cov is not None:
            report.setdefault("gnss_covered", {})[sd.name] = {
                "keyframes_covered_ge_0.5": int(np.sum(np.nan_to_num(cov) >= 0.5)),
                "priors_kept": len(obs)}
        gnss_obs.append(obs)
        T, st = coarse_gnss_alignment(sd, enu)
        if sd.name in parent_poses and len(parent_poses[sd.name]) == sd.n:
            init.append(parent_poses[sd.name].copy())
            Tc = init[-1][0] @ inv(sd.T_odom[0])
        else:
            if T is None:
                raise SystemExit("session %s has no usable GNSS track (%s); GNSS-free sessions are not supported yet"
                                 % (sd.name, st.get("reason")))
            Tc = T
            init.append(np.einsum("ij,njk->nik", T, sd.T_odom))
        coarse.append(T if T is not None else Tc)
        report["sessions"][sd.name] = {"path": sd.path, "keyframes": sd.n,
                                       "accel_bias_mps2": [round(float(v), 4) for v in sd.accel_bias()], "path_m": round(float(sd.path_m[-1]), 1) if sd.n else 0,
                                       "gnss_obs": len(obs), "coarse_alignment": st, "new": bool(is_new[s]),
                                       "gnss_groups": ginfo,
                                       "trajectory_source": sd.meta.get("source", {}).get("trajectory", {})}
        log("  %s: %d kf, %.0f m, %d GNSS priors, coarse align %s" % (sd.name, sd.n, sd.path_m[-1] if sd.n else 0, len(obs),
                                                                    {k: (round(v, 2) if isinstance(v, float) else v) for k, v in st.items()}))
    biases = None
    if use_bias:
        biases = gnss_bias_variables(sessions, gnss_obs, labels, enu, init, gp, ref, ap, log)
        # new sessions start at their GNSS minus the prior of their main group (e.g. the 2024 RTK: 28 m too high)
        # (the coarse alignments, kept for the report, are shifted the same way)
        for s, sd in enumerate(sessions):
            bs = [b for b in biases if b["s"] == s]
            if not bs:
                continue
            main = max(bs, key=lambda b: b["n_priors"])
            coarse[s] = coarse[s].copy()
            coarse[s][:3, 3] -= main["prior_mean"]
            if is_new[s] or not (sd.name in parent_poses and len(parent_poses[sd.name]) == sd.n):
                init[s][:, :3, 3] -= main["prior_mean"]
                for b in bs:
                    b["init"] = b["init"] + main["prior_mean"]
    coarse_poses = [np.einsum("ij,njk->nik", coarse[s], sd.T_odom) for s, sd in enumerate(sessions)]
    # ---- previous loops (incremental)
    loops_prev = []
    idx = {n: i for i, n in enumerate(names)}
    reuse_rows, reused_from = [], set()
    if not parent_dir and p.get("reuse_loops_from"):
        # full build re-using the verified loops of another version among the same sessions (same fingerprint and
        # keyframes): e.g. a rebuild with other graph parameters without re-verifying ~1000 candidates
        rman, _, _, rloops = load_version(os.path.join(map_root, p["reuse_loops_from"]))
        same = {s["name"] for s in rman["sessions"] if s["name"] in idx and s.get("fingerprint") ==
                sessions[idx[s["name"]]].fingerprint and s.get("keyframes") == sessions[idx[s["name"]]].n}
        reuse_rows = [r for r in rloops if r["session_a"] in same and r["session_b"] in same]
        reused_from = {idx[n] for n in same}
        log("  re-using %d verified loops of %s among %d sessions (no new candidates between them)" % (
            len(reuse_rows), p["reuse_loops_from"], len(same)))
    for r in list(parent_loops) + reuse_rows:
        if r["session_a"] in idx and r["session_b"] in idx:
            T = pose_matrix(np.array([float(r[c]) for c in ("x", "y", "z")]), np.array([float(r[c]) for c in ("qx", "qy", "qz", "qw")]))
            st = {"inlier_ratio": float(r["inlier_ratio"]), "rmse": float(r["rmse"]), "overlap": float(r.get("overlap", "nan")),
                  "score": float(r["inlier_ratio"]) * float(r.get("overlap", 1.0))}
            loops_prev.append(L.Loop(idx[r["session_a"]], int(r["kf_a"]), idx[r["session_b"]], int(r["kf_b"]), T, st, r["source"]))
    # ---- stage 1: odometry + gravity + GNSS (+ previous loops)
    log("stage 1: GNSS-anchored graph")
    pg1, est1, kept_prev, drop_prev, info1 = optimise_with_outliers(sessions, init, gnss_obs, loops_prev, gp, log, biases)
    for b in biases or []:
        b["stage1"] = b["estimate"]
    # ---- loop candidates + verification
    log("stage 2: loop closures")
    lp = p["loops"]
    cache_root = os.path.join(map_root, "cache")
    descs = []
    for sd in sessions:
        cf = os.path.join(cache_root, sd.fingerprint, "scancontext_v2.npz")  # v2: bias-corrected levelling
        if os.path.exists(cf):
            z = np.load(cf)
            descs.append((z["D"], z["ok"]))
        else:
            t0 = time.time()
            D, ok = L.session_descriptors(sd)
            os.makedirs(os.path.dirname(cf), exist_ok=True)
            np.savez_compressed(cf, D=D, ok=ok)
            descs.append((D, ok))
            log("  scan context %s: %d/%d keyframes (%.0f s)" % (sd.name, ok.sum(), sd.n, time.time() - t0))
    if parent_dir:
        pairs = [(a, b) for a in range(len(sessions)) for b in range(a, len(sessions)) if is_new[a] or is_new[b]]
    elif reused_from:
        pairs = [(a, b) for a in range(len(sessions)) for b in range(a, len(sessions))
                 if not (a in reused_from and b in reused_from)]
    else:
        pairs = None
    cands = L.find_candidates(sessions, est1, descs, lp, pairs=pairs, log=log)
    cache = L.TargetCache(sessions, lp)
    new_loops, rejects = [], {}
    t0 = time.time()
    cands = sorted(cands, key=lambda c: (c.sb, c.j))  # target cache locality
    for n, c in enumerate(cands):
        res, ev = L.verify(c, sessions, est1, lp, cache)
        if res is None:
            rejects[ev.get("reject")] = rejects.get(ev.get("reject"), 0) + 1
        else:
            new_loops.append(res)
        if (n + 1) % 100 == 0:
            log("  verified %d/%d candidates: %d accepted (%.0f s)" % (n + 1, len(cands), len(new_loops), time.time() - t0))
    new_loops = L.thin_loops(new_loops, sessions, lp["min_spacing_m"])
    log("  %d candidates -> %d verified loops (rejected: %s) in %.0f s" % (len(cands), len(new_loops), rejects, time.time() - t0))
    # ---- stage 3: final graph
    log("stage 3: final graph")
    for b in biases or []:
        b["init"] = b["stage1"]
    pg, poses, kept, dropped, info = optimise_with_outliers(sessions, est1, gnss_obs, kept_prev + new_loops, gp, log, biases)
    anchor = None
    if parent_dir:
        # keep the parent's map frame: the new GNSS data shifts the whole solution rigidly; undo that (4 DoF)
        poses_raw = poses
        poses, anchor = reanchor_to_parent(sessions, poses, parent_poses, is_new)
        est1, _ = reanchor_to_parent(sessions, est1, parent_poses, is_new, anchor["T"])
        reanchor_biases(biases, gnss_obs, poses_raw, anchor["T"])
        log("  re-anchored to %s: shift %.2f m, yaw %.3f deg (georeference change absorbed)" % (
            parent, anchor["shift_m"], anchor["yaw_deg"]))
    for b in biases or []:
        log("  GNSS bias %s/%s: (%.2f, %.2f, %.2f) m (prior (%.2f, %.2f, %.2f))" % (
            b["session"], b["group"], b["estimate"][0], b["estimate"][1], b["estimate"][2], b["prior_mean"][0],
            b["prior_mean"][1], b["prior_mean"][2]))
    fixb = [fix_biases(sd, enu, labels[s], biases, s) if biases else None for s, sd in enumerate(sessions)]
    floors = [norm_floors(labels[s], p["acceptance"]["gnss_check_rtk_sigma_m"]) if biases else None
              for s, sd in enumerate(sessions)]
    # ---- acceptance (incremental)
    accept = {"status": "accepted", "checks": {}}
    if parent_dir:
        accept = acceptance(sessions, poses, parent_poses, kept, is_new, pg, enu, p["acceptance"], log, gp, fixb, floors)
        if accept["status"] != "accepted" and not force:
            rej_dir = os.path.join(map_root, "rejected", "%s_%s" % (datetime.datetime.now().strftime("%Y%m%d_%H%M%S"),
                                                                    "_".join(sessions[s].name for s in range(len(sessions)) if is_new[s])))
            os.makedirs(rej_dir, exist_ok=True)
            with open(os.path.join(rej_dir, "acceptance.json"), "w") as f:
                json.dump(to_plain(accept), f, indent=1)
            log("REJECTED: %s (report %s); no new version written (use --force to override)" % (accept["reasons"], rej_dir))
            return None, accept
        if accept["status"] != "accepted":
            accept["status"] = "forced"
    # ---- write version
    os.makedirs(os.path.join(vdir, "graph"))
    os.makedirs(os.path.join(vdir, "trajectories"))
    write_graph(vdir, sessions, poses, coarse, kept, pg)
    if biases:
        write_biases(vdir, biases, ref, report)
    # ---- products
    log("products: tiles + dynamic removal")
    mp = p["map"]
    t0 = time.time()
    tiles_only, reused = None, []
    if parent_dir:
        tiles_only = tiles_to_rebuild(sessions, poses, parent_poses, is_new, mp, p["reuse_tol_m"])
    tiles, mstats, samples, removed = mapgen.build_tiles(sessions, poses, vdir, mp, tiles_only=tiles_only, log=log)
    if parent_dir:
        tiles, reused, samples = reuse_parent_tiles(parent_dir, vdir, tiles, tiles_only, samples)
    fine_tiles = mstats.pop("fine_tiles", None)
    if fine_tiles is not None or (parent_dir and os.path.isdir(os.path.join(parent_dir, "tiles_fine"))):
        fine_tiles = reuse_parent_fine(parent_dir, vdir, fine_tiles or {}, tiles_only) if parent_dir else fine_tiles
        write_yaml_atomic(os.path.join(vdir, "tiles_fine", "index.yaml"),
                          to_plain({"tile_m": mp["tile_m"], "voxel_m": mstats.get("fine_voxel_m") or mp.get("fine_voxel_m"),
                                    "frame": "map",
                                    "fields": "x y z count", "note": "fine voxels of the close points recorded in "
                                    "fine-map zones (sessions' fine_xyz), dynamic voxels of the 0.2 m map removed",
                                    "tiles": sorted(fine_tiles.values(), key=lambda t: (t["ix"], t["iy"]))}))
        log("  fine tiles: %d (%d points)" % (len(fine_tiles), sum(t["points"] for t in fine_tiles.values())))
    if surface_map.has_surface(sessions):
        t1 = time.time()
        sidx = surface_map.build_surface(sessions, poses, vdir, p["surface"], log=log)
        report["surface"] = {"tiles": len(sidx["tiles"]), "cells": int(sum(t["cells"] for t in sidx["tiles"])),
                             "per_session": sidx["per_session"], "wall_s": round(time.time() - t1, 1)}
    write_yaml_atomic(os.path.join(vdir, "tiles", "index.yaml"),
                      to_plain({"tile_m": mp["tile_m"], "voxel_m": mp["voxel_m"], "frame": "map",
                                "fields": "x y z reflectivity intensity count observations sessions",
                                "naming": "tile_<floor(x/tile_m)>_<floor(y/tile_m)>.pcd",
                                "tiles": sorted(tiles.values(), key=lambda t: (t["ix"], t["iy"]))}))
    # ---- absolute anchoring (T_etrs89_map; the map frame is not moved), georeference, trajectories, annotations
    t_anchor = None
    if ref is not None:
        t1 = time.time()
        links = sorted(set((l.sa, l.sb) for l in kept if l.sa != l.sb))
        Tb = [(sd.name, poses[s] @ inv(sd.s.T_base_scan())) for s, sd in enumerate(sessions)]
        try:
            t_anchor = AN.estimate_T(ref, enu, Tb, samples, links, ap, log=log)
        except Exception as e:  # derived: never fail a map build for it
            log("  anchoring failed: %r" % e)
            t_anchor = {"accepted": False, "reasons": ["error: %r" % e]}
        pa = (parent_geo or {}).get("T_etrs89_map") or {}
        if t_anchor is not None and not t_anchor.get("accepted") and pa.get("accepted"):
            # the frame is kept by the re-anchoring: the parent's accepted estimate stays valid
            t_anchor = dict(pa, inherited_from=parent, new_estimate={k: t_anchor.get(k) for k in (
                "dx_m", "dy_m", "dz_m", "yaw_deg", "reasons")})
            log("  anchoring: new estimate not accepted, the parent's T_etrs89_map is kept")
        if t_anchor is not None:
            t_anchor["wall_s"] = round(time.time() - t1, 1)
    geo = georef_doc(enu, t_anchor, ref, biases)
    write_yaml_atomic(os.path.join(vdir, "georef.yaml"), to_plain(geo))
    write_trajectories(vdir, sessions, poses, enu, Georef(to_plain(geo)))
    report["anchoring"] = t_anchor
    src_v = parent if parent_dir else (p.get("annotations_from") or root_latest)
    try:
        report["annotations"] = ANN.follow_version(map_root, vdir, src_v, log=log)
    except Exception as e:  # annotations are derived data: never fail a map build for them
        log("  annotations: re-projection failed (%s)" % e)
        report["annotations"] = {"error": str(e)}
    log("  %d tiles (%d rebuilt, %d reused) in %.0f s" % (len(tiles), len(tiles) - len(reused), len(reused), time.time() - t0))
    # ---- metrics
    log("metrics")
    rep = report
    rep["version"] = vname
    rep["parent"] = parent
    rep["loops"] = {"candidates": len(cands), "verified_new": len(new_loops), "rejected_by_check": rejects,
                    "kept_after_optimisation": len(kept), "dropped_as_outliers": len(dropped),
                    "intra": sum(1 for l in kept if l.sa == l.sb), "inter": sum(1 for l in kept if l.sa != l.sb),
                    "by_source": {s: sum(1 for l in kept if l.source == s) for s in ("proximity", "scancontext")},
                    "residuals": M.loop_residual_stats(pg.loop_residuals())}
    rep["graph"] = info
    rep["graph_stage1"] = info1
    for s, sd in enumerate(sessions):
        r = rep["sessions"][sd.name]
        r["gnss_residual_final"], _ = M.gnss_residuals(sd, poses[s], enu)
        if fixb[s] is not None:
            r["gnss_residual_bias_removed"], _ = M.gnss_residuals(sd, poses[s], enu, fixb[s], floors[s])
        r["gnss_residual_coarse"], _ = M.gnss_residuals(sd, coarse_poses[s], enu)
        r["vs_input_odometry"] = M.trajectory_vs(sd, poses[s], sd.odom.stamps, sd.odom.T)
        for label, st, T in (compare or {}).get(sd.name, []):
            r["vs_%s" % label] = M.trajectory_vs(sd, poses[s], st, T)
        shift = np.linalg.norm(poses[s][:, :3, 3] - coarse_poses[s][:, :3, 3], axis=1)
        r["correction_vs_coarse_m"] = M._stats(shift)
    rep["map"] = mstats
    rep["map"]["tiles"] = len(tiles)
    rep["map"]["tiles_reused"] = len(reused)
    if not skip_overlap_metrics:
        rep["overlap"] = {}
        mm = p["metrics"]
        for a in range(len(sessions)):
            for b in range(a + 1, len(sessions)):
                if parent_dir and not (is_new[a] or is_new[b]):
                    continue
                pair = "%s__%s" % (names[a], names[b])
                t0 = time.time()
                fin, rows = M.overlap_consistency(sessions, poses, a, b, mm["overlap_step_m"], mm["overlap_radius_m"],
                                                  mm["overlap_max_pairs"])
                coa, rows0 = M.overlap_consistency(sessions, est1, a, b, mm["overlap_step_m"], mm["overlap_radius_m"],
                                                   mm["overlap_max_pairs"])
                # with --reuse-loops the stage-1 graph already has the re-used loops: not a GNSS-only reference
                rep["overlap"][pair] = {"final": fin, "gnss_only_graph": coa, "stage1_reused_loops": len(reuse_rows)}
                with open(os.path.join(vdir, "overlap_%s.json" % pair), "w") as f:
                    json.dump({"final": rows, "gnss_only_graph": rows0}, f, indent=0)
                log("  overlap %s: %d pairs, residual ICP correction median %s m (%s: %s m) [%.0f s]" % (
                    pair, fin["all"]["pairs"], fin["all"]["residual_correction_t_m"].get("median"),
                    "stage-1 graph with %d re-used loops" % len(reuse_rows) if reuse_rows else "GNSS-only graph",
                    coa["all"]["residual_correction_t_m"].get("median"), time.time() - t0))
    rep["acceptance"] = accept
    if anchor is not None:
        rep["reanchor_to_parent"] = {k: v for k, v in anchor.items() if k != "T"}
    rep["wall_s"] = round(time.time() - tic, 1)
    render_top_view(vdir, sessions, poses, samples, removed, kept)
    with open(os.path.join(vdir, "report.json"), "w") as f:
        json.dump(to_plain(rep), f, indent=1)
    write_report_md(vdir, rep)
    man = {"format": "umh_map/1", "version": vname, "parent": parent, "created_utc": datetime.datetime.utcnow().isoformat() + "Z",
           "software": {"package": "umh_map_builder", "version": __version__},
           "sessions": [{"name": sd.name, "path": sd.path, "fingerprint": sd.fingerprint, "keyframes": sd.n,
                         "added_in": (vname if is_new[s] else _added_in(parent_man, sd.name))} for s, sd in enumerate(sessions)],
           "params": p, "acceptance": accept,
           "summary": {"loops_intra": rep["loops"]["intra"], "loops_inter": rep["loops"]["inter"], "tiles": len(tiles),
                       "voxels_dynamic_removed": mstats.get("voxels_dynamic", 0),
                       "gnss_h_median_m": {sd.name: rep["sessions"][sd.name]["gnss_residual_final"].get("horizontal_m", {}).get("median")
                                           for sd in sessions},
                       "gnss_biases_m": {"%s/%s" % (b["session"], b["group"]): [round(float(v), 2) for v in b["estimate"]]
                                         for b in (biases or [])},
                       "T_etrs89_map": ({k: t_anchor.get(k) for k in ("accepted", "dx_m", "dy_m", "dz_m", "yaw_deg")}
                                        if t_anchor else None)}}
    write_yaml_atomic(os.path.join(vdir, "manifest.yaml"), to_plain(man))
    with open(os.path.join(map_root, "LATEST.tmp"), "w") as f:
        f.write(vname + "\n")
    os.replace(os.path.join(map_root, "LATEST.tmp"), os.path.join(map_root, "LATEST"))
    log("== %s written to %s (%.0f s)" % (vname, vdir, time.time() - tic))
    return vdir, rep


def _added_in(parent_man, name):
    for s in (parent_man or {}).get("sessions", []):
        if s["name"] == name:
            return s.get("added_in")
    return None


def reanchor_biases(biases, gnss_obs, poses, T):
    """GNSS biases consistent with the re-anchored poses (fix = antenna + b): b' = b + c - T c, c = mean antenna
    position of the group's observations before re-anchoring (exact for the translation, first order in the yaw)."""
    for b in biases or []:
        obs = [o for o in gnss_obs[b["s"]] if o.group == b["group"]]
        if not obs:
            continue
        P = poses[b["s"]]
        c = np.mean([P[o.kf][:3, :3] @ o.lever_kf + P[o.kf][:3, 3] for o in obs], axis=0)
        b["estimate"] = b["estimate"] + c - (T[:3, :3] @ c + T[:3, 3])


def norm_floors(labels, rtk_floor):
    """Normaliser floor per fix for the GNSS acceptance check: rtk_floor for RTK groups, 0 for the others (their
    reported sigma, metres, is used as is)."""
    return np.array([rtk_floor if str(g).startswith("rtk") else 0.0 for g in labels]) if labels is not None else None


def reanchor_to_parent(sessions, poses, parent_poses, is_new, T=None):
    """Rigid 4-DoF transform (yaw + xyz) that brings the old sessions' keyframes back onto the parent version, applied
    to all sessions so the map frame stays stable across versions. Returns (poses, info)."""
    from .alignment import weighted_rigid_2d
    from map_session_logger.geometry import rot_z
    if T is None:
        P, Q = [], []
        for s, sd in enumerate(sessions):
            old = parent_poses.get(sd.name)
            if not is_new[s] and old is not None and len(old) == sd.n:
                P.append(poses[s][:, :3, 3])
                Q.append(old[:, :3, 3])
        T = np.eye(4)
        if P:
            P, Q = np.concatenate(P), np.concatenate(Q)
            yaw, t2 = weighted_rigid_2d(P[:, :2], Q[:, :2], np.ones(len(P)))
            T[:3, :3] = rot_z(yaw)
            T[:2, 3] = t2
            T[2, 3] = float(np.median(Q[:, 2] - P[:, 2]))
    out = [np.einsum("ij,njk->nik", T, P_) for P_ in poses]
    return out, {"T": T, "shift_m": float(np.linalg.norm(T[:3, 3])), "yaw_deg": float(np.degrees(np.arctan2(T[1, 0], T[0, 0])))}


def local_distortion(P_old, P_new, path_m, seg_m=10.0):
    """Change of the relative position between keyframes ~seg_m apart along the path (expressed in the first
    keyframe's frame): how much the existing map's local geometry is bent, independent of smooth absolute shifts."""
    j = np.searchsorted(path_m, path_m + seg_m)
    k = np.where(j < len(path_m))[0]
    if len(k) == 0:
        return np.zeros(0), k, k
    j = j[k]
    ro = np.einsum("nji,nj->ni", P_old[k, :3, :3], P_old[j, :3, 3] - P_old[k, :3, 3])
    rn = np.einsum("nji,nj->ni", P_new[k, :3, :3], P_new[j, :3, 3] - P_new[k, :3, 3])
    return np.linalg.norm(ro - rn, axis=1), k, j


def acceptance(sessions, poses, parent_poses, kept, is_new, pg, enu, ap, log, gp=None, fix_bias=None, floors=None):
    """Accept a new session if it is tied to the map by enough consistent loops (or covers new ground and agrees
    with its GNSS) and does not bend the existing map locally. Smooth absolute shifts of the old map are expected:
    every run's GNSS refines a georeference that is only good to a few metres; they are reported, and only bounded
    loosely (max_old_shift_*). fix_bias / floors (per session, from the graph's GNSS bias variables): the GNSS check
    uses the residuals after removing each group's constant bias (a constant RTK base / anchoring offset is not a
    disagreement; a different shape is), normalised by max(reported sigma, floor)."""
    checks, reasons = {}, []
    new_idx = [s for s in range(len(sessions)) if is_new[s]]
    inter_new = [l for l in kept if (l.sa in new_idx) != (l.sb in new_idx)]
    checks["inter_loops_with_map"] = len(inter_new)
    shifts, strain, at_glitch = [], [], []
    for s, sd in enumerate(sessions):
        if not is_new[s] and sd.name in parent_poses and len(parent_poses[sd.name]) == sd.n:
            shifts.append(np.linalg.norm(poses[s][:, :3, 3] - parent_poses[sd.name][:, :3, 3], axis=1))
            d, k0, k1 = local_distortion(parent_poses[sd.name], poses[s], sd.path_m, ap["distortion_segment_m"])
            # segments across an odometry glitch of the old session were unreliable: changes there are corrections
            g = np.cumsum(odometry_glitches(sd, gp or DEFAULTS["graph"]))
            bad = (g[k1] - g[k0]) > 0
            strain.append(d[~bad])
            if bad.any():
                at_glitch.append({"session": sd.name, "segments": int(bad.sum()), "max_change_m": round(float(d[bad].max()), 3),
                                  "t_s": round(float(sd.stamps[k0[bad][np.argmax(d[bad])]] - sd.stamps[0]), 1)})
    sh = np.concatenate(shifts) if shifts else np.zeros(0)
    st = np.concatenate(strain) if strain else np.zeros(0)
    checks["old_keyframe_shift_m"] = M._stats(sh)
    checks["old_map_local_distortion_m_per_%gm" % ap["distortion_segment_m"]] = M._stats(st)
    checks["old_map_corrections_at_odometry_glitches"] = at_glitch
    res = [r for r in pg.loop_residuals() if (r[0]["loop"].sa in new_idx) or (r[0]["loop"].sb in new_idx)]
    checks["new_loop_residual_t_m"] = M._stats([r[1] for r in res])
    gn = {}
    for s in new_idx:
        if fix_bias is not None and fix_bias[s] is not None:
            g, _ = M.gnss_residuals(sessions[s], poses[s], enu, fix_bias[s], floors[s])
            g["bias_removed"] = True
        else:
            g, _ = M.gnss_residuals(sessions[s], poses[s], enu)
        gn[sessions[s].name] = g
    checks["new_session_gnss"] = gn
    if len(inter_new) < ap["min_inter_loops"]:
        # a session that only covers new ground is fine if it agrees with GNSS
        if not (ap["no_overlap_ok"] and _covers_new_ground(sessions, poses, is_new)):
            reasons.append("only %d inter-session loops with the map (< %d)" % (len(inter_new), ap["min_inter_loops"]))
        else:
            checks["note"] = "new session does not overlap the map: accepted on GNSS consistency only"
    if len(st) and (np.percentile(st, 95) > ap["max_old_distortion_p95_m"] or st.max() > ap["max_old_distortion_max_m"]):
        reasons.append("the existing map would be bent: relative position over %g m changes p95 %.2f m, max %.2f m" % (
            ap["distortion_segment_m"], np.percentile(st, 95), st.max()))
    if len(sh) and (np.percentile(sh, 95) > ap["max_old_shift_p95_m"] or sh.max() > ap["max_old_shift_max_m"]):
        reasons.append("the existing map would move by more than the GNSS uncertainty: p95 %.2f m, max %.2f m" % (
            np.percentile(sh, 95), sh.max()))
    if res and np.median([r[1] for r in res]) > ap["max_new_loop_residual_median_m"]:
        reasons.append("new loops do not agree after optimisation (median residual %.2f m)" % np.median([r[1] for r in res]))
    for n, g in gn.items():
        med = g.get("normalised_h", {}).get("median")
        if med is not None and med > ap["max_gnss_normalised_median"]:
            reasons.append("session %s disagrees with its GNSS (median normalised residual %.1f)" % (n, med))
    out = {"status": "accepted" if not reasons else "rejected", "reasons": reasons, "checks": checks}
    log("  acceptance: %s %s (inter loops %d, old map: local distortion p95 %s m, smooth shift p95 %s m)" % (
        out["status"], reasons, len(inter_new), M._stats(st).get("p95"), checks["old_keyframe_shift_m"].get("p95")))
    return out


def _covers_new_ground(sessions, poses, is_new, radius=15.0):
    from scipy.spatial import cKDTree
    old = [poses[s][:, :2, 3] for s in range(len(sessions)) if not is_new[s]]
    if not old:
        return True
    tree = cKDTree(np.concatenate(old))
    frac = []
    for s in range(len(sessions)):
        if is_new[s]:
            d, _ = tree.query(poses[s][:, :2, 3])
            frac.append(np.mean(d < radius))
    return max(frac) < 0.1


def tiles_to_rebuild(sessions, poses, parent_poses, is_new, mp, tol):
    new = [s for s in range(len(sessions)) if is_new[s]]
    out = mapgen.tiles_touched(sessions, poses, new, mp)
    moved_poses = []
    for s, sd in enumerate(sessions):
        if is_new[s]:
            continue
        old = parent_poses.get(sd.name)
        if old is None or len(old) != sd.n:
            moved_poses.append(poses[s])
            continue
        d = np.linalg.norm(poses[s][:, :3, 3] - old[:, :3, 3], axis=1)
        da = np.degrees(rot_angle(np.einsum("nji,njk->nik", old[:, :3, :3], poses[s][:, :3, :3])))
        m = (d > tol) | (da * np.pi / 180 * mp["map_max_range_m"] > 2 * tol)
        if m.any():
            moved_poses.append(np.concatenate([poses[s][m], old[m]]))
    if moved_poses:
        out |= mapgen.tiles_touched([None] * len(moved_poses), moved_poses, range(len(moved_poses)), mp)
    return out


def reuse_parent_tiles(parent_dir, vdir, tiles, rebuilt, samples):
    with open(os.path.join(parent_dir, "tiles", "index.yaml")) as f:
        pidx = yaml.safe_load(f)
    reused = []
    extra = [samples] if samples is not None else []
    for t in pidx.get("tiles", []):
        k = (t["ix"], t["iy"])
        if k in rebuilt:
            continue
        src = os.path.join(parent_dir, "tiles", t["file"])
        dst = os.path.join(vdir, "tiles", t["file"])
        try:
            os.link(src, dst)
        except OSError:
            shutil.copy2(src, dst)
        tiles[k] = t
        reused.append(k)
        pc = mapgen.read_pcd(dst)
        extra.append(np.c_[pc["x"], pc["y"], pc["z"], pc["reflectivity"]].astype(np.float32))
    return tiles, reused, (np.concatenate(extra) if extra else samples)


def reuse_parent_fine(parent_dir, vdir, fine, rebuilt):
    """Fine tiles of the tiles that were not rebuilt are hard-linked from the parent (like the 0.2 m tiles)."""
    idx = os.path.join(parent_dir, "tiles_fine", "index.yaml")
    if not os.path.exists(idx):
        return fine
    with open(idx) as f:
        pidx = yaml.safe_load(f)
    os.makedirs(os.path.join(vdir, "tiles_fine"), exist_ok=True)
    for t in pidx.get("tiles", []):
        k = (t["ix"], t["iy"])
        if (rebuilt is not None and k in rebuilt) or k in fine:
            continue
        src, dst = os.path.join(parent_dir, "tiles_fine", t["file"]), os.path.join(vdir, "tiles_fine", t["file"])
        try:
            os.link(src, dst)
        except OSError:
            shutil.copy2(src, dst)
        fine[k] = t
    return fine


# ------------------------------------------------------------------------------------------------- outputs
def write_graph(vdir, sessions, poses, coarse, loops, pg):
    for s, sd in enumerate(sessions):
        np.save(os.path.join(vdir, "graph", "poses_%s.npy" % sd.name), poses[s])
        np.save(os.path.join(vdir, "graph", "coarse_%s.npy" % sd.name), coarse[s])
    res = {id(r[0]["loop"]): r for r in pg.loop_residuals()}
    with open(os.path.join(vdir, "graph", "loops.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["session_a", "kf_a", "session_b", "kf_b", "x", "y", "z", "qx", "qy", "qz", "qw", "source", "inlier_ratio",
                    "rmse", "overlap", "residual_t_m", "residual_r_deg"])
        for lp in loops:
            t, q = matrix_to_tq(lp.T_ji)
            r = res.get(id(lp))
            w.writerow([sessions[lp.sa].name, lp.i, sessions[lp.sb].name, lp.j] + ["%.6f" % v for v in t] + ["%.9f" % v for v in q]
                       + [lp.source, "%.4f" % lp.stats.get("inlier_ratio", float("nan")), "%.4f" % lp.stats.get("rmse", float("nan")),
                          "%.4f" % lp.stats.get("overlap", float("nan")), "%.4f" % (r[1] if r else float("nan")), "%.4f" % (r[2] if r else float("nan"))])


def write_trajectories(vdir, sessions, poses, enu, georef=None):
    """trajectories/<session>.tum (scan frame) and <session>_base_link.csv: stamp, x, y, z, yaw_deg, lat, lon, alt
    (map-frame lat/lon, legacy) and, when the version has an accepted T_etrs89_map, lat_etrs89, lon_etrs89, h_etrs89
    (absolute)."""
    absolute = georef is not None and georef.anchored
    for s, sd in enumerate(sessions):
        P = poses[s]
        t, q = matrix_to_tq(P)
        np.savetxt(os.path.join(vdir, "trajectories", "%s.tum" % sd.name), np.c_[sd.stamps, t, q], fmt="%.6f",
                   header="map-frame poses of the scan frame (%s) at the keyframes: stamp x y z qx qy qz qw" %
                          sd.meta.get("frames", {}).get("scan", "scan"))
        Tb = P @ inv(sd.s.T_base_scan())
        lat, lon, alt = enu.to_geodetic(Tb[:, :3, 3])
        if absolute:
            la2, lo2, h2 = georef.map_to_etrs89(Tb[:, :3, 3])
        with open(os.path.join(vdir, "trajectories", "%s_base_link.csv" % sd.name), "w") as f:
            f.write("stamp,x,y,z,yaw_deg,lat,lon,alt%s\n" % (",lat_etrs89,lon_etrs89,h_etrs89" if absolute else ""))
            for k in range(sd.n):
                f.write("%.6f,%.3f,%.3f,%.3f,%.2f,%.8f,%.8f,%.3f" % (sd.stamps[k], Tb[k, 0, 3], Tb[k, 1, 3], Tb[k, 2, 3],
                                                                     np.degrees(yaw_of(Tb[k, :3, :3])), lat[k], lon[k], alt[k]))
                f.write(",%.8f,%.8f,%.3f\n" % (la2[k], lo2[k], h2[k]) if absolute else "\n")


def georef_doc(enu, t_anchor, ref, biases):
    """georef.yaml: ENU origin (the map frame), T_enu_map (identity), T_etrs89_map (absolute anchoring) and the
    altitude datum."""
    dtm_prior = bool(biases) and any(b.get("dtm") for b in biases)
    geo = {"frame": "map", "datum": "WGS84", "enu_origin": enu.as_dict(), "utm_zone_of_origin": "%dN" % utm_zone(enu.lon0),
           "T_enu_map": np.eye(4).tolist(),
           "alt_datum": "ellipsoidal (WGS84 / ETRS89); GNSS vertical biases anchored on the reference DTM" if dtm_prior
           else "as the NavSatFix altitude of the anchoring sessions (ellipsoidal for the 2026 receiver)",
           "notes": "map frame = local ENU tangent plane at enu_origin (x east, y north, z up). Map-frame lat/lon "
                    "(geodetic->ECEF->ENU at enu_origin; the GUI, path graph, annotations) inherit the GNSS errors of "
                    "the sessions; absolute ETRS89 coordinates = T_etrs89_map * p (when accepted; geodesy.Georef)."}
    if ref is not None and ref.has_dtm:
        geo["geoid_undulation_m"] = ref.geoid_undulation_m
    if t_anchor is not None:
        geo["T_etrs89_map"] = dict(t_anchor)    # checks incl. per-session and per-component (unlinked parts) offsets
    return geo


def write_biases(vdir, biases, ref, report):
    """graph/gnss_biases.yaml (+ report["gnss_biases"]): every GNSS bias variable with its prior and estimate."""
    rows = []
    for b in biases:
        rows.append({"session": b["session"], "group": b["group"], "class": b["class"], "fixes": b["n_fixes"],
                     "priors": b["n_priors"], "t_range_s": b["t_range_s"],
                     "prior_mean_m": [round(float(v), 3) for v in b["prior_mean"]],
                     "prior_sigma_m": [round(float(v), 3) for v in b["prior_sigma"]], "dtm": b.get("dtm"),
                     "stage1_m": [round(float(v), 3) for v in b.get("stage1", b["estimate"])],
                     "estimate_m": [round(float(v), 3) for v in b["estimate"]]})
    doc = {"format": "umh_gnss_biases/1", "frame": "map",
           "convention": "GNSS fix = antenna position (map frame) + bias; vertical prior from the reference DTM "
                         "(alt - DTM - geoid N - antenna height) where available",
           "biases": rows}
    write_yaml_atomic(os.path.join(vdir, "graph", "gnss_biases.yaml"), to_plain(doc))
    report["gnss_biases"] = rows


def render_top_view(vdir, sessions, poses, samples, removed, loops):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    img, ext = mapgen.raster(samples, 0.25, "height")
    fig, ax = plt.subplots(figsize=(14, 11))
    if np.isfinite(img).any():
        lo, hi = np.nanpercentile(img, [2, 98])
        ax.imshow(img, origin="lower", extent=ext, cmap="gray", vmin=lo, vmax=hi, interpolation="nearest")
    cols = ["tab:orange", "tab:blue", "tab:green", "tab:purple", "tab:brown", "tab:pink"]
    for s, sd in enumerate(sessions):
        ax.plot(poses[s][:, 0, 3], poses[s][:, 1, 3], "-", color=cols[s % len(cols)], lw=1.0, label=sd.name)
    for lp in loops:
        a, b = poses[lp.sa][lp.i][:2, 3], poses[lp.sb][lp.j][:2, 3]
        ax.plot([a[0], b[0]], [a[1], b[1]], "-", color="lime" if lp.sa != lp.sb else "yellow", lw=1.5)
    ax.plot([], [], "-", color="lime", label="inter-session loops (%d)" % sum(1 for l in loops if l.sa != l.sb))
    ax.plot([], [], "-", color="yellow", label="intra-session loops (%d)" % sum(1 for l in loops if l.sa == l.sb))
    if removed is not None and len(removed):
        ax.plot(removed[:, 0], removed[:, 1], ",", color="red", alpha=0.5)
        ax.plot([], [], ".", color="red", label="removed as dynamic (%d voxels)" % len(removed))
    ax.set_aspect("equal")
    ax.legend(fontsize=8, loc="upper right")
    ax.set_xlabel("east [m]")
    ax.set_ylabel("north [m]")
    ax.set_title("UMH map %s: max height of the static voxels, corrected trajectories, loops" % os.path.basename(vdir))
    fig.savefig(os.path.join(vdir, "top_view.png"), dpi=140, bbox_inches="tight")
    plt.close(fig)
    img2, ext2 = mapgen.raster(samples, 0.25, "reflectivity")
    fig, ax = plt.subplots(figsize=(14, 11))
    if np.isfinite(img2).any():
        ax.imshow(img2, origin="lower", extent=ext2, cmap="inferno", vmin=0, vmax=np.nanpercentile(img2, 99), interpolation="nearest")
    ax.set_aspect("equal")
    ax.set_title("mean reflectivity (static map)")
    fig.savefig(os.path.join(vdir, "top_view_reflectivity.png"), dpi=140, bbox_inches="tight")
    plt.close(fig)


def write_report_md(vdir, rep):
    L_ = []
    a = L_.append
    a("# UMH map %s\n" % rep["version"])
    a("Parent: %s. Wall time %.0f s.\n" % (rep.get("parent"), rep.get("wall_s", 0)))
    a("## Sessions\n")
    a("| session | keyframes | path m | GNSS priors | GNSS h median / p95 m (coarse) | GNSS h median / p95 m (final) | correction vs coarse median / max m |")
    a("|---|---|---|---|---|---|---|")
    for n, r in rep["sessions"].items():
        c, f = r["gnss_residual_coarse"].get("horizontal_m", {}), r["gnss_residual_final"].get("horizontal_m", {})
        a("| %s | %d | %s | %d | %s / %s | %s / %s | %s / %s |" % (n, r["keyframes"], r["path_m"], r["gnss_obs"], c.get("median"), c.get("p95"),
                                                                  f.get("median"), f.get("p95"), r["correction_vs_coarse_m"].get("median"),
                                                                  r["correction_vs_coarse_m"].get("max")))
    if rep.get("gnss_biases"):
        a("\n## GNSS biases (fix = antenna + bias, map frame; prior vertical from the DTM where available)\n")
        a("| session | group | fixes / priors | prior mean (sigma) m | estimate m | GNSS h residual median / p95 m, bias removed |")
        a("|---|---|---|---|---|---|")
        for b in rep["gnss_biases"]:
            g = rep["sessions"].get(b["session"], {}).get("gnss_residual_bias_removed", {}).get("horizontal_m", {})
            a("| %s | %s | %d / %d | %s (%s) | %s | %s / %s |" % (b["session"], b["group"], b["fixes"], b["priors"],
                                                              b["prior_mean_m"], b["prior_sigma_m"], b["estimate_m"],
                                                              g.get("median"), g.get("p95")))
    ta = rep.get("anchoring")
    if ta:
        a("\n## Absolute anchoring (T_etrs89_map, georef.yaml; the map frame is not moved)\n")
        a("%s: shift (%s, %s, %s) m, yaw %s deg, sigma %s; checks %s%s\n" % (
            "accepted" if ta.get("accepted") else "NOT accepted", ta.get("dx_m"), ta.get("dy_m"), ta.get("dz_m"),
            ta.get("yaw_deg"), ta.get("sigma"), json.dumps(to_plain({k: v for k, v in (ta.get("checks") or {}).items()
                                                                       if k not in ("components",)})),
            "" if ta.get("accepted") else "; reasons: %s" % ta.get("reasons")))
    if rep.get("annotations"):
        a("\n## Annotations re-projected onto this version\n")
        a("```\n%s\n```\n" % json.dumps(to_plain(rep["annotations"]), indent=1))
    lp = rep["loops"]
    a("\n## Loop closures\n")
    a("Candidates %d, verified %d (rejected by checks: %s), kept after optimisation %d (intra %d, inter %d; %s), dropped as outliers %d.\n" % (
        lp["candidates"], lp["verified_new"], lp["rejected_by_check"], lp["kept_after_optimisation"], lp["intra"], lp["inter"],
        lp["by_source"], lp["dropped_as_outliers"]))
    for kind in ("intra", "inter"):
        r = lp["residuals"][kind]
        a("- %s: n=%d, residual translation %s m, rotation %s deg" % (kind, r["n"], r["translation_m"], r["rotation_deg"]))
    if "overlap" in rep:
        a("\n## Overlap consistency (residual ICP correction between sessions at the map poses)\n")
        nre = max([d.get("stage1_reused_loops", 0) for d in rep["overlap"].values()] or [0])
        if nre:
            a("The 'GNSS-only graph' column is the stage-1 graph, which here already has %d re-used loops.\n" % nre)
        a("| pair | direction | pairs | with overlap | correction median / p95 m (final) | (GNSS-only graph) | rotation median deg (final) |")
        a("|---|---|---|---|---|---|---|")
        for pair, d in rep["overlap"].items():
            for dirn in ("same", "opposite", "crossing", "all"):
                f, c = d["final"][dirn], d["gnss_only_graph"][dirn]
                a("| %s | %s | %d | %d | %s / %s | %s / %s | %s |" % (pair, dirn, f["pairs"], f["pairs_with_overlap"],
                                                                     f["residual_correction_t_m"].get("median"), f["residual_correction_t_m"].get("p95"),
                                                                     c["residual_correction_t_m"].get("median"), c["residual_correction_t_m"].get("p95"),
                                                                     f["residual_correction_r_deg"].get("median")))
    a("\n## Map\n")
    a("```\n%s\n```\n" % json.dumps(to_plain(rep.get("map", {})), indent=1))
    a("## Acceptance\n")
    a("```\n%s\n```\n" % json.dumps(to_plain(rep.get("acceptance", {})), indent=1))
    with open(os.path.join(vdir, "report.md"), "w") as f:
        f.write("\n".join(L_) + "\n")
