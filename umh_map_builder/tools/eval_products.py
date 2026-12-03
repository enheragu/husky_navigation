#!/usr/bin/env python3
"""DEV: validation of the planner products of a map version (numbers + renders). Not used at runtime.

  eval_products.py --map-root <maps/umh> --version vNNNN --out <dir> [--products <dir>] [--compare vMMMM]
                   [--osm <overpass cache.json>] [--spot name:x0,x1,y0,y1 ...] [--route name:x,y:x,y ...]

Sections (eval.json + eval.md + PNGs in --out):
  driven     every cell under the robot footprint along the corrected trajectories must be traversable: blocked rate
             per session for the full footprint and the core (shrunk 0.1 m), reasons, clusters with locations + crops
  obstacles  tall structure (>= 0.5 m in the body band) blocked rate; trunks (body-band points under an overhang)
  spots      crops of the layers at named places
  compare    agreement with the products of another version (cells warped through the common sessions' keyframes:
             versions differ by a smooth GNSS reshaping of up to a few metres)
  daynight   day vs night ground reflectivity (night un-mixed from the day-only parent and the day+night version)
  surface    leave-one-session-out check of the paved-surface growth; OSM gardens / footways (if --osm)
  graph      trajectory coverage by driven edges, widths, junctions vs OSM, routes
"""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "map_session_logger", "src"))

import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from scipy import ndimage  # noqa: E402
from scipy.spatial import cKDTree  # noqa: E402

from umh_map_builder import pathgraph as PG  # noqa: E402
from umh_map_builder import products as PR  # noqa: E402
from umh_map_builder import routing as RT  # noqa: E402
from umh_map_builder import traversability as T  # noqa: E402
from umh_map_builder.geodesy import EnuFrame  # noqa: E402

REASONS = [(T.R_OBSTACLE, "obstacle"), (T.R_STEP, "step"), (T.R_SLOPE, "slope"), (T.R_ROUGH, "rough"),
           (T.R_NONPAVED, "nonpaved")]


def pct(a, q=(50, 95)):
    a = np.asarray(a, float)
    a = a[np.isfinite(a)]
    return [round(float(v), 3) for v in np.percentile(a, q)] if len(a) else None


class Products(object):
    def __init__(self, vdir, pdir):
        self.vdir, self.pdir = vdir, pdir
        sub = os.path.relpath(pdir, vdir)
        self.grid, self.T = PR.read_layers(vdir, "traversability", sub=sub)
        g2, self.E = PR.read_layers(vdir, "elevation", sub=sub)
        assert g2 == self.grid
        self.man, self.geo, _, _, self.traj = PR.load_inputs(vdir)
        self.enu = EnuFrame.from_dict(self.geo["enu_origin"])
        self.poses = {nm: PR.session_poses(t) for nm, t in self.traj.items()}
        with open(os.path.join(pdir, "manifest.yaml")) as f:
            self.pman = yaml.safe_load(f)
        rob = self.pman["params"]["products"]["robot"]
        self.full = {nm: T.sweep_footprint(P[:, :3], self.grid, rob["length_m"], rob["width_m"])
                     for nm, P in self.poses.items()}
        self.core = {nm: T.sweep_footprint(P[:, :3], self.grid, rob["length_m"], rob["width_m"], margin=0.1)
                     for nm, P in self.poses.items()}
        gp = os.path.join(pdir, "path_graph", "path_graph.yaml")
        self.graph = PG.load_yaml(gp) if os.path.exists(gp) else None

    def crop(self, a, lo, hi):
        g = self.grid
        i0, j0 = int((lo[0] - g.x0) / g.res), int((lo[1] - g.y0) / g.res)
        i1, j1 = int((hi[0] - g.x0) / g.res), int((hi[1] - g.y0) / g.res)
        i0, j0, i1, j1 = max(i0, 0), max(j0, 0), min(i1, g.nx), min(j1, g.ny)
        ext = (g.x0 + i0 * g.res, g.x0 + i1 * g.res, g.y0 + j0 * g.res, g.y0 + j1 * g.res)
        return a[j0:j1, i0:i1], ext


# ------------------------------------------------------------------------------------------------ driven
def eval_driven(P, out, n_crops=8):
    cls, rs = P.T["cls"], P.T["reasons"]
    res = {}
    names = list(P.full)
    allf = np.any(np.stack([P.full[n] for n in names]), 0)
    allc = np.any(np.stack([P.core[n] for n in names]), 0)
    for nm, (mf, mc) in list((n, (P.full[n], P.core[n])) for n in names) + [("all", (allf, allc))]:
        d = {}
        for fp, m in (("full", mf), ("core", mc)):
            c, r = cls[m], rs[m]
            blocked = (c == T.LETHAL) | (c == T.UNKNOWN)
            d[fp] = {"cells": int(m.sum()), "blocked_pct": round(100 * blocked.mean(), 2),
                     "unknown_pct": round(100 * (c == T.UNKNOWN).mean(), 2),
                     "costly_pct": round(100 * (c == T.COSTLY).mean(), 2),
                     "reasons_pct": {n_: round(100 * ((c == T.LETHAL) & ((r & b) > 0)).mean(), 2) for b, n_ in REASONS}}
        res[nm] = d
    # clusters of blocked core cells
    bad = allc & ((cls == T.LETHAL) | (cls == T.UNKNOWN))
    lab, n = ndimage.label(bad, np.ones((3, 3), bool))
    clusters = []
    if n:
        idx = ndimage.find_objects(lab)
        for k, sl in enumerate(idx):
            m = lab[sl] == k + 1
            jj, ii = np.nonzero(m)
            r = rs[sl][m]
            x = P.grid.x0 + (ii.mean() + sl[1].start + 0.5) * P.grid.res
            y = P.grid.y0 + (jj.mean() + sl[0].start + 0.5) * P.grid.res
            clusters.append({"x": round(float(x), 1), "y": round(float(y), 1), "cells": int(m.sum()),
                             "reasons": {n_: int(((r & b) > 0).sum()) for b, n_ in REASONS if ((r & b) > 0).any()},
                             "unknown": int((cls[sl][m] == T.UNKNOWN).sum())})
    clusters.sort(key=lambda c: -c["cells"])
    res["clusters"] = {"n": len(clusters), "sizes_cells": pct([c["cells"] for c in clusters], (50, 90, 100)),
                       "largest": clusters[:15]}
    for k, c in enumerate(clusters[:n_crops]):
        render_spot(P, os.path.join(out, "driven_blocked_%02d.png" % k), (c["x"] - 6, c["y"] - 6), (c["x"] + 6, c["y"] + 6),
                    "driven but blocked #%d: %d cells %s" % (k, c["cells"], c["reasons"]))
    return res


# ------------------------------------------------------------------------------------------------ obstacles
def eval_obstacles(P):
    E, cls, rs = P.E, P.T["cls"], P.T["reasons"]
    oh, nob, ov = E["obstacle_h"], E["n_obstacle"], E["overhang_h"]
    with np.errstate(invalid="ignore"):
        tall = np.isfinite(oh) & (oh >= 0.5) & (nob >= 3)
        trunk = tall & np.isfinite(ov)               # body-band structure with something above (trees, arcades)
        canopy_only = np.isfinite(ov) & ~(np.isfinite(oh) & (oh >= 0.15)) & np.isfinite(E["ground_z"]) & \
            (E["ground_src"] == 1)
    out = {}
    for nm, m in (("tall_structure_ge_0.5m", tall), ("tall_under_overhang", trunk)):
        out[nm] = {"cells": int(m.sum()), "lethal_pct": round(100 * (cls[m] == T.LETHAL).mean(), 2) if m.any() else None}
    # overhang handled: ground under canopy / roofs with nothing in the body band is not an obstacle
    out["overhang_only_cells"] = {"cells": int(canopy_only.sum()),
                                  "obstacle_flag_pct": round(100 * ((rs[canopy_only] & T.R_OBSTACLE) > 0).mean(), 2)
                                  if canopy_only.any() else None,
                                  "traversable_pct": round(100 * np.isin(cls[canopy_only], [T.FREE, T.COSTLY]).mean(), 2)
                                  if canopy_only.any() else None}
    return out


# ------------------------------------------------------------------------------------------------ surface
def osm_masks(P, osm):
    from matplotlib.path import Path
    X, Y = P.grid.centers()
    pts = np.c_[X.ravel(), Y.ravel()]
    garden = np.zeros(len(pts), bool)
    for xy in osm["garden"]:
        lo, hi = xy.min(0), xy.max(0)
        m = (pts[:, 0] >= lo[0]) & (pts[:, 0] <= hi[0]) & (pts[:, 1] >= lo[1]) & (pts[:, 1] <= hi[1])
        if m.any():
            garden[np.flatnonzero(m)[Path(xy).contains_points(pts[m])]] = True
    foot = np.zeros(P.grid.shape, bool)
    for xy in osm["foot"]:
        for a, b in zip(xy[:-1], xy[1:]):
            n = int(np.hypot(*(b - a)) / 0.1) + 1
            q = a + np.linspace(0, 1, n)[:, None] * (b - a)
            i, j, ins = P.grid.index(q)
            foot[j[ins], i[ins]] = True
    return garden.reshape(P.grid.shape), foot


def eval_surface(P, osm):
    """Leave-one-session-out: grow the paved surface from one session's driven cells and check the cells only the
    other sessions drove. The classification is re-run on the stored elevation layers (filled ground counted as
    known within one ring, as in the products)."""
    el = dict(P.E)
    el["ground_fill"] = np.where(el["ground_src"] == 2, 1, np.where(el["ground_src"] == 0, -1, 0)).astype(np.int16)
    res = {}
    names = list(P.full)
    allf = np.any(np.stack([P.full[n] for n in names]), 0)
    if len(names) > 1:
        for nm in names:
            others = np.any(np.stack([P.full[n] for n in names if n != nm]), 0) & ~P.full[nm]
            tr = T.classify(el, P.grid.res, driven=P.full[nm])
            sf = tr["surface"][others & (tr["surface"] != T.SURF_UNKNOWN)]
            dist = ndimage.distance_transform_edt(~P.full[nm]) * P.grid.res
            near = others & (dist <= 10) & (tr["surface"] != T.SURF_UNKNOWN)
            res["seeds_" + nm] = {"held_out_cells": int(len(sf)),
                                  "held_out_paved_pct": round(100 * np.mean(sf == T.SURF_PAVED), 1) if len(sf) else None,
                                  "held_out_within_10m_paved_pct": round(100 * np.mean(tr["surface"][near] == T.SURF_PAVED), 1)
                                  if near.any() else None,
                                  "held_out_unpaved_pct": round(100 * np.mean(sf == T.SURF_UNPAVED), 1) if len(sf) else None}
    if osm is not None:
        garden, foot = osm_masks(P, osm)
        sf = P.T["surface"]
        near = ndimage.distance_transform_edt(~allf) * P.grid.res < 15
        g_in = ndimage.binary_erosion(garden, iterations=8) & near & ~allf & (sf != T.SURF_UNKNOWN)
        f_b = ndimage.binary_dilation(foot, iterations=4) & ~ndimage.binary_dilation(garden, iterations=8) & near & \
            ~allf & (sf != T.SURF_UNKNOWN)
        res["osm_garden_interior_lt15m"] = {"cells": int(g_in.sum()), **{T.SURF_NAMES[k] + "_pct": round(100 * np.mean(sf[g_in] == k), 1) for k in (1, 2, 3)}}
        res["osm_footway_buffer_lt15m"] = {"cells": int(f_b.sum()), **{T.SURF_NAMES[k] + "_pct": round(100 * np.mean(sf[f_b] == k), 1) for k in (1, 2, 3)}}
        res["driven_cells_inside_osm_gardens_pct"] = round(100 * np.mean(garden[allf]), 1)
    return res


# ------------------------------------------------------------------------------------------------ renders
def render_spot(P, path, lo, hi, title, graph=True, osm=None):
    fig, axs = plt.subplots(1, 3, figsize=(21, 7.4))
    cls, ext = P.crop(P.T["cls"], lo, hi)
    rs, _ = P.crop(P.T["reasons"], lo, hi)
    sf, _ = P.crop(P.T["surface"], lo, hi)
    axs[0].imshow(PR.class_rgb(cls, rs, sf), origin="lower", extent=ext, interpolation="nearest")
    axs[0].set_title("class (white free, yellow costly, grey unknown,\ndark red obstacle, magenta step, purple slope/rough, green non-paved)", fontsize=8)
    G, _ = P.crop(P.E["ground_z"], lo, hi)
    oh, _ = P.crop(P.E["obstacle_h"], lo, hi)
    ov, _ = P.crop(P.E["overhang_h"], lo, hi)
    ok = np.isfinite(G)
    if ok.any():
        gy, gx = np.gradient(np.where(ok, G, np.nanmedian(G[ok])), P.grid.res)
        sh = np.clip(0.7 + 2.0 * (-gx - gy), 0, 1)
        vmin, vmax = np.nanpercentile(G[ok], [2, 98])
        rgb = plt.get_cmap("terrain")((np.clip(G, vmin, vmax) - vmin) / max(vmax - vmin, 0.05))[..., :3] * sh[..., None]
        rgb[~ok] = 1
        axs[1].imshow(rgb, origin="lower", extent=ext, interpolation="nearest")
        with np.errstate(invalid="ignore"):
            yy, xx = np.nonzero(np.isfinite(oh) & (oh >= 0.15))
        axs[1].scatter(ext[0] + (xx + 0.5) * P.grid.res, ext[2] + (yy + 0.5) * P.grid.res, c=oh[yy, xx], s=4,
                       cmap="autumn_r", vmin=0.15, vmax=1.25, marker="s")
        axs[1].set_title("ground %.2f..%.2f m (shaded) + obstacles in the body band\n(yellow 0.15 m .. red 1.25 m)" % (vmin, vmax), fontsize=8)
    im = axs[2].imshow(np.where(np.isfinite(ov), ov, np.nan), origin="lower", extent=ext, cmap="viridis", vmin=1.25,
                       vmax=8, interpolation="nearest")
    plt.colorbar(im, ax=axs[2], shrink=0.7)
    axs[2].set_title("overhang: lowest point above the body band (m above ground)\n(canopy, roofs, lintels: not obstacles)", fontsize=8)
    for ax in axs:
        for nm, Pp in P.poses.items():
            ax.plot(Pp[:, 0], Pp[:, 1], "-", lw=0.8, color="tab:blue")
        for nm, m in P.full.items():
            c, e2 = P.crop(m, lo, hi)
            if c.any():
                ax.contour(np.linspace(e2[0], e2[1], c.shape[1]), np.linspace(e2[2], e2[3], c.shape[0]),
                           c.astype(float), [0.5], colors="cyan", linewidths=0.6)
        if graph and P.graph is not None:
            PG.plot_graph(ax, P.graph, lw=1.0)
        if osm is not None:
            plot_osm(ax, osm)
        ax.set_xlim(lo[0], hi[0])
        ax.set_ylim(lo[1], hi[1])
        ax.set_aspect("equal")
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(path, dpi=75)
    plt.close(fig)


def load_osm(path, P):
    with open(path) as f:
        d = json.load(f)
    out = {"foot": [], "road": [], "garden": [], "building": []}
    for e in d["elements"]:
        t, g = e.get("tags", {}), e.get("geometry")
        if not g:
            continue
        xy = P.enu.to_enu(np.array([q["lat"] for q in g]), np.array([q["lon"] for q in g]),
                          np.full(len(g), P.enu.h0))[:, :2]
        if t.get("highway") in ("footway", "path", "pedestrian", "steps", "corridor"):
            out["foot"].append(xy)
        elif "highway" in t:
            out["road"].append(xy)
        elif t.get("leisure") in ("garden", "park") or t.get("landuse") in ("grass", "greenfield") or \
                t.get("natural") in ("sand", "scrub", "grassland"):
            out["garden"].append(xy)
        elif "building" in t:
            out["building"].append(xy)
    return out


def plot_osm(ax, osm, lw=0.9):
    for xy in osm["garden"]:
        ax.fill(xy[:, 0], xy[:, 1], color="lime", alpha=0.12, lw=0)
    for xy in osm["building"]:
        ax.plot(xy[:, 0], xy[:, 1], "-", color="gold", lw=lw * 0.7)
    for xy in osm["road"]:
        ax.plot(xy[:, 0], xy[:, 1], "--", color="cyan", lw=lw * 0.7)
    for xy in osm["foot"]:
        ax.plot(xy[:, 0], xy[:, 1], "--", color="red", lw=lw)


# ------------------------------------------------------------------------------------------------ compare versions
def warp_field(PB, PA):
    """Displacement d (B -> A) at the base_link keyframes of the sessions common to both versions."""
    xyB, dA, dz = [], [], []
    for nm in PB.traj:
        if nm in PA.traj and len(PA.traj[nm]) == len(PB.traj[nm]):
            b, a = PB.traj[nm], PA.traj[nm]
            xyB.append(b[:, 1:3])
            dA.append(a[:, 1:3] - b[:, 1:3])
            dz.append(a[:, 3] - b[:, 3])
    if not xyB:
        return None
    return np.concatenate(xyB), np.concatenate(dA), np.concatenate(dz)


def eval_compare(PB, PA, out, max_dist=15.0):
    w = warp_field(PB, PA)
    if w is None:
        return {"error": "no common session"}
    xyB, d, dz = w
    tree = cKDTree(xyB)
    X, Y = PB.grid.centers()
    q = np.c_[X.ravel(), Y.ravel()]
    dist, idx = tree.query(q, k=8, distance_upper_bound=max_dist + 20)
    near = dist[:, 0] <= max_dist
    wts = np.where(np.isfinite(dist), 1.0 / np.maximum(dist, 1.0) ** 2, 0.0)
    idx = np.minimum(idx, len(xyB) - 1)
    dd = np.sum(wts[..., None] * d[idx], 1) / np.maximum(wts.sum(1), 1e-12)[:, None]
    dzz = np.sum(wts * dz[idx], 1) / np.maximum(wts.sum(1), 1e-12)
    qa = q + dd
    i, j, inside = PA.grid.index(qa)
    ok = near & inside
    lin = np.flatnonzero(ok)
    cB = PB.T["cls"].ravel()[lin]
    cA = PA.T["cls"][j[ok], i[ok]]
    known = (cA != T.UNKNOWN) & (cB != T.UNKNOWN)
    conf = np.zeros((4, 4), int)
    np.add.at(conf, (cA, cB), 1)
    blkA = cA == T.LETHAL
    blkB = cB == T.LETHAL
    res = {"cells_compared": int(known.sum()), "max_dist_to_common_keyframes_m": max_dist,
           "warp_shift_m": pct(np.hypot(*d.T), (50, 95, 100)),
           "confusion_A_rows_B_cols": {"order": [T.CLASS_NAMES[k] for k in range(4)], "counts": conf.tolist()},
           "lethal_agreement_pct": round(100 * np.mean(blkA[known] == blkB[known]), 2),
           "change_rate_pct": round(100 * np.mean(blkA[known] != blkB[known]), 2),
           "lethal_A_free_B_pct": round(100 * np.mean(blkA[known] & ~blkB[known]), 2),
           "free_A_lethal_B_pct": round(100 * np.mean(~blkA[known] & blkB[known]), 2)}
    by = {}
    dk = dist[:, 0][lin]
    for lo_, hi_ in ((0, 3), (3, 8), (8, max_dist)):
        m = known & (dk >= lo_) & (dk < hi_)
        if m.any():
            by["%g-%g m" % (lo_, hi_)] = {"cells": int(m.sum()), "change_rate_pct": round(100 * np.mean(blkA[m] != blkB[m]), 2),
                                          "unknown_either_pct": round(100 * np.mean(((cA == T.UNKNOWN) | (cB == T.UNKNOWN))[(dk >= lo_) & (dk < hi_)]), 2)}
    res["by_distance_to_common_keyframes"] = by
    # ground height after the local vertical offset of the versions
    gB = PB.E["ground_z"].ravel()[lin]
    gA = PA.E["ground_z"][j[ok], i[ok]]
    oB = PB.E["ground_src"].ravel()[lin] == 1
    oA = PA.E["ground_src"][j[ok], i[ok]] == 1
    m = oA & oB & np.isfinite(gA) & np.isfinite(gB)
    res["ground_dz_m_after_offset"] = pct(np.abs(gA[m] - dzz[lin][m] - gB[m]), (50, 90, 99))
    sA = PA.T["surface"][j[ok], i[ok]]
    sB = PB.T["surface"].ravel()[lin]
    ks = (sA != 0) & (sB != 0)
    res["surface_agreement_pct"] = round(100 * np.mean(sA[ks] == sB[ks]), 2) if ks.any() else None
    # driven cells of the common session in both
    return res, (lin, j[ok], i[ok])


def eval_daynight(PB, PA, mapping, out):
    """PA: day-only version; PB: day + night. Ground reflectivity per 1 m block: day from A, night un-mixed."""
    lin, jA, iA = mapping
    nA = PA.E["n_ground"][jA, iA].astype(float)
    rA = PA.E["refl"][jA, iA].astype(float)
    nB = PB.E["n_ground"].ravel()[lin].astype(float)
    rB = PB.E["refl"].ravel()[lin].astype(float)
    ok = np.isfinite(rA) & np.isfinite(rB) & (nA > 0) & (nB > 0)
    jB, iB = np.unravel_index(lin, PB.grid.shape)
    blk = (jB // 5) * (PB.grid.nx // 5 + 1) + iB // 5
    # restrict to places both sessions drove near (within 8 m of both trajectories)
    names = list(PB.traj)
    night = [n for n in names if n not in PA.traj]
    day = [n for n in names if n in PA.traj]
    if not night or not day:
        return {"error": "need a day-only parent and a version that adds the night session"}
    near_both = np.ones(len(lin), bool)
    for grp in (day, night):
        m = np.zeros(PB.grid.shape, bool)
        for n in grp:
            ii, jj, ins = PB.grid.index(PB.poses[n][:, :2])
            m[jj[ins], ii[ins]] = True
        dist = ndimage.distance_transform_edt(~m) * PB.grid.res
        near_both &= dist.ravel()[lin] <= 8.0
    ok &= near_both
    u, inv = np.unique(blk[ok], return_inverse=True)
    NA = np.bincount(inv, nA[ok])
    SA = np.bincount(inv, nA[ok] * rA[ok])
    NB = np.bincount(inv, nB[ok])
    SB = np.bincount(inv, nB[ok] * rB[ok])
    Nn = NB - NA
    good = (NA >= 10) & (Nn >= 10) & (Nn >= 0.3 * NB)
    day_r = SA[good] / NA[good]
    night_r = (SB[good] - SA[good]) / Nn[good]
    okr = np.isfinite(night_r) & (night_r > 0)
    day_r, night_r = day_r[okr], night_r[okr]
    res = {"blocks_1m": int(len(day_r))}
    if len(day_r) > 10:
        res.update({"day_refl": pct(day_r, (25, 50, 75)), "night_refl": pct(night_r, (25, 50, 75)),
                    "pearson_r": round(float(np.corrcoef(day_r, night_r)[0, 1]), 3),
                    "median_ratio_night_day": round(float(np.median(night_r / np.maximum(day_r, 0.1))), 3),
                    "median_abs_diff": round(float(np.median(np.abs(night_r - day_r))), 2)})
        fig, ax = plt.subplots(figsize=(6, 6))
        ax.hist2d(day_r, night_r, bins=60, range=[[0, 25], [0, 25]], cmap="Blues", cmin=1)
        ax.plot([0, 25], [0, 25], "r--", lw=1)
        ax.set_xlabel("day ground reflectivity (v-parent, 1 m blocks)")
        ax.set_ylabel("night ground reflectivity (un-mixed)")
        ax.set_title("r = %.2f, median night/day = %.2f" % (res["pearson_r"], res["median_ratio_night_day"]))
        fig.tight_layout()
        fig.savefig(os.path.join(out, "daynight_reflectivity.png"), dpi=90)
        plt.close(fig)
    return res


# ------------------------------------------------------------------------------------------------ graph
def eval_graph(P, out, osm=None):
    G = P.graph
    if G is None:
        return {"error": "no graph"}
    E = G["edges"]
    segs = []
    for e in E:
        if e["driven"]:
            Q = e["points"][:, :2]
            for a, b in zip(Q[:-1], Q[1:]):
                n = max(1, int(np.hypot(*(b - a)) / 0.2))
                segs.append(a + np.linspace(0, 1, n + 1)[:, None] * (b - a))
    res = {"summary": PG.graph_summary(G)}
    if segs:
        tree = cKDTree(np.concatenate(segs))
        cov = {}
        for nm, Pp in P.poses.items():
            d, _ = tree.query(Pp[::5, :2])
            cov[nm] = {"traj_within_1m_pct": round(100 * np.mean(d <= 1.0), 1),
                       "traj_within_2m_pct": round(100 * np.mean(d <= 2.0), 1),
                       "traj_within_3m_pct": round(100 * np.mean(d <= 3.0), 1), "dist_m": pct(d, (50, 95, 99))}
        res["trajectory_coverage_by_driven_edges"] = cov
    w = np.array([e["width_p10_m"] for e in E if e["driven"]])
    wi = np.array([e["width_p10_m"] for e in E if not e["driven"]])
    res["width_p10_m_driven"] = pct(w, (5, 50, 95))
    res["width_p10_m_inferred"] = pct(wi, (5, 50, 95))
    res["driven_edges_narrower_than_robot_plus_0.24"] = int(np.sum(w < 0.91))
    res["edges_conflict_gt_5pct"] = [{"id": e["id"], "conflict_frac": e["conflict_frac"], "length_m": e["length_m"]}
                                     for e in E if e["conflict_frac"] > 0.05][:30]
    if osm is not None:
        # junctions vs OSM footway network: distance from each graph junction to the nearest OSM way vertex
        V = np.concatenate([xy for xy in osm["foot"] + osm["road"]]) if osm["foot"] else None
        J = np.array([[n["x"], n["y"]] for n in G["nodes"] if n["kind"] == "junction"])
        if V is not None and len(J):
            dense = []
            for xy in osm["foot"] + osm["road"]:
                for a, b in zip(xy[:-1], xy[1:]):
                    n = max(1, int(np.hypot(*(b - a)) / 0.5))
                    dense.append(a + np.linspace(0, 1, n + 1)[:, None] * (b - a))
            t2 = cKDTree(np.concatenate(dense))
            d, _ = t2.query(J)
            res["junction_to_osm_way_m"] = pct(d, (50, 90))
            d2, _ = t2.query(np.concatenate([e["points"][:, :2] for e in E if e["driven"]]))
            res["driven_centreline_to_osm_way_m"] = pct(d2, (50, 90))
        fig, ax = plt.subplots(figsize=(24, 14))
        cls = P.T["cls"]
        ax.imshow(PR.class_rgb(cls, P.T["reasons"], P.T["surface"]) * 0.35 + 0.65, origin="lower",
                  extent=P.grid.extent, interpolation="nearest")
        plot_osm(ax, osm)
        PG.plot_graph(ax, G, lw=1.8)
        ax.set_xlim(P.grid.extent[0], P.grid.extent[1])
        ax.set_ylim(P.grid.extent[2], P.grid.extent[3])
        ax.set_aspect("equal")
        ax.set_title("path graph (green driven, orange inferred; black junctions) over OSM (red dashed footways, cyan "
                     "dashed roads, green gardens, gold buildings)")
        fig.tight_layout()
        fig.savefig(os.path.join(out, "graph_vs_osm.png"), dpi=80)
        plt.close(fig)
    return res


def eval_routes(P, routes, out):
    rp = RT.RoutePlanner(P.graph)
    res = []
    for name, a, b in routes:
        try:
            r = rp.route(a, b)
        except ValueError as e:
            res.append({"name": name, "error": str(e)})
            continue
        res.append({"name": name, "from": list(a), "to": list(b), "length_m": round(r["length_m"], 1),
                    "driven_m": r["driven_length_m"], "inferred_m": r["inferred_length_m"],
                    "corridor_min_m": round(float(np.min(r["corridor_width_m"])), 2),
                    "corridor_median_m": round(float(np.median(r["corridor_width_m"])), 2),
                    "edges": len([s for s in r["segments"] if s["kind"] == "edge"])})
        lo = [min(r["x"].min(), a[0], b[0]) - 12, min(r["y"].min(), a[1], b[1]) - 12]
        hi = [max(r["x"].max(), a[0], b[0]) + 12, max(r["y"].max(), a[1], b[1]) + 12]
        fig, ax = plt.subplots(figsize=(14, max(4, 14 * (hi[1] - lo[1]) / max(hi[0] - lo[0], 1))))
        c, ext = P.crop(P.T["cls"], lo, hi)
        rs, _ = P.crop(P.T["reasons"], lo, hi)
        sf, _ = P.crop(P.T["surface"], lo, hi)
        ax.imshow(PR.class_rgb(c, rs, sf), origin="lower", extent=ext, interpolation="nearest")
        PG.plot_graph(ax, P.graph, lw=1.0)
        ax.plot(r["x"], r["y"], "-", color="tab:blue", lw=3, alpha=0.75)
        hw = r["corridor_width_m"] / 2
        nx, ny = -np.sin(r["yaw"]), np.cos(r["yaw"])
        for s_ in (1, -1):
            ax.plot(r["x"] + s_ * nx * hw, r["y"] + s_ * ny * hw, ":", color="tab:blue", lw=0.9)
        ax.plot(a[0], a[1], "o", color="lime", ms=11, mec="k")
        ax.plot(b[0], b[1], "*", color="red", ms=15, mec="k")
        ax.set_xlim(lo[0], hi[0])
        ax.set_ylim(lo[1], hi[1])
        ax.set_aspect("equal")
        ax.set_title("route %s: %.0f m (driven %.0f, inferred %.0f), corridor min %.2f m" % (
            name, r["length_m"], r["driven_length_m"], r["inferred_length_m"], np.min(r["corridor_width_m"])))
        fig.tight_layout()
        fig.savefig(os.path.join(out, "route_%s.png" % name), dpi=70)
        plt.close(fig)
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map-root", required=True)
    ap.add_argument("--version", required=True)
    ap.add_argument("--products", help="products folder (default <version>/products)")
    ap.add_argument("--compare", help="other version to compare with (its products folder must exist)")
    ap.add_argument("--compare-products")
    ap.add_argument("--out", required=True)
    ap.add_argument("--osm")
    ap.add_argument("--spot", action="append", default=[])
    ap.add_argument("--route", action="append", default=[])
    ap.add_argument("--skip", default="", help="comma list of sections to skip")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    skip = set(a.skip.split(","))
    vdir = os.path.join(a.map_root, a.version)
    P = Products(vdir, a.products or os.path.join(vdir, "products"))
    osm = load_osm(a.osm, P) if a.osm else None
    res = {"version": a.version, "products": P.pdir, "products_summary": P.pman.get("summary"),
           "timings_s": P.pman.get("timings_s"), "peak_rss_mb": P.pman.get("peak_rss_mb"),
           "sizes_bytes": P.pman.get("sizes_bytes")}
    if "driven" not in skip:
        res["driven"] = eval_driven(P, a.out)
        print("driven:", json.dumps({k: v for k, v in res["driven"].items() if k != "clusters"}), flush=True)
    if "obstacles" not in skip:
        res["obstacles"] = eval_obstacles(P)
        print("obstacles:", res["obstacles"], flush=True)
    spots = {}
    for s in a.spot:
        name, box = s.split(":")
        x0, x1, y0, y1 = [float(v) for v in box.split(",")]
        render_spot(P, os.path.join(a.out, "spot_%s.png" % name), (x0, y0), (x1, y1), "spot %s" % name, osm=None)
        c, _ = P.crop(P.T["cls"], (x0, y0), (x1, y1))
        r, _ = P.crop(P.T["reasons"], (x0, y0), (x1, y1))
        spots[name] = {"box": [x0, x1, y0, y1], "cells": {T.CLASS_NAMES[k]: int((c == k).sum()) for k in range(4)},
                       "lethal_by_reason": {n_: int(((r & b) > 0).sum()) for b, n_ in REASONS}}
    res["spots"] = spots
    if a.compare and "compare" not in skip:
        cdir = os.path.join(a.map_root, a.compare)
        PA = Products(cdir, a.compare_products or os.path.join(cdir, "products"))
        cmp_, mapping = eval_compare(P, PA, a.out)
        res["compare_%s" % a.compare] = cmp_
        print("compare:", cmp_, flush=True)
        if "daynight" not in skip:
            res["daynight"] = eval_daynight(P, PA, mapping, a.out)
            print("daynight:", res["daynight"], flush=True)
    if "surface" not in skip:
        res["surface"] = eval_surface(P, osm)
        print("surface:", res["surface"], flush=True)
    if "graph" not in skip:
        res["graph"] = eval_graph(P, a.out, osm)
        print("graph:", json.dumps(res["graph"])[:800], flush=True)
    routes = []
    for s in a.route:
        name, pa, pb = s.split(":")
        routes.append((name, [float(v) for v in pa.split(",")], [float(v) for v in pb.split(",")]))
    if routes and P.graph is not None:
        res["routes"] = eval_routes(P, routes, a.out)
        print("routes:", res["routes"], flush=True)
    with open(os.path.join(a.out, "eval.json"), "w") as f:
        json.dump(res, f, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    print("wrote %s" % os.path.join(a.out, "eval.json"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
