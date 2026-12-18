"""Navigation grid (products/navgrid/): per 0.2 m cell, how sure it is that the robot can drive with its centre there.

The ground the robot drove is safe (confidence 100). From there the confidence spreads over the traversable ground,
never through lethal or unknown cells:

  confidence = 100 x looks x (seen_level + (1 - seen_level) x near)

- `near` (0..1) falls with the distance to the driven ground, measured along the ground and many times longer across a
  change of reflectivity, texture or height: «the same ground, beside the track».
- `looks` (0..1) is the evidence that the ground of the cell is of the kind the robot drives on, as log-odds that add up:
  the LiDAR's (close-range reflectivity and texture where some pass saw it at 2.5-6 m; slope and reflectivity of the
  voxels elsewhere, which say little), being near, and what the orthophoto and OpenStreetMap say together (aerial.py).
  It does not depend on the distance: a path seen and never driven keeps seen_level however far it goes.
- The photo and OSM alone never make a cell `known` (the confidence without them has to reach known_min too).
- The weakest ground on the way caps what lies beyond it: a path behind a doubtful strip is as doubtful as the strip.

The confidence of a cell is that of the ground under the robot's body when its centre is there; 0 where the body does
not fit, and outside the perimeter. Arrays as in elevation.GridSpec (row 0 = south). Plain numpy / scipy, no ROS; knows
nothing about map versions apart from read / write of the product files.
"""
import os

import numpy as np
import yaml
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

from . import aerial as A
from . import traversability as T
from .elevation import GridSpec, disk, merged as _merged

FORMAT = "umh_navgrid/1"
KIND_NONE, KIND_DRIVEN, KIND_KNOWN, KIND_SEEN, KIND_DOUBTFUL = 0, 1, 2, 3, 4
KIND_NAMES = {KIND_NONE: "none", KIND_DRIVEN: "driven", KIND_KNOWN: "known", KIND_SEEN: "seen",
              KIND_DOUBTFUL: "doubtful"}
LAYERS = {
    "conf": "0 the robot does not use the cell (lethal, unknown, does not fit); 1..100 confidence that it can drive with "
            "its centre there; 100 = it drove it",
    "kind": "0 none, 1 driven (under the footprint of a pass; with conf 0 outside the perimeter), 2 known (beside the "
            "driven ground, the same ground), 3 seen (never driven, looks like the driven ground), 4 doubtful",
    "clear": "distance to the nearest non-traversable cell, dm (capped at 255)",
    "width": "free width around the cell: diameter of the largest free disc that contains it, dm (capped at 255)",
}

NAVGRID_DEFAULTS = {
    "enable": True,
    "known_min": 60,              # confidence from which a cell needs no permission (kinds driven and known)
    "use_min": 36,                # below it the robot never goes (kind doubtful): far from the driven ground, 2 chances
                                  #     in 3 of being a path
    # passes: a session that starts right where the previous one ended is the same drive (odometry restart)
    "restart_gap_s": 30.0,
    "restart_gap_m": 6.0,
    "track_halfwidth_m": 0.15,    # cells this close to the path of base_link: the centre was there, always usable
    "fit_margin_m": 0.05,         # the centre needs half the robot's width + this to the nearest non-traversable cell
    # evidence as log-odds (logistic regressions on ground the held-out sessions drove, and on lawns, beds and soil
    # marked on the orthophoto): base - sum of weight x ramp(term, low, high), the ramps averaged over evidence_m
    "evidence_m": 1.0,
    "close_min_obs": 3,           # close-range observations for the close model; cells with fewer use the voxel one
    "close": {"base": 2.3, "tex_mm": [1.5, 3.0, 3.5], "refl": [5.5, 10.0, 3.0], "rough_m": [0.004, 0.02, 2.0],
              "slope_deg": [1.0, 7.0, 0.5], "step_m": [0.02, 0.10, 3.0]},
    "voxel": {"base": 0.85, "refl": [4.5, 9.0, 1.4], "slope_deg": [1.0, 7.0, 0.8]},
    "near_weight": 3.5,           # log-odds of being right beside the driven ground, on the same ground
    "above_weight": [0.7, 1.0],   # weight of the photo / OSM table: with close-range evidence, without it
    # nearness to the driven ground
    "near_m": 5.0,                # it falls to 1/e in this distance along the same ground
    "change_cost": 20.0,          # a metre across a change counts as this many more
    "change_refl": [1.2, 2.5],    # change within half a metre: none below the first value (the 95 % of the driven
    "change_tex_mm": [0.5, 1.0],  #     ground), full from the second one (the median edge of a lawn or a bed)
    "change_step_m": [0.02, 0.05],
    "seen_level": 0.55,           # what is left of the confidence far from the driven ground: below known_min, so that
                                  #     no evidence makes ground nobody drove beside need no permission
    "surface_close_unpaved_max_cover": T.TRAV_DEFAULTS["surface_close_unpaved_max_cover"],     # (the products' value)
    "photo": True,                # use the orthophoto of <map_root>/cache/reference and the OSM cache, if they exist
    "osm": True,
    "aerial": {},                 # overrides of aerial.AERIAL_DEFAULTS
    # limits of the campus (<map_root>/cache/reference/perimeter.geojson): the robot stays inside, also where it drove
    "perimeter_limit": True,
    "perimeter_margin_m": 1.5,
}


def merged(params=None):
    return _merged(params, NAVGRID_DEFAULTS)


def ramp(a, lo, hi):
    """0 below lo, 1 above hi, linear in between (NaN -> 0)."""
    return np.clip(np.nan_to_num((np.asarray(a, np.float32) - lo) / (hi - lo)), 0.0, 1.0)


# ------------------------------------------------------------------------------------------------- passes
def passes(traj, gap_s=30.0, gap_m=6.0):
    """Trajectories {session: (N, 5) stamp, x, y, z, yaw} -> list of (names, (N, 5)) in time order; a session that
    starts within gap_s and gap_m of the end of the previous one continues its pass (the line between them was driven)."""
    out = []
    for nm, t in sorted(((n, t) for n, t in traj.items() if len(t)), key=lambda q: q[1][0, 0]):
        if out:
            end = out[-1][1][-1]
            if 0 <= t[0, 0] - end[0] <= gap_s and np.hypot(*(t[0, 1:3] - end[1:3])) <= gap_m:
                out[-1] = (out[-1][0] + [nm], np.vstack([out[-1][1], t]))
                continue
        out.append(([nm], t))
    return out


def driven_masks(traj, grid, length, width, p):
    """(footprint, track): cells under the robot's footprint in some pass, and cells its centre went over."""
    foot, track = np.zeros(grid.shape, bool), np.zeros(grid.shape, bool)
    for _, t in passes(traj, p["restart_gap_s"], p["restart_gap_m"]):
        P = T.densify_poses(t[:, 1], t[:, 2], t[:, 4], step=0.1, max_gap=max(3.0, p["restart_gap_m"]))
        foot |= T.sweep_footprint(P, grid, length, width)
        track |= T.sweep_footprint(P, grid, 2 * p["track_halfwidth_m"], 2 * p["track_halfwidth_m"])
    return foot | track, track


# ------------------------------------------------------------------------------------------------- geometry
def free_width(D, res, max_m=25.5):
    """Diameter (m) of the largest free disc that contains each cell; D: distance of each cell to the nearest blocked
    one (m). Exact up to a 1 m radius (where it decides if the robot passes), in steps above."""
    H = np.array(D, np.float32)
    small = np.where(D <= 1.0, D, 1.0).astype(np.float32)
    n = int(1.0 / res + 1e-6)
    for dj in range(-n, n + 1):
        for di in range(-n, n + 1):
            d = np.hypot(di, dj) * res
            if 0 < d < 1.0:
                a = np.s_[max(0, -dj):D.shape[0] - max(0, dj), max(0, -di):D.shape[1] - max(0, di)]
                b = np.s_[max(0, dj):D.shape[0] - max(0, -dj), max(0, di):D.shape[1] - max(0, -di)]
                c = small[b]
                np.maximum(H[a], np.where(c > d, c, 0), out=H[a])
    for r in (1.0, 1.2, 1.4, 1.7, 2.0, 2.5, 3.0, 4.0, 5.0, 6.5, 8.0, 10.0, 12.7):
        core = D >= r
        if r > max_m / 2 or not core.any():
            break
        H[(H < r) & (D > 0) & (ndimage.distance_transform_edt(~core) * res < r)] = r
    return np.minimum(2 * H, max_m)


def cell_graph(w, usable, res):
    """Sparse 8-neighbour graph of the usable cells (w: cost per metre) and the cell -> node index array."""
    ids = np.full(usable.shape, -1, np.int32)
    ids[usable] = np.arange(int(usable.sum()), dtype=np.int32)
    ny, nx = usable.shape
    r, c, v = [], [], []
    for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
        a = np.s_[0:ny - dy, max(0, -dx):nx - max(0, dx)]
        b = np.s_[dy:ny, max(0, dx):nx - max(0, -dx)]
        k = usable[a] & usable[b]
        r.append(ids[a][k])
        c.append(ids[b][k])
        v.append((np.hypot(dy, dx) * res * 0.5 * (w[a][k] + w[b][k])).astype(np.float32))
    n = int(usable.sum())
    return coo_matrix((np.concatenate(v), (np.concatenate(r), np.concatenate(c))), (n, n)).tocsr(), ids


def weakest_link(k, seeds):
    """Grey reconstruction: the highest value v such that the cell connects to a seed through cells with k >= v
    (8-neighbours; k: small integers, 0 = not usable)."""
    out = np.zeros(k.shape, k.dtype)
    for v in np.unique(k[k > 0]):
        lab, n = ndimage.label(k >= v, structure=np.ones((3, 3), bool))
        hit = np.zeros(n + 1, bool)
        hit[np.unique(lab[seeds])] = True
        hit[0] = False
        out[hit[lab]] = v
    return out


def connected(conf, min_conf):
    """Cells with conf >= min_conf in the piece (8-neighbours) that holds most of the driven cells: where the robot can
    get to."""
    lab, n = ndimage.label(conf >= max(int(min_conf), 1), structure=np.ones((3, 3), bool))
    if not n:
        return np.zeros(conf.shape, bool)
    count = np.bincount(lab[conf == 100], minlength=n + 1)
    count[0] = 0
    return lab == int(np.argmax(count)) if count.any() else np.zeros(conf.shape, bool)


# ------------------------------------------------------------------------------------------------- evidence
def _smooth(a, valid, res, size_m):
    return T.smooth_mean(a, valid, 2 * int(round(size_m / 2 / res)) + 1).astype(np.float32)


def indoors(L, p):
    """Cells where reflectivity and texture say nothing (traversability.no_surface_test)."""
    return T.no_surface_test(L["cover"], p) if "cover" in L else np.zeros(L["cls"].shape, bool)


def close_cells(L, p):
    """Cells with close-range evidence (2.5-6 m from some pass)."""
    if "refl_close" not in L:
        return np.zeros(L["cls"].shape, bool)
    return np.isfinite(L["refl_close"]) & np.isfinite(L["tex_close"]) & (L["n_close"] >= p["close_min_obs"])


def lidar_logit(L, ok, res, p):
    """Log-odds (float32) that the ground of each cell is of the kind the robot drives on, from the LiDAR alone."""
    has, inner = close_cells(L, p), indoors(L, p)
    out = np.zeros(ok.shape, np.float32)
    for model, cells in (("close", has), ("voxel", ~has)):
        if not (cells & ok).any():
            continue
        s = np.full(ok.shape, p[model]["base"], np.float32)
        for term, lo_hi_w in p[model].items():
            if term == "base":
                continue
            if term == "refl":
                a = L["refl_close"] if model == "close" else _smooth(
                    L["refl"], np.isfinite(L["refl"]) & (L["n_ground"] >= 1), res, p["evidence_m"])
            else:
                a = {"tex_mm": lambda: L["tex_close"] * 1000.0, "rough_m": lambda: L["rough_m"],
                     "slope_deg": lambda: L["slope_deg"], "step_m": lambda: L["step2_m"]}[term]()
            a = ramp(a, *lo_hi_w[:2])
            if term in ("refl", "tex_mm"):
                a[inner] = 0.0
            s -= lo_hi_w[2] * _smooth(a, ok & cells, res, p["evidence_m"])
        out[cells] = s[cells]
    return np.where(ok, np.nan_to_num(out), 0.0).astype(np.float32)


def change(L, p):
    """0..1 per cell: a change of reflectivity, texture or height within half a metre."""
    out = ramp(L["step_m"], *p["change_step_m"])
    has = close_cells(L, p) & ~indoors(L, p)
    if has.any():
        k = np.ones((3, 3), bool)
        for a, lim in ((L["refl_close"], p["change_refl"]), (L["tex_close"] * 1000.0, p["change_tex_mm"])):
            s = T.smooth_mean(a, has, 3).astype(np.float32)
            ok = np.isfinite(s)
            d = ndimage.maximum_filter(np.where(ok, s, -np.inf), footprint=k) - \
                ndimage.minimum_filter(np.where(ok, s, np.inf), footprint=k)
            out = np.maximum(out, ramp(np.where(ok, d, 0.0), *lim))
    return out


def inside_perimeter(grid, rings, margin_m):
    """Cells at least margin_m inside the polygons `rings` (list of (N, 2) map xy)."""
    from PIL import Image, ImageDraw
    im = Image.new("L", (grid.nx, grid.ny))
    for P in rings:
        ImageDraw.Draw(im).polygon([((x - grid.x0) / grid.res - 0.5, (y - grid.y0) / grid.res - 0.5) for x, y in P],
                                   fill=1)
    m = np.pad(np.asarray(im) > 0, 1)
    return (ndimage.distance_transform_edt(m) * grid.res >= margin_m)[1:-1, 1:-1] if m.any() else m[1:-1, 1:-1]


# ------------------------------------------------------------------------------------------------- build
def build(grid, L, traj, robot, params=None, photo=None, osm=None, perimeter=None, log=print):
    """All layers of the navigation grid. L: product layers (INPUTS); traj: {session: (N, 5) stamp, x, y, z, yaw};
    robot: length_m, width_m; photo: RGB uint8 (ny, nx, 3) on the grid (aerial.photo_on_grid), osm: aerial.osm_layer,
    perimeter: list of (N, 2) polygons in map xy; each one or None. Returns (layers dict, info dict)."""
    p = merged(params)
    ap = _merged(p["aerial"], A.AERIAL_DEFAULTS)
    res = grid.res
    seeds, track = driven_masks(traj, grid, robot["length_m"], robot["width_m"], p)
    ok = (L["cls"] == T.FREE) | (L["cls"] == T.COSTLY) | seeds
    D = (ndimage.distance_transform_edt(ok) * res).astype(np.float32)
    fits = (ok & (D >= 0.5 * robot["width_m"] + p["fit_margin_m"] - 1e-6)) | track
    driven = seeds & fits
    if perimeter and p["perimeter_limit"]:
        fits &= inside_perimeter(grid, perimeter, p["perimeter_margin_m"])
    G, ids = cell_graph(1.0 + p["change_cost"] * change(L, p), ok, res)
    near = np.zeros(grid.shape, np.float32)
    near[ok] = np.exp(-dijkstra(G, directed=False, indices=ids[seeds], min_only=True, limit=12 * p["near_m"]) / p["near_m"])
    del G, ids
    logit = lidar_logit(L, ok, res, p) + p["near_weight"] * near
    level = p["seen_level"] + (1.0 - p["seen_level"]) * near
    q = level / (1.0 + np.exp(-logit))
    info = {}
    if photo is not None or osm is not None:
        above, info["aerial"] = A.evidence(L, ok, seeds, close_cells(L, p), res, photo, osm, ap)
        logit += above * np.where(close_cells(L, p), *p["above_weight"]).astype(np.float32)
        both = level / (1.0 + np.exp(-logit))
        q = np.where(q < p["known_min"] / 100.0, np.minimum(both, (p["known_min"] - 1) / 100.0), both)
    q = np.where(seeds, 1.0, q).astype(np.float32)
    q = ndimage.minimum_filter(np.where(ok, q, 1.0), footprint=disk(0.5 * robot["width_m"] / res - 0.5) > 0)
    conf = np.where(fits, 2 * np.clip(50.0 * q, 1, 49).astype(np.uint8), 0).astype(np.uint8)      # in steps of 2
    conf[driven & fits] = 100
    conf = weakest_link(conf, driven & fits)
    kind = kinds(conf, p["known_min"], p["use_min"])
    kind[driven] = KIND_DRIVEN
    out = {"conf": conf, "kind": kind, "clear": np.clip(np.round(D * 10), 0, 255).astype(np.uint8),
           "width": np.clip(np.round(free_width(D, res) * 10), 0, 255).astype(np.uint8)}
    for k in (KIND_DRIVEN, KIND_KNOWN, KIND_SEEN, KIND_DOUBTFUL):
        info["%s_m2" % KIND_NAMES[k]] = round(float((kind == k).sum()) * res * res, 0)
    info["driven_outside_m2"] = round(float((driven & (conf == 0)).sum()) * res * res, 0)
    log("  navgrid: %s" % info)
    return out, info


def kinds(conf, known_min, use_min):
    k = np.full(conf.shape, KIND_NONE, np.uint8)
    k[conf > 0] = KIND_DOUBTFUL
    k[conf >= use_min] = KIND_SEEN
    k[conf >= known_min] = KIND_KNOWN
    k[conf == 100] = KIND_DRIVEN
    return k


# ------------------------------------------------------------------------------------------------- files
INPUTS = {"traversability": ["cls", "slope_deg", "rough_m", "step_m", "step2_m", "cover"],       # (cover, *_close: if the
          "elevation": ["refl", "n_ground", "refl_close", "tex_close", "n_close", "overhang_h"]}   #  products have them)


def write(out_dir, grid, layers, meta):
    """navgrid.npz + navgrid.yaml, each replaced atomically (the data first: the yaml names it complete)."""
    os.makedirs(out_dir, exist_ok=True)
    npz, yml = os.path.join(out_dir, "navgrid.npz"), os.path.join(out_dir, "navgrid.yaml")
    np.savez_compressed(npz + ".tmp.npz", x0=np.float64(grid.x0), y0=np.float64(grid.y0), res=np.float64(grid.res),
                        **{k: layers[k] for k in LAYERS})
    with open(yml + ".tmp", "w") as f:
        yaml.safe_dump(meta, f, default_flow_style=None, sort_keys=False, width=120)
    os.replace(npz + ".tmp.npz", npz)
    os.replace(yml + ".tmp", yml)


def read(out_dir):
    """(GridSpec, layers, meta) of a products/navgrid folder."""
    with open(os.path.join(out_dir, "navgrid.yaml")) as f:
        meta = yaml.safe_load(f)
    if meta.get("format") != FORMAT:
        raise ValueError("%s: format %r, expected %s" % (out_dir, meta.get("format"), FORMAT))
    with np.load(os.path.join(out_dir, "navgrid.npz")) as z:
        L = {k: z[k] for k in LAYERS}
        grid = GridSpec(float(z["x0"]), float(z["y0"]), float(z["res"]), L["conf"].shape[1], L["conf"].shape[0])
    return grid, L, meta
