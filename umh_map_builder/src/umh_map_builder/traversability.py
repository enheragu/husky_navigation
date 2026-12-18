"""Traversability core: elevation layers (elevation.py) -> geometric layers (slope, step, roughness), surface class
from LiDAR reflectivity, per-cell class / reasons / cost, clearance; robot footprint sweeps.

ROS-free and map-version-free (works on any GridSpec: a map block offline or a rolling window online).

Cell classes: UNKNOWN (no ground evidence), FREE, COSTLY (traversable with a penalty), LETHAL.
Costs follow the map_server / costmap_2d static-layer convention used for the exported global costmap:
0..99 traversable cost, 100 lethal, 255 unknown (read with `mode: raw`, `trinary_costmap: false`)."""
import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

from .elevation import GROUND_HINT, GROUND_OBSERVED, merged

TRAV_DEFAULTS = {
    # geometry (Husky A200, conservative)
    "step_max_m": 0.08,           # height jump to a neighbouring cell (0.2-0.28 m baseline)
    "step2_max_m": 0.12,          # height jump within 0.4 m (a curb smeared over two cells by the voxels)
    "step_min_neighbours": 2,     # the jump must exist towards >= this many neighbours (one noisy cell is not a curb)
    "step2_min_neighbours": 3,    # same for the 0.4 m test (24 neighbours)
    # the close-range ground (layer z_close, products of maps whose sessions carry the surface stream) clears a step
    # where it covers the cell and most of its 5x5 window and has none there, the local slope removed: the 0.2 m voxels
    # layer the ground by +-5-8 cm, and a ramp near slope_max_deg rises > step2_max_m across the window's diagonal
    # (false steps on and beside driven paths). It never adds one: people are not removed from it.
    "step_close_enable": True,
    "step_close_min_obs": 3,
    "step_close_min_cover": 0.75,   # fraction of the 5x5 window with close-range ground
    "step_close_slope_window": 9,   # cells: local slope = median height difference between neighbours in this window
    "step_close_flat_m": 0.05,      # no step: both step tests on the close-range ground stay within these limits
    "step_close2_flat_m": 0.075,
    # the same close-range ground lowers the slope and roughness of a cell (never raises them) where it covers the cell
    # and step_close_min_cover of the plane-fit window: the plane fitted to it replaces the voxel one when flatter. A
    # voxel ground missing its well-observed level leaves a sparse ghost layer ~0.1 m low (distant ground, small
    # attitude errors), and that patchwork reads as slope / roughness beside driven paths. Where the cell also has
    # surface_close_min_obs observations, the surface layer uses the lowered roughness too (the close-range rule's
    # texture test still catches vegetation there).
    "slope_close_enable": True,
    "obstacle_min_m": 0.15,      # in-cell points this high above the ground (in the body band) are an obstacle
    "obstacle_min_weight": 2.0,   # ... with at least this weighted point count (map voxels: raw points)
    "obstacle_single_min_m": 0.25,  # a single input point (voxel) in the body band counts only from this height
    "slope_window": 5,            # plane fit window (cells), ~1 m at 0.2 m
    "slope_soft_deg": 8.0,        # cost grows from here...
    "slope_max_deg": 15.0,        # ...lethal above
    "rough_soft_m": 0.03,         # RMS residual of the ground cells to the local plane
    "rough_max_m": 0.08,
    "min_fit_cells": 6,
    "known_fill_rings": 1,        # filled ground counts as known only this many cells from observed ground
    "min_obs": 0.0,               # cells with fewer observations are low-confidence (cost)
    # surface (experimental): paved = grown from the driven cells, see surface_layer()
    "surface_enable": True,
    "res_m": 0.2,
    "surface_grow_m": 25.0,       # max growth distance from the driven cells
    "surface_refl_window": 5,     # cells: reflectivity smoothing window
    "surface_refl_abs_tol": 1.5,  # reflectivity units (Ouster 8-bit reflectivity as stored in the map tiles)
    "surface_refl_rel_tol": 0.25,
    "surface_ref_carry": True,    # the reference is carried from the seeds (no drift across blurred edges)
    "surface_rough_paved_m": 0.025,
    "surface_rough_unpaved_m": 0.04,
    "surface_clutter_max": 0.25,  # fraction of obstacle cells in the 1 m window
    "surface_clutter_unpaved": 0.4,
    "surface_min_ground": 1.0,
    "nonpaved_lethal": True,      # the robot never drives on grass / soil / gravel
    "uncertain_surface_lethal": False,  # True: only paved-connected ground is traversable
    # close-range surface rule (surface v2, offline study 2026-12-02): needs the layers refl_close / tex_close /
    # n_close (products of maps whose sessions carry the surface stream). Where a cell has >= min_obs close
    # observations: ring texture > tex_m or normalised reflectivity > refl_veg -> unpaved (absolute, before any
    # growth); <= refl_paved and smooth -> paved-eligible (growth without the voxel-mean contrast test); in between
    # (soil / bright paving) -> only the local rule (contrast of refl_close to the carried paved reference) connects
    # it. Cells without close data keep the voxel-mean rule.
    "surface_close_enable": True,
    "surface_close_min_obs": 8,
    "surface_close_tex_m": 0.003,
    "surface_close_refl_veg": 10.5,
    "surface_close_refl_paved": 8.5,
    "surface_close_min_cluster": 3,         # an unpaved cell needs >= this many unpaved cells in its 3x3 window
                                            # (itself included); isolated flags (paving joints, people) -> band
    "surface_close_absolute_only": False,   # live window: only the absolute unpaved tests (no growth)
    "surface_close_unpaved_max_cover": 1,   # the close-range UNPAVED decision applies on cells with cover class <=
                                    # this (0 exterior, 1 cubierto, 2 interior; classify(cover=...)): 1 = not inside
                                    # buildings, where floor joints / grates / mats / people beside the robot exceed the
                                    # texture test (validated outdoors only) and there is no lawn or soil: those cells
                                    # are decided by the base rule; paved-like close evidence still counts there.
                                    # 2 = everywhere (before 2026-12-03). Without a cover layer it applies everywhere.
    # cells a session drove over (robot body there = free space at that time): lethal for obstacle points only ->
    # semi-static (costly, the live layer decides). Needs classify(free_evidence=...)
    "driven_semistatic": True,
    "driven_semistatic_steps": False,   # ... also cells lethal only for steps (the wheels crossed them: thresholds,
                                        # map ground-layer artefacts on driven paths)
    "cost_semistatic": 50.0,
    # costs (0..99)
    "cost_slope": 40.0,
    "cost_rough": 30.0,
    "cost_surface_uncertain": 30.0,
    "cost_low_obs": 20.0,
    "cost_not_driven": 5.0,
}

UNKNOWN, FREE, COSTLY, LETHAL = 0, 1, 2, 3
CLASS_NAMES = {UNKNOWN: "unknown", FREE: "free", COSTLY: "costly", LETHAL: "lethal"}
# reason bits
R_OBSTACLE, R_STEP, R_SLOPE, R_ROUGH, R_NONPAVED, R_NO_GROUND = 1, 2, 4, 8, 16, 32
R_SOFT_SLOPE, R_SOFT_ROUGH, R_SURFACE_UNCERTAIN, R_LOW_OBS, R_DRIVEN = 64, 128, 256, 512, 1024
R_SEMISTATIC, R_SURF_CLOSE = 4096, 8192     # (2048 is the live layer's drop bit)
REASON_NAMES = {R_OBSTACLE: "obstacle", R_STEP: "step", R_SLOPE: "slope", R_ROUGH: "rough", R_NONPAVED: "nonpaved",
                R_NO_GROUND: "no_ground", R_SOFT_SLOPE: "soft_slope", R_SOFT_ROUGH: "soft_rough",
                R_SURFACE_UNCERTAIN: "surface_uncertain", R_LOW_OBS: "low_obs", R_DRIVEN: "driven",
                R_SEMISTATIC: "semistatic", R_SURF_CLOSE: "surface_close"}
LETHAL_REASONS = R_OBSTACLE | R_STEP | R_SLOPE | R_ROUGH | R_NONPAVED
R_GEOMETRIC = R_OBSTACLE | R_STEP | R_SLOPE | R_ROUGH      # lethal for its geometry (not for its surface)
# surface classes
SURF_UNKNOWN, SURF_PAVED, SURF_UNPAVED, SURF_UNCERTAIN = 0, 1, 2, 3
SURF_NAMES = {SURF_UNKNOWN: "unknown", SURF_PAVED: "paved", SURF_UNPAVED: "unpaved", SURF_UNCERTAIN: "uncertain"}
COST_LETHAL, COST_UNKNOWN = 100, 255


def known_ground(elev, p):
    src = elev["ground_src"]
    ring = elev["ground_fill"]
    return (src == GROUND_OBSERVED) | (src == GROUND_HINT) | ((ring > 0) & (ring <= int(p["known_fill_rings"])))


def plane_fit(G, valid, res, window, min_cells):
    """Least-squares plane z = a + b dx + c dy over a window x window neighbourhood of the valid cells.
    Returns slope (deg), RMS residual (m), number of cells (NaN where fewer than min_cells)."""
    r = window // 2
    dy, dx = np.mgrid[-r:r + 1, -r:r + 1].astype(np.float64)
    one = np.ones_like(dx)
    w = valid.astype(np.float64)
    z = np.where(valid, G, 0.0).astype(np.float64)
    # heights relative to a global reference (float64 sums stay well conditioned for any terrain)
    ref = float(np.median(G[valid])) if valid.any() else 0.0
    z = np.where(valid, z - ref, 0.0)

    def corr(a, k):
        return ndimage.correlate(a, k, mode="constant", cval=0.0)
    S0 = corr(w, one)
    Sx, Sy = corr(w, dx), corr(w, dy)
    Sxx, Syy, Sxy = corr(w, dx * dx), corr(w, dy * dy), corr(w, dx * dy)
    Sz, Sxz, Syz, Szz = corr(w * z, one), corr(w * z, dx), corr(w * z, dy), corr(w * z * z, one)
    ok = S0 >= min_cells
    A = np.stack([np.stack([S0, Sx, Sy], -1), np.stack([Sx, Sxx, Sxy], -1), np.stack([Sy, Sxy, Syy], -1)], -2)[ok]
    bvec = np.stack([Sz, Sxz, Syz], -1)[ok]
    det = np.linalg.det(A)
    good = np.abs(det) > 1e-6
    sol = np.zeros_like(bvec)
    if good.any():
        sol[good] = np.linalg.solve(A[good], bvec[good][..., None])[..., 0]
    slope = np.full(G.shape, np.nan)
    rms = np.full(G.shape, np.nan)
    sl = np.degrees(np.arctan(np.hypot(sol[:, 1], sol[:, 2]) / res))
    rss = np.maximum(Szz[ok] - np.sum(sol * bvec, axis=1), 0.0)
    sl[~good] = np.nan
    idx = np.flatnonzero(ok.ravel())
    slope.ravel()[idx] = sl
    rms.ravel()[idx] = np.where(good, np.sqrt(rss / np.maximum(S0[ok], 1)), np.nan)
    return slope.astype(np.float32), rms.astype(np.float32), S0.astype(np.float32)


def step_layers(G, valid, min_neighbours=1, min_neighbours2=1):
    """Height jumps to the neighbours: step1 = k-th largest |dz| to the 8 neighbours (k = min_neighbours), step2 =
    k2-th largest |dz| within the 5x5 window (0.4 m; k2 = min_neighbours2), drop = largest downward dz within 5x5
    (all NaN-aware). k > 1 makes a single noisy or pitted cell not block its whole neighbourhood, while a curb (a
    straight edge has 3 cells across in the 3x3 window and 5-10 in the 5x5 one) still counts."""
    ny, nx = G.shape
    Gp = np.pad(np.where(valid, G, np.nan).astype(np.float32), 2, constant_values=np.nan)
    k1 = max(1, int(min_neighbours))
    k2 = max(1, int(min_neighbours2))
    ninf = np.float32(-np.inf)
    top1 = [np.full(G.shape, ninf, np.float32) for _ in range(k1)]   # running k largest, descending
    top2 = [np.full(G.shape, ninf, np.float32) for _ in range(k2)]
    drop = np.full(G.shape, ninf, np.float32)
    c = Gp[2:2 + ny, 2:2 + nx]

    def push(top, d):
        for i in range(len(top)):
            hi = np.maximum(top[i], d)
            d = np.minimum(top[i], d)
            top[i] = hi

    with np.errstate(invalid="ignore"):
        for dj in range(-2, 3):
            for di in range(-2, 3):
                if di == 0 and dj == 0:
                    continue
                n = Gp[2 + dj:2 + dj + ny, 2 + di:2 + di + nx]
                d = np.abs(n - c)
                d = np.where(np.isfinite(d), d, ninf)
                if max(abs(di), abs(dj)) == 1:
                    push(top1, d)
                push(top2, d)
                dd = c - n
                drop = np.where(np.isfinite(dd), np.maximum(drop, dd), drop)
    s1, d2max = top1[-1], top2[-1]
    out = []
    for a in (s1, d2max, drop):
        out.append(np.where(np.isfinite(a) & valid, a, np.nan).astype(np.float32))
    return out


def close_flat(elev, p, cells):
    """Which of `cells` (bool (ny, nx)) the close-range ground shows without a step: the cell and at least
    step_close_min_cover of its 5x5 window have >= step_close_min_obs close-range observations with a height, and both
    step tests (as step_layers) stay below their limits once the local slope is removed. The slope is the median height
    difference between consecutive cells over step_close_slope_window: every cell of a ramp has it, while a curb is one
    row of differences and leaves the median alone."""
    out = np.zeros(cells.shape, bool)
    ok = np.isfinite(elev["z_close"]) & (elev["n_close"] >= p["step_close_min_obs"])
    near = ndimage.uniform_filter(ok.astype(np.float32), 5, mode="constant")
    r, c = np.nonzero(cells & ok & (near >= p["step_close_min_cover"] - 1e-3))
    if len(r) == 0:
        return out
    Z = np.where(ok, elev["z_close"], np.nan).astype(np.float32)
    h = int(p["step_close_slope_window"]) // 2
    slope = []
    for axis in (1, 0):
        g = np.full(Z.shape, np.nan, np.float32)
        g[tuple(slice(None, -1) if a == axis else slice(None) for a in (0, 1))] = np.diff(Z, axis=axis)
        g = np.pad(g, h, constant_values=np.nan)
        W = np.stack([g[r + dj, c + di] for dj in range(2 * h + 1) for di in range(2 * h + 1)])
        slope.append(np.nan_to_num(_nanmedian0(W)))
    lim = p["res_m"] * np.tan(np.radians(p["slope_max_deg"]))      # steeper ground is the slope test's
    f = np.minimum(1.0, lim / np.maximum(np.hypot(*slope), 1e-9))
    P = np.pad(Z, 2, constant_values=np.nan)
    d1, d2 = [], []
    for dj in range(-2, 3):
        for di in range(-2, 3):
            if di or dj:
                d = np.abs(P[r + 2 + dj, c + 2 + di] - Z[r, c] - f * (slope[0] * di + slope[1] * dj))
                d = np.where(np.isfinite(d), d, 0.0)
                d2.append(d)
                if max(abs(di), abs(dj)) == 1:
                    d1.append(d)
    s1 = np.sort(np.stack(d1), axis=0)[-int(p["step_min_neighbours"])]
    s2 = np.sort(np.stack(d2), axis=0)[-int(p["step2_min_neighbours"])]
    out[r, c] = (s1 <= p["step_close_flat_m"]) & (s2 <= p["step_close2_flat_m"])
    return out


def close_plane(elev, p, slope, rough):
    """Slope and roughness lowered by the close-range ground (slope_close_enable): where a cell has
    >= step_close_min_obs close-range observations with a height, and so has >= step_close_min_cover of its plane-fit
    window, the plane fitted to z_close (same window and minimum cells as the voxel fit) replaces the voxel one's slope
    / roughness when smaller. Never raises them, nor gives a value where the voxel fit has none.
    Returns (slope, rough, rough for the surface layer: lowered only on cells with >= surface_close_min_obs)."""
    if not p.get("slope_close_enable") or "z_close" not in elev:
        return slope, rough, rough
    w = int(p["slope_window"])
    ok = np.isfinite(elev["z_close"]) & (elev["n_close"] >= p["step_close_min_obs"])
    cover = ndimage.uniform_filter(ok.astype(np.float32), w, mode="constant") >= p["step_close_min_cover"] - 1e-3
    sc, rc, _ = plane_fit(elev["z_close"], ok, p["res_m"], w, int(p["min_fit_cells"]))
    use = ok & cover
    with np.errstate(invalid="ignore"):
        ls = use & np.isfinite(slope) & (sc < slope)
        lr = use & np.isfinite(rough) & (rc < rough)
    slope = np.where(ls, sc, slope)
    rough2 = np.where(lr, rc, rough)
    rough_s = np.where(lr & (elev["n_close"] >= p["surface_close_min_obs"]), rc, rough)
    return slope, rough2, rough_s


def _nanmedian0(a):
    """Median along axis 0 ignoring NaN (NaN where a column has no value; np.nanmedian without its warning)."""
    a = np.sort(a, axis=0)                     # NaN last
    n = np.isfinite(a).sum(0)
    k = np.arange(a.shape[1])
    m = 0.5 * (a[np.maximum(n - 1, 0) // 2, k] + a[np.minimum(n // 2, a.shape[0] - 1), k])
    return np.where(n > 0, m, np.nan)


def smooth_mean(a, valid, size):
    """Mean of a over the valid cells of a size x size window (NaN where the window has none)."""
    w = valid.astype(np.float64)
    num = ndimage.uniform_filter(np.where(valid, a, 0.0).astype(np.float64), size, mode="constant")
    den = ndimage.uniform_filter(w, size, mode="constant")
    with np.errstate(invalid="ignore", divide="ignore"):
        return np.where(den > 1e-9, num / np.maximum(den, 1e-12), np.nan)


def no_surface_test(cover, p):
    """Cells inside buildings (cover class above surface_close_unpaved_max_cover), where close-range reflectivity and
    texture do not tell ground that is not for driving: joints, grates, mats and people exceed the limits and there is
    no lawn or soil."""
    return np.asarray(cover) > int(p.get("surface_close_unpaved_max_cover", 2))


def close_rule(elev, p, cover=None):
    """Close-range absolute tests (surface v2). Returns (has, unpaved, paved_ok, band) bool masks or None when the
    rule is disabled / the layers are missing. cover (optional uint8, covered.py classes): cells whose class is above
    surface_close_unpaved_max_cover are never close-range unpaved; those the tests would make unpaved count as without
    close data (the base rule decides them)."""
    if not p.get("surface_close_enable") or "refl_close" not in elev:
        return None
    n = elev.get("n_close")
    rc = elev["refl_close"].astype(np.float64)
    tc = elev.get("tex_close")
    tc = np.full(rc.shape, np.nan) if tc is None else tc.astype(np.float64)
    with np.errstate(invalid="ignore"):
        has = np.isfinite(rc) & ((n >= p["surface_close_min_obs"]) if n is not None else True)
        rough = has & np.isfinite(tc) & (tc > p["surface_close_tex_m"])
        veg = has & (rc > p["surface_close_refl_veg"])
        unpaved = rough | veg
        k = int(p.get("surface_close_min_cluster", 1))
        if k > 1:
            cnt = ndimage.correlate(unpaved.astype(np.int16), np.ones((3, 3), np.int16), mode="constant")
            unpaved = unpaved & (cnt >= k)
        if cover is not None:
            indoor = unpaved & no_surface_test(cover, p)
            has &= ~indoor
            unpaved &= ~indoor
        paved_ok = has & ~(rough | veg) & (rc <= p["surface_close_refl_paved"])
        band = has & ~unpaved & ~paved_ok
    return has, unpaved, paved_ok, band


def surface_layer(elev, rough, geo_lethal, seeds, p, cover=None):
    """Ground-cover layer. The absolute reflectivity of the map voxels does not separate paved paths from gardens on
    this campus (some paths are brighter than the planting beds around them, some darker, and the voxel means mix
    ranges / incidence angles), so the base rule is *local*: paved = ground connected to the cells the robot drove on
    (seeds; online: the robot's own footprint) through cells that are geometrically free, smooth (1 m roughness <=
    surface_rough_paved_m), uncluttered (<= surface_clutter_max of the 1 m window are obstacles: plants) and whose
    smoothed reflectivity stays within max(surface_refl_abs_tol, surface_refl_rel_tol * ref) of the paved neighbours
    it grows from (material edges stop it), at most surface_grow_m from the seeds. Unpaved = known ground that is
    rough or cluttered (vegetation); uncertain = the rest of the known ground.
    With surface_close_enable and the close-range layers (close_rule), cells with close data are decided first by
    the absolute tests: unpaved ones are never grown into, paved-eligible ones join the growth without the contrast
    test, the soil / bright-paving band joins only if its refl_close is within the tolerance of the paved close
    reference carried from the seeds. With a cover layer, cells inside buildings (cover class above
    surface_close_unpaved_max_cover) are never close-range unpaved: those cells are left to the base rule.
    Returns (class uint8, refl_contrast float32 = |refl_s - paved reference| / reference where evaluated, decided
    bool: cells whose class came from the close-range tests)."""
    shape = elev["ground_z"].shape
    cls = np.full(shape, SURF_UNKNOWN, np.uint8)
    contrast = np.full(shape, np.nan, np.float32)
    decided = np.zeros(shape, bool)
    kg = known_ground(elev, p) & np.isfinite(elev["ground_z"])
    if not p["surface_enable"]:
        return cls, contrast, decided
    cr = close_rule(elev, p, cover)
    if cr is not None and p.get("surface_close_absolute_only"):
        has, cunp, cpaved, cband = cr
        cls[kg] = SURF_UNCERTAIN
        cls[kg & cpaved] = SURF_PAVED
        cls[kg & cunp] = SURF_UNPAVED
        return cls, contrast, kg & (cunp | cpaved)
    refl = elev.get("refl")
    has_r = np.zeros(shape, bool) if refl is None else (np.isfinite(refl) & (elev["n_ground"] >= p["surface_min_ground"]))
    rs = smooth_mean(refl, has_r, int(p["surface_refl_window"])) if refl is not None else np.full(shape, np.nan)
    obst = (elev["obstacle_h"] >= p["obstacle_min_m"]) & (elev["n_obstacle"] >= p["obstacle_min_weight"])
    clutter = ndimage.uniform_filter(np.nan_to_num(obst).astype(np.float64), 5, mode="constant")
    with np.errstate(invalid="ignore"):
        smooth_ok = ~(rough > p["surface_rough_paved_m"])
        unpaved = kg & ((rough > p["surface_rough_unpaved_m"]) | (clutter > p["surface_clutter_unpaved"]))
    geo_ok = kg & ~geo_lethal & smooth_ok & (clutter <= p["surface_clutter_max"])
    if cr is None:
        has = cunp = cpaved = cband = np.zeros(shape, bool)
        rc = None
    else:
        has, cunp, cpaved, cband = cr
        rc = elev["refl_close"].astype(np.float64)
    eligible = geo_ok & ((~has & np.isfinite(rs)) | cpaved | cband)
    paved = np.zeros(shape, bool)
    if seeds is not None and np.any(seeds):
        paved = np.asarray(seeds, bool) & kg
        ref = np.where(paved & np.isfinite(rs), rs, np.nan)
        refc = np.where(paved & has & ~cunp, rc, np.nan) if rc is not None else None
        tried = np.zeros(shape, np.uint8)
        for _ in range(int(round(p["surface_grow_m"] / max(p["res_m"], 1e-6)))):
            front = ndimage.binary_dilation(paved, np.ones((3, 3), bool)) & ~paved & eligible & (tried < 2)
            if not front.any():
                break
            rmean = smooth_mean(ref, np.isfinite(ref), 3)
            tried[front] += 1
            with np.errstate(invalid="ignore", divide="ignore"):
                tol = np.maximum(p["surface_refl_abs_tol"], p["surface_refl_rel_tol"] * rmean)
                c = np.abs(rs - rmean)
                ok = front & ~has & np.isfinite(rmean) & (c <= tol)
                contrast[front] = (c / np.maximum(rmean, 1e-3))[front]
                if rc is not None:
                    ok |= front & cpaved
                    rcm = smooth_mean(refc, np.isfinite(refc), 3)
                    tolc = np.maximum(p["surface_refl_abs_tol"], p["surface_refl_rel_tol"] * rcm)
                    ok |= front & cband & np.isfinite(rcm) & (np.abs(rc - rcm) <= tolc)
            if not ok.any():
                continue
            paved |= ok
            ref = np.where(ok, np.where(np.isfinite(rmean), rmean, rs) if p["surface_ref_carry"] else rs, ref)
            if refc is not None:
                newc = ok & has
                refc = np.where(newc, np.where(np.isfinite(rcm), rcm, rc) if p["surface_ref_carry"] else rc, refc)
    seeds_b = np.zeros(shape, bool) if seeds is None else np.asarray(seeds, bool)
    cls[kg] = SURF_UNCERTAIN
    cls[unpaved & ~paved] = SURF_UNPAVED
    cls[kg & cunp & ~seeds_b] = SURF_UNPAVED
    cls[paved] = SURF_PAVED
    decided = kg & ((cunp & ~seeds_b) | (cpaved & paved))
    return cls, contrast, decided


def classify(elev, res, params=None, driven=None, free_evidence=None, cover=None):
    """All traversability layers of one grid. elev: dict from elevation.elevation_layers; driven: optional bool/int
    (ny, nx) cells covered by the robot footprint (recorded as a reason bit, a cost bonus and the surface seeds);
    free_evidence: optional bool (ny, nx) cells the robot body occupied in some session: with driven_semistatic, a
    cell there that is lethal only for obstacle points becomes semi-static (costly, reason R_SEMISTATIC) instead;
    cover: optional uint8 (ny, nx) covered.py classes (0 exterior, 1 cubierto, 2 interior): limits the close-range
    unpaved decision to cover <= surface_close_unpaved_max_cover.
    Returns a dict: slope_deg, rough_m, step_m, step2_m, drop_m, surface, surface_contrast,
    reasons (uint16), cls (uint8), cost (uint8: 0..99, 100 lethal, 255 unknown)."""
    p = merged(params, TRAV_DEFAULTS)
    p["res_m"] = res
    G = elev["ground_z"]
    kg = known_ground(elev, p) & np.isfinite(G)
    obs_g = (elev["ground_src"] == GROUND_OBSERVED) & np.isfinite(G)
    slope, rough, _ = plane_fit(G, obs_g, res, int(p["slope_window"]), int(p["min_fit_cells"]))
    slope, rough, rough_surf = close_plane(elev, p, slope, rough)
    s1, s2, drop = step_layers(G, kg, int(p["step_min_neighbours"]), int(p["step2_min_neighbours"]))
    reasons = np.zeros(G.shape, np.uint16)
    oh = elev["obstacle_h"]
    n_ob = elev["n_obstacle"]
    with np.errstate(invalid="ignore"):
        obst = np.isfinite(oh) & (oh >= p["obstacle_min_m"]) & (n_ob >= p["obstacle_min_weight"])
        if "nv_obstacle" in elev:
            # one lone voxel just above the ground band is mostly the +-5-8 cm layering of the mapped ground (0.2 m
            # voxels); low objects need two voxels or more height (curbs are caught by the step test anyway)
            obst &= (elev["nv_obstacle"] >= 2) | (oh >= p["obstacle_single_min_m"])
        # columns without any ground reference but with vertical extent are obstacles too
        obst |= ~np.isfinite(G) & np.isfinite(oh) & (oh >= p["obstacle_min_m"])
        reasons[obst] |= R_OBSTACLE
        step = (s1 > p["step_max_m"]) | (s2 > p["step2_max_m"])
        if p["step_close_enable"] and "z_close" in elev:
            step &= ~close_flat(elev, p, step)
        reasons[step] |= R_STEP
        reasons[slope > p["slope_max_deg"]] |= R_SLOPE
        reasons[(slope > p["slope_soft_deg"]) & (slope <= p["slope_max_deg"])] |= R_SOFT_SLOPE
        reasons[rough > p["rough_max_m"]] |= R_ROUGH
        reasons[(rough > p["rough_soft_m"]) & (rough <= p["rough_max_m"])] |= R_SOFT_ROUGH
    geo_lethal = (reasons & (R_OBSTACLE | R_STEP | R_SLOPE | R_ROUGH)) > 0
    seeds = None if driven is None else (np.asarray(driven) > 0)
    surf, contrast, decided = surface_layer(elev, rough_surf, geo_lethal, seeds, p, cover)
    reasons[decided] |= R_SURF_CLOSE
    with np.errstate(invalid="ignore"):
        if p["nonpaved_lethal"]:
            reasons[surf == SURF_UNPAVED] |= R_NONPAVED
            if p["uncertain_surface_lethal"]:
                reasons[surf == SURF_UNCERTAIN] |= R_NONPAVED
        reasons[(surf == SURF_UNCERTAIN) | (surf == SURF_UNKNOWN)] |= R_SURFACE_UNCERTAIN
        if p["min_obs"] > 0 and "obs" in elev:
            reasons[elev["obs"] < p["min_obs"]] |= R_LOW_OBS
    reasons[~kg] |= R_NO_GROUND
    if driven is not None:
        reasons[np.asarray(driven) > 0] |= R_DRIVEN
    if p["driven_semistatic"] and free_evidence is not None:
        fe = np.asarray(free_evidence, bool)
        lr = reasons & LETHAL_REASONS
        semi = fe & (lr == R_OBSTACLE)
        if p["driven_semistatic_steps"]:
            semi |= fe & ((lr & ~np.uint16(R_OBSTACLE | R_STEP)) == 0) & (lr > 0)
        reasons[semi] = (reasons[semi] & ~np.uint16(R_OBSTACLE | R_STEP)) | R_SEMISTATIC
    cls = np.full(G.shape, UNKNOWN, np.uint8)
    lethal = (reasons & LETHAL_REASONS) > 0
    soft = (reasons & (R_SOFT_SLOPE | R_SOFT_ROUGH | R_SURFACE_UNCERTAIN | R_LOW_OBS | R_SEMISTATIC)) > 0
    cls[kg & ~lethal & ~soft] = FREE
    cls[kg & ~lethal & soft] = COSTLY
    cls[lethal] = LETHAL
    # cost
    cost = np.zeros(G.shape, np.float64)
    with np.errstate(invalid="ignore"):
        sl = np.nan_to_num((slope - p["slope_soft_deg"]) / max(p["slope_max_deg"] - p["slope_soft_deg"], 1e-6))
        cost += p["cost_slope"] * np.clip(sl, 0, 1)
        ro = np.nan_to_num((rough - p["rough_soft_m"]) / max(p["rough_max_m"] - p["rough_soft_m"], 1e-6))
        cost += p["cost_rough"] * np.clip(ro, 0, 1)
    cost += np.where(reasons & R_SURFACE_UNCERTAIN, p["cost_surface_uncertain"], 0.0)
    cost += np.where(reasons & R_LOW_OBS, p["cost_low_obs"], 0.0)
    cost += np.where(reasons & R_SEMISTATIC, p["cost_semistatic"], 0.0)
    if driven is not None:
        cost += np.where(np.asarray(driven) > 0, 0.0, p["cost_not_driven"])
    cost = np.clip(np.round(cost), 0, 99).astype(np.uint8)
    cost[cls == LETHAL] = COST_LETHAL
    cost[cls == UNKNOWN] = COST_UNKNOWN
    return {"slope_deg": slope, "rough_m": rough, "step_m": s1, "step2_m": s2, "drop_m": drop, "surface": surf,
            "surface_contrast": contrast, "reasons": reasons, "cls": cls, "cost": cost}


def clearance(blocked, res, max_m=10.0):
    """Distance (m) from every cell to the nearest blocked cell (0 on blocked cells), capped at max_m."""
    if not blocked.any():
        return np.full(blocked.shape, max_m, np.float32)
    d = ndimage.distance_transform_edt(~blocked) * res
    return np.minimum(d, max_m).astype(np.float32)


# ------------------------------------------------------------------------------------------- footprint sweeps
def densify_poses(x, y, yaw, step=0.1, max_gap=3.0, z=None):
    """Interpolate a pose sequence (x, y, yaw[, z]) at `step` metres (and <= 5 deg) between consecutive poses closer
    than max_gap (larger gaps are not bridged). Returns (N, 3) x, y, yaw, or (N, 4) with z."""
    cols = [np.asarray(x, float), np.asarray(y, float), np.asarray(yaw, float)]
    if z is not None:
        cols.append(np.asarray(z, float))
    A = np.stack(cols, 1)
    out = []
    for k in range(len(A) - 1):
        d = np.hypot(A[k + 1, 0] - A[k, 0], A[k + 1, 1] - A[k, 1])
        dyaw = (A[k + 1, 2] - A[k, 2] + np.pi) % (2 * np.pi) - np.pi
        if d > max_gap:
            out.append(A[k:k + 1])
            continue
        n = max(1, int(np.ceil(max(d / step, abs(dyaw) / np.radians(5.0)))))
        a = (np.arange(n) / n)[:, None]
        delta = A[k + 1] - A[k]
        delta[2] = dyaw
        out.append(A[k] + a * delta)
    if len(A):
        out.append(A[-1:])
    return np.concatenate(out) if out else np.zeros((0, A.shape[1]))


def sweep_footprint(poses, grid, length, width, margin=0.0, values=None):
    """Cells whose centre lies inside the robot rectangle (length x width, centred on the pose, shrunk by margin if
    margin > 0, grown if < 0) at any of the poses (N, 3: x, y, yaw). Returns a bool (ny, nx) array, or with
    values (N,) also the per-cell mean of the values of the poses that cover it (NaN elsewhere)."""
    out = np.zeros(grid.shape, bool)
    vs = np.zeros(grid.shape) if values is not None else None
    vc = np.zeros(grid.shape) if values is not None else None
    hl, hw = length / 2.0 - margin, width / 2.0 - margin
    if len(poses) == 0 or hl <= 0 or hw <= 0:
        return out if values is None else (out, np.full(grid.shape, np.nan))
    R = np.hypot(hl, hw)
    r = int(np.ceil(R / grid.res)) + 1
    oj, oi = np.mgrid[-r:r + 1, -r:r + 1]
    oi, oj = oi.ravel(), oj.ravel()
    ci = np.floor((poses[:, 0] - grid.x0) / grid.res).astype(np.int64)
    cj = np.floor((poses[:, 1] - grid.y0) / grid.res).astype(np.int64)
    for s in range(0, len(poses), 4096):
        P = poses[s:s + 4096]
        I = ci[s:s + 4096, None] + oi[None]
        J = cj[s:s + 4096, None] + oj[None]
        cx = grid.x0 + (I + 0.5) * grid.res - P[:, 0:1]
        cy = grid.y0 + (J + 0.5) * grid.res - P[:, 1:2]
        c, sn = np.cos(P[:, 2:3]), np.sin(P[:, 2:3])
        u = c * cx + sn * cy
        v = -sn * cx + c * cy
        inside = (np.abs(u) <= hl) & (np.abs(v) <= hw) & (I >= 0) & (I < grid.nx) & (J >= 0) & (J < grid.ny)
        out[J[inside], I[inside]] = True
        if values is not None:
            V = np.broadcast_to(np.asarray(values[s:s + 4096], float)[:, None], I.shape)
            np.add.at(vs, (J[inside], I[inside]), V[inside])
            np.add.at(vc, (J[inside], I[inside]), 1.0)
    if values is None:
        return out
    with np.errstate(invalid="ignore", divide="ignore"):
        return out, np.where(vc > 0, vs / np.maximum(vc, 1), np.nan)


def swept_hits(P, grid, mask, halfwidth):
    """Cells of mask under the robot body moving along the polyline P (K, >=2): centre within halfwidth of it. Returns
    (cells (N, 2) row / col, their distance to the polyline)."""
    P = np.asarray(P, float)[:, :2]
    seg = np.hypot(*np.diff(P, axis=0).T)
    n = np.maximum(1, np.ceil(seg / (grid.res / 2)).astype(int))
    S = np.concatenate([P[k] + (np.arange(n[k])[:, None] / n[k]) * (P[k + 1] - P[k]) for k in range(len(P) - 1)]
                       + [P[-1:]])
    r = int(np.ceil(halfwidth / grid.res)) + 1
    i, j, _ = grid.index(S)
    oi, oj = np.mgrid[-r:r + 1, -r:r + 1]
    I, J = (i[:, None] + oi.ravel()[None]).ravel(), (j[:, None] + oj.ravel()[None]).ravel()
    ok = (I >= 0) & (I < grid.nx) & (J >= 0) & (J < grid.ny)
    cells = np.unique(np.c_[J[ok], I[ok]], axis=0)
    cells = cells[mask[cells[:, 0], cells[:, 1]]]
    d, _ = cKDTree(S).query(np.c_[grid.x0 + (cells[:, 1] + 0.5) * grid.res, grid.y0 + (cells[:, 0] + 0.5) * grid.res])
    return cells[d <= halfwidth], d[d <= halfwidth]
