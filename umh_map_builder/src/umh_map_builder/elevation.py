"""2.5D elevation core: points (any frame with z up) -> per-cell ground height, obstacles in the robot's body band,
overhangs, counts and ground attributes on a regular grid.

ROS-free and map-version-free: the same function runs on the voxels of a map version (offline products) or on a
rolling window of live scans (local layer). Arrays are (ny, nx), row j = y index (north), column i = x index (east),
cell (i, j) covers [x0 + i*res, x0 + (i+1)*res) x [y0 + j*res, y0 + (j+1)*res) (same layout as nav_msgs/OccupancyGrid).

Per cell (sorted points of the cell, lowest first):
1. ground candidate = lowest point, unless it lies more than `low_outlier_m` below the median of the neighbourhood's
   lowest points (reflections, multipath): then the lowest point above that level;
2. a candidate is NOT ground when it lies more than `nonground_tol_m + R tan(nonground_slope_deg)` above the lowest
   candidate within R = `nonground_radius_m` (canopy, car roofs, a wall top whose base is hidden);
3. accepted candidates are the observed ground; holes are filled from the neighbours up to `fill_max_m`
   (`ground_src` 1 observed, 2 filled, 0 unknown);
4. every point gets its height above the ground of its cell, h: ground band |h| <= `ground_band_m`; body band
   ground_band < h <= robot_height + overhead_margin (obstacles: the robot would hit them); above it, overhang
   (palm crowns, ceilings, door lintels: not an obstacle at ground level, but the lowest one is kept as clearance)."""
import numpy as np
from scipy import ndimage

ELEVATION_DEFAULTS = {
    "res_m": 0.2,
    "robot_height_m": 1.00,        # Husky + Ouster (os_sensor 0.957 m above the ground, housing top ~1.0 m)
    "overhead_margin_m": 0.25,     # points up to robot_height + margin above the ground are obstacles
    "ground_merge_m": 0.16,        # ground level = weighted mean of the points within this above the lowest one
    "ground_support_frac": 0.5,    # ground = lowest level with >= this fraction of the best level's support
    "ground_median": 3,            # median filter of the observed ground levels (cells; edge-preserving)
    "ground_band_m": 0.10,         # points within this of the ground level are ground surface
    "low_outlier_m": 0.30,         # a lowest point this far below the neighbourhood median is an outlier
    "median_window": 5,            # cells
    "nonground_radius_m": 2.0,
    "nonground_tol_m": 0.5,
    "nonground_slope_deg": 20.0,
    "fill_max_m": 1.0,             # ground interpolation range (cells without visible ground: walls, trunks)
    # ground tracing from hints (robot footprint)
    "trace_support_frac": 0.05,    # candidate levels of a cell: support >= this fraction of the cell's best
    "trace_tol_m": [0.30, 0.40, 0.50],  # max |level - neighbours' ground| with neighbours at 1, 2, 3 cells
    "trace_hint_tol_m": 0.12,      # a hinted cell takes the candidate level within this of the hint, else the hint
    "trace_max_attempts": 3,
    "trace_hint_calibrate_m": 0.15,  # measure the hint offset within +-this (0 = trust the hint as given)
}

GROUND_UNKNOWN, GROUND_OBSERVED, GROUND_FILLED, GROUND_HINT = 0, 1, 2, 3


def merged(params, defaults=ELEVATION_DEFAULTS):
    p = dict(defaults)
    p.update(params or {})
    return p


class GridSpec(object):
    """Regular grid: origin (x0, y0) = corner of cell (0, 0), resolution res, nx columns (x), ny rows (y)."""

    def __init__(self, x0, y0, res, nx, ny):
        self.x0, self.y0, self.res = float(x0), float(y0), float(res)
        self.nx, self.ny = int(nx), int(ny)

    def __repr__(self):
        return "GridSpec(x0=%.2f, y0=%.2f, res=%.3f, nx=%d, ny=%d)" % (self.x0, self.y0, self.res, self.nx, self.ny)

    def __eq__(self, o):
        return isinstance(o, GridSpec) and (self.x0, self.y0, self.res, self.nx, self.ny) == (o.x0, o.y0, o.res, o.nx, o.ny)

    @property
    def shape(self):
        return (self.ny, self.nx)

    @property
    def extent(self):
        """(xmin, xmax, ymin, ymax) for matplotlib imshow(origin='lower')."""
        return (self.x0, self.x0 + self.nx * self.res, self.y0, self.y0 + self.ny * self.res)

    @classmethod
    def covering(cls, lo, hi, res):
        """Smallest grid aligned to multiples of res that covers [lo, hi) (xy). Aligned grids share one lattice, so
        tiles and blocks of the same map can be cut and pasted cell for cell."""
        i0, j0 = int(np.floor(lo[0] / res + 1e-9)), int(np.floor(lo[1] / res + 1e-9))
        i1, j1 = int(np.ceil(hi[0] / res - 1e-9)), int(np.ceil(hi[1] / res - 1e-9))
        return cls(i0 * res, j0 * res, res, max(i1 - i0, 1), max(j1 - j0, 1))

    def index(self, xy):
        """Cell indices (i, j) of points (N, >=2) and the mask of those inside the grid."""
        xy = np.asarray(xy)
        i = np.floor((xy[:, 0] - self.x0) / self.res + 1e-9).astype(np.int64)
        j = np.floor((xy[:, 1] - self.y0) / self.res + 1e-9).astype(np.int64)
        inside = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)
        return i, j, inside

    def centers(self):
        """Cell centre coordinates X, Y (ny, nx)."""
        x = self.x0 + (np.arange(self.nx) + 0.5) * self.res
        y = self.y0 + (np.arange(self.ny) + 0.5) * self.res
        return np.meshgrid(x, y)

    def offset_of(self, other):
        """(di, dj) of this grid's cell (0, 0) in `other` (same lattice)."""
        return (int(round((self.x0 - other.x0) / self.res)), int(round((self.y0 - other.y0) / self.res)))

    def crop_from(self, other, arr, fill):
        """Cut this grid's window out of `arr` defined on `other` (same lattice); cells outside get `fill`."""
        di, dj = self.offset_of(other)
        out = np.full(self.shape + arr.shape[2:], fill, dtype=arr.dtype)
        si0, sj0 = max(di, 0), max(dj, 0)
        si1, sj1 = min(di + self.nx, other.nx), min(dj + self.ny, other.ny)
        if si1 > si0 and sj1 > sj0:
            out[sj0 - dj:sj1 - dj, si0 - di:si1 - di] = arr[sj0:sj1, si0:si1]
        return out

    def as_dict(self):
        return {"x0": self.x0, "y0": self.y0, "res": self.res, "nx": self.nx, "ny": self.ny}

    @classmethod
    def from_dict(cls, d):
        return cls(d["x0"], d["y0"], d["res"], d["nx"], d["ny"])


def disk(radius_cells):
    r = int(np.ceil(radius_cells))
    y, x = np.mgrid[-r:r + 1, -r:r + 1]
    return (x * x + y * y) <= radius_cells * radius_cells + 1e-9


def fill_nearest(a, valid=None):
    """Fill invalid cells with the value of the nearest valid cell (returns the filled array and the distance in
    cells)."""
    valid = np.isfinite(a) if valid is None else valid
    if valid.all() or not valid.any():
        return a.copy(), np.zeros(a.shape, np.float32)
    d, (jj, ii) = ndimage.distance_transform_edt(~valid, return_indices=True)
    return a[jj, ii], d.astype(np.float32)


def fill_smooth(a, max_iter):
    """Grow a NaN-holed field into its holes by 3x3 averaging of the known neighbours, one ring per iteration (at most
    max_iter rings). Returns (filled, ring index: 0 = known, k = filled in iteration k, -1 = still unknown)."""
    a = np.array(a, dtype=np.float64)
    known = np.isfinite(a)
    ring = np.where(known, 0, -1).astype(np.int16)
    for it in range(1, int(max_iter) + 1):
        miss = ~known
        if not miss.any():
            break
        v = np.where(known, a, 0.0)
        w = known.astype(np.float64)
        s = ndimage.uniform_filter(v, 3, mode="constant")
        c = ndimage.uniform_filter(w, 3, mode="constant")
        new = miss & (c > 1e-6)
        if not new.any():
            break
        a[new] = s[new] / c[new]
        known |= new
        ring[new] = it
    return a, ring


def _segments(lin_sorted):
    first = np.ones(len(lin_sorted), bool)
    first[1:] = lin_sorted[1:] != lin_sorted[:-1]
    return np.flatnonzero(first)


def _window_mean(vals, mask, size):
    s = ndimage.uniform_filter(np.where(mask, vals, 0.0), size, mode="constant")
    c = ndimage.uniform_filter(mask.astype(np.float64), size, mode="constant")
    return s, c


def _trace_ground(grid, c_lin, c_lvl, c_sup, hint, p):
    """Ground tracing (region growing) from hinted cells. c_lin / c_lvl / c_sup: candidate levels (sorted by cell),
    their cells and support. A hinted cell takes its best-supported candidate within trace_hint_tol_m of the hint,
    else the hint itself. Then, ring by ring, every unassigned cell next to assigned ones takes, among its candidate
    levels within trace_tol_m of the mean ground of its assigned neighbours (3x3, else 5x5, else 7x7), the best
    supported one (ghost layers a few cm off the true surface carry less support); a cell is retried at most
    trace_max_attempts times. Mirror images under polished floors, canopy, roofs and wall tops are not
    continuous with the ground and are never taken. Returns (ground (ncell,) NaN = not ground, from_hint (ncell,))."""
    shape = grid.shape
    ncell = shape[0] * shape[1]
    G = np.full(ncell, np.nan)
    has_c = np.zeros(ncell, bool)
    has_c[c_lin] = True
    # hinted cells
    hc = np.isfinite(hint)
    sel = hc[c_lin]
    shift = 0.0
    cal = float(p.get("trace_hint_calibrate_m", 0.0))
    if cal > 0 and sel.any():
        # the hint's offset (pose z - base height vs the mapped surface) is measured: per hinted cell the candidate
        # level best supported within +-cal of the hint, median of the differences
        sl, sv, ss = c_lin[sel], c_lvl[sel], c_sup[sel]
        d = sv - hint[sl]
        okc = np.abs(d) <= cal
        sl, d, ss = sl[okc], d[okc], ss[okc]
        o = np.lexsort((np.abs(d), -ss, sl))
        first = np.r_[True, sl[o][1:] != sl[o][:-1]] if len(sl) else np.zeros(0, bool)
        dd = d[o][first]
        if len(dd) >= 30:
            shift = float(np.median(dd))
            hint = hint + shift
    from_hint = hc.copy()
    if sel.any():
        sl, sv, ss = c_lin[sel], c_lvl[sel], c_sup[sel]
        d = np.abs(sv - hint[sl])
        okd = d <= p["trace_hint_tol_m"]
        sl, sv, ss, d = sl[okd], sv[okd], ss[okd], d[okd]
        o = np.lexsort((d, -ss, sl))
        first = np.r_[True, sl[o][1:] != sl[o][:-1]] if len(sl) else np.zeros(0, bool)
        best_c, best_v = sl[o][first], sv[o][first]
        G[best_c] = best_v
        from_hint[best_c] = False
    G[from_hint] = hint[from_hint]
    assigned = np.isfinite(G)
    attempts = np.zeros(ncell, np.uint8)
    tols = list(p["trace_tol_m"])
    sizes = [3, 5, 7][:len(tols)]
    # candidate index per cell for fast gathering
    c_start = np.searchsorted(c_lin, np.arange(ncell))
    c_end = np.searchsorted(c_lin, np.arange(ncell), side="right")
    while True:
        A = assigned.reshape(shape)
        Gv = np.where(assigned, G, 0.0).reshape(shape)
        ref = np.full(ncell, np.nan)
        tol = np.full(ncell, np.nan)
        for size, t in zip(sizes, tols):
            s_, c_ = _window_mean(Gv, A, size)
            s_, c_ = s_.ravel(), c_.ravel()
            new = ~np.isfinite(ref) & (c_ > 1e-9)
            ref[new] = s_[new] / c_[new]
            tol[new] = t
        front = ~assigned & has_c & np.isfinite(ref) & (attempts < int(p["trace_max_attempts"]))
        fc = np.flatnonzero(front)
        if len(fc) == 0:
            break
        attempts[fc] += 1
        # gather the candidates of the frontier cells
        n = c_end[fc] - c_start[fc]
        idx = np.repeat(c_start[fc] - np.r_[0, np.cumsum(n)[:-1]], n) + np.arange(n.sum())
        cell = np.repeat(fc, n)
        d = np.abs(c_lvl[idx] - ref[cell])
        inn = d <= tol[cell]
        cell, idx, d = cell[inn], idx[inn], d[inn]
        o = np.lexsort((d, -c_sup[idx], cell))
        first = np.r_[True, cell[o][1:] != cell[o][:-1]] if len(cell) else np.zeros(0, bool)
        bc, bv = cell[o][first], c_lvl[idx][o][first]
        ok = np.ones(len(bc), bool)
        if not ok.any():
            # nothing accepted this ring: the remaining frontier only retries; stop when attempts run out
            if not (attempts[fc] < int(p["trace_max_attempts"])).any():
                break
            continue
        G[bc[ok]] = bv[ok]
        assigned[bc[ok]] = True
    return G, from_hint, shift



def elevation_layers(xyz, grid, params=None, weight=None, support=None, attrs=None, obs=None, sessions=None,
                     ground_hint=None):
    """Elevation layers of points xyz (N, 3) on `grid`.

    weight: points represented by each input point (e.g. the map voxel 'count'), for weighted means and counts;
    support: evidence of each input point for the ground level search (default: weight; map voxels: observations);
    attrs: dict name -> (N,) values averaged (weighted) over the ground-band points of each cell (reflectivity...);
    obs: (N,) observation counts (map voxels: range-image hits) summed per cell (confidence);
    sessions: (N,) number of sessions that saw the point (max per cell);
    ground_hint: optional (ny, nx) ground heights known independently, NaN elsewhere: the cells under the robot's
    footprint (pose z - base height; offline the corrected trajectories, online the current pose). With hints the
    ground is traced outwards from them (see _trace_ground); without, the lowest well-supported level is used.
    Returns a dict of (ny, nx) arrays: ground_z, ground_src, ground_fill (rings), obstacle_h, overhang_h, top_h,
    n_points, n_ground, n_obstacle, n_overhang (weighted counts), obs, sessions, ground_spread, and attrs."""
    p = merged(params)
    res = grid.res
    ny, nx = grid.shape
    ncell = nx * ny
    xyz = np.asarray(xyz, dtype=np.float64)
    i, j, inside = grid.index(xyz)
    lin = (j * nx + i)[inside]
    z = xyz[inside, 2]
    w = np.ones(len(z)) if weight is None else np.asarray(weight, np.float64)[inside]
    order = np.lexsort((z, lin))
    lin, z, w = lin[order], z[order], w[order]
    out = {}
    nan = np.full(ncell, np.nan)
    if len(z) == 0:
        for k in ("ground_z", "obstacle_h", "overhang_h", "top_h", "ground_spread"):
            out[k] = np.full(grid.shape, np.nan, np.float32)
        for k in ("n_points", "n_ground", "n_obstacle", "nv_obstacle", "n_overhang", "obs"):
            out[k] = np.zeros(grid.shape, np.float32)
        out["ground_src"] = np.zeros(grid.shape, np.uint8)
        out["ground_fill"] = np.full(grid.shape, -1, np.int16)
        out["sessions"] = np.zeros(grid.shape, np.uint8)
        for k in (attrs or {}):
            out[k] = np.full(grid.shape, np.nan, np.float32)
        return out
    starts = _segments(lin)
    cells = lin[starts]
    pos = np.arange(len(z))
    seg = np.cumsum(np.r_[True, lin[1:] != lin[:-1]]) - 1        # segment (cell) index of every point
    sup = w if support is None else np.asarray(support, np.float64)[inside][order]
    win = p["ground_merge_m"]
    # 1. candidate levels. Support of point k = sum of `support` over the cell's points within [z_k, z_k + win];
    # a point is a candidate when its support is >= frac of the cell's best; its level is the weighted mean of the
    # points in [z_k, z_k + win] (a 0.2 m voxel grid splits a surface crossing a voxel boundary into two centroids
    # ~0.05-0.1 m apart). Map voxels below the true ground (keyframes with small attitude errors seen at long range)
    # are rarely re-observed and carry little support; mirror images under polished floors do carry support and are
    # resolved by tracing the ground from the robot's own footprint (ground_hint).
    zoff = z.min()
    kscale = (z.max() - zoff) + 2 * win + 1.0
    key = lin.astype(np.float64) * kscale + (z - zoff)
    end = np.searchsorted(key, key + win, side="right")
    cs = np.r_[0.0, np.cumsum(sup)]
    cw = np.r_[0.0, np.cumsum(w)]
    cwz = np.r_[0.0, np.cumsum(w * (z - zoff))]
    S = cs[end] - cs[pos]
    lvl = (cwz[end] - cwz[pos]) / np.maximum(cw[end] - cw[pos], 1e-12) + zoff
    Smax = np.maximum.reduceat(S, starts)
    big = len(z) + 1

    def lowest_level(okmask):
        first = np.minimum.reduceat(np.where(okmask, pos, big), starts)
        zc = nan.copy()
        has = first < big
        zc[cells[has]] = lvl[first[has]]
        return zc

    hint = None if ground_hint is None else np.asarray(ground_hint, np.float64).ravel()
    from_hint = np.zeros(ncell, bool)
    if hint is not None and np.isfinite(hint).any():
        cand = S >= p["trace_support_frac"] * Smax[seg]
        zc, from_hint, hint_shift = _trace_ground(grid, lin[cand], lvl[cand], S[cand], hint, p)
        out["hint_shift_m"] = np.float32(hint_shift)
        is_ground = np.isfinite(zc).reshape(grid.shape)
    else:
        # no hint: lowest well-supported level, low outliers against the neighbourhood median, non-ground test
        ok_sup = S >= p["ground_support_frac"] * Smax[seg]
        zc = lowest_level(ok_sup)
        zf, _ = fill_nearest(zc.reshape(grid.shape))
        med = ndimage.median_filter(zf, size=int(p["median_window"]), mode="nearest").ravel()
        low = zc < med - p["low_outlier_m"]
        if low.any():
            zc = np.where(low, lowest_level(ok_sup & (z >= (med - p["low_outlier_m"])[lin])), zc)
        zc2 = zc.reshape(grid.shape)
        R = p["nonground_radius_m"] / res
        env = ndimage.minimum_filter(np.where(np.isfinite(zc2), zc2, np.inf), footprint=disk(R), mode="constant",
                                     cval=np.inf)
        thr = env + p["nonground_tol_m"] + p["nonground_radius_m"] * np.tan(np.radians(p["nonground_slope_deg"]))
        is_ground = np.isfinite(zc2) & (zc2 <= thr)
        zc = np.where(is_ground.ravel(), zc, np.nan)
    zc = zc.reshape(grid.shape)
    if int(p["ground_median"]) > 1:      # edge-preserving smoothing of the observed levels
        zf, _ = fill_nearest(zc)
        zc = np.where(np.isfinite(zc), ndimage.median_filter(zf, size=int(p["ground_median"]), mode="nearest"), np.nan)
    fh = from_hint.reshape(grid.shape)
    g_obs = np.where(is_ground & ~fh, zc, np.nan)
    # 3. fill. Footprint cells without mapped ground (blind spot under the robot, polished floors) take the ground
    # filled from the observed neighbours when it agrees with the hint (no artificial steps from the few cm of
    # pose height noise), else the hint.
    G, ring = fill_smooth(g_obs, int(round(p["fill_max_m"] / res)))
    hz = zc.reshape(grid.shape)
    use_fill = fh & (ring > 0) & (ring <= 2) & (np.abs(G - hz) <= p["trace_hint_tol_m"])
    G = np.where(fh & ~use_fill, hz, G)
    src = np.where(is_ground & ~fh, GROUND_OBSERVED, np.where(ring > 0, GROUND_FILLED, GROUND_UNKNOWN)).astype(np.uint8)
    src[fh] = GROUND_HINT
    # 4. heights above ground
    g = G.ravel()[lin]
    h = z - g
    known = np.isfinite(h)
    band = p["ground_band_m"]
    top = p["robot_height_m"] + p["overhead_margin_m"]
    below = known & (h < -band)                 # rejected low outliers (and points below a filled ground)
    m_ground = known & ~below & (h <= band)
    m_obst = known & (h > band) & (h <= top)
    m_over = known & (h > top)

    def per_cell(vals, red, fill):
        o = np.full(ncell, fill, np.float64)
        o[cells] = red.reduceat(vals, starts)
        return o.reshape(grid.shape)

    hh = np.where(known, h, np.nan)
    out["ground_z"] = G.astype(np.float32)
    out["ground_src"] = src
    out["ground_fill"] = ring
    oh = per_cell(np.where(m_obst, hh, -np.inf), np.maximum, -np.inf)
    out["obstacle_h"] = np.where(np.isfinite(oh), oh, np.nan).astype(np.float32)
    ov = per_cell(np.where(m_over, hh, np.inf), np.minimum, np.inf)
    out["overhang_h"] = np.where(np.isfinite(ov), ov, np.nan).astype(np.float32)
    tp = per_cell(np.where(known, hh, -np.inf), np.maximum, -np.inf)
    out["top_h"] = np.where(np.isfinite(tp), tp, np.nan).astype(np.float32)
    # cells without a ground reference (beyond the fill range): vertical extent of the column as obstacle height
    ext = per_cell(z, np.maximum, -np.inf) - per_cell(z, np.minimum, np.inf)
    noref = ~np.isfinite(G) & np.isfinite(ext)
    out["obstacle_h"] = np.where(noref & (ext > band), np.minimum(ext, top), out["obstacle_h"]).astype(np.float32)
    out["n_points"] = per_cell(w, np.add, 0.0).astype(np.float32)
    out["n_ground"] = per_cell(w * m_ground, np.add, 0.0).astype(np.float32)
    out["n_obstacle"] = per_cell(w * m_obst, np.add, 0.0).astype(np.float32)
    out["nv_obstacle"] = per_cell(m_obst.astype(np.float64), np.add, 0.0).astype(np.float32)   # input points (voxels)
    out["n_overhang"] = per_cell(w * m_over, np.add, 0.0).astype(np.float32)
    gmax = per_cell(np.where(m_ground, hh, -np.inf), np.maximum, -np.inf)
    gmin = per_cell(np.where(m_ground, hh, np.inf), np.minimum, np.inf)
    out["ground_spread"] = np.where(np.isfinite(gmax) & np.isfinite(gmin), gmax - gmin, np.nan).astype(np.float32)
    if obs is not None:
        out["obs"] = per_cell(np.asarray(obs, np.float64)[inside][order], np.add, 0.0).astype(np.float32)
    if sessions is not None:
        out["sessions"] = per_cell(np.asarray(sessions, np.float64)[inside][order], np.maximum, 0.0).astype(np.uint8)
    wg = w * m_ground
    den = per_cell(wg, np.add, 0.0)
    for name, v in (attrs or {}).items():
        v = np.asarray(v, np.float64)[inside][order]
        okv = np.isfinite(v)
        num = per_cell(np.where(okv, v * wg, 0.0), np.add, 0.0)
        d2 = per_cell(np.where(okv, wg, 0.0), np.add, 0.0)
        with np.errstate(invalid="ignore", divide="ignore"):
            out[name] = np.where(d2 > 0, num / np.maximum(d2, 1e-12), np.nan).astype(np.float32)
    del den
    return out
