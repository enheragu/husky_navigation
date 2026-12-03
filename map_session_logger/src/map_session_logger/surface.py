"""Close-range ground surface observations of organised Ouster scans (pure numpy, no ROS): range-normalised
reflectivity and ring texture per 0.2 m ground cell, the ground-cover cues of the map's surface layer.

Why (offline study on the campus sessions): seen from 2.5-6 m, lawns are bright once the Ouster
reflectivity is normalised by range (its value has a near-range artefact, x2.6 at 3 m vs 5 m), and planted beds /
worked soil are rough along one beam's ring (second difference of z over three consecutive columns: one beam, one scan,
no pose error enters). Driven paving: normalised reflectivity p99 8.05, ring texture p99 2.4 mm.

One implementation, three users:
  - `scan_cells`: one scan -> per-cell observation (map_session_logger recorder, nav_bringup live layer);
  - `SurfaceAccumulator`: observations of many scans -> per-cell medians, emitted once the robot has left the cell
    (the session stream `surface.bin`) or read in place (live window);
  - `RangeCurve`: g(r), log(refl + 1) = cell + g(r), refitted per session by the map builder on its driven cells.
"""
import math

import numpy as np

SURFACE_DEFAULTS = {
    "enable": False,             # recorder: write the close-range surface stream (surface.bin / surface.csv)
    "every_n_scans": 3,          # process every n-th scan (10 Hz sensor: 3.3 Hz); 0 = keyframe scans only
    "min_motion_m": 0.1,         # ... and only after this motion / turn since the last processed scan
    "min_turn_deg": 2.0,
    "r_min_m": 2.5,              # close-range band (every cell next to the path is seen in it)
    "r_max_m": 6.0,
    "cell_m": 0.2,               # = the map products' grid
    "min_below_sensor_m": 0.4,   # ground candidates lie at least this far below the sensor (levelled frame)
    "ground_band_m": 0.15,       # per scan and cell: points within this of the cell's lowest point
    "tex_max_dr_m": 0.10,        # range continuity of the three ring neighbours of the texture
    "emit_after_m": 4.0,         # a cell is emitted once the robot travelled this far since it last saw it
    "footprint_halfwidth_m": 0.25,  # cells this close to the base_link path keep their raw observations (g refit)
    "max_cal_obs": 24,           # raw observations kept per footprint cell
    # default range curve g(r) (log units, reference 5.25 m): range-only fit (RangeCurve.fit) on the driven cells of
    # the 2026-11-30 OS1-128 day + night runs (day and night within 0.06 of each other)
    "g_r_m": [2.75, 3.25, 3.75, 4.25, 4.75, 5.25, 5.75],
    "g_log": [1.058, 1.008, 0.877, 0.656, 0.334, 0.0, -0.232],
}

_KB = 24
_KOFF = 1 << (_KB - 1)


def merged(params=None):
    p = dict(SURFACE_DEFAULTS)
    p.update(params or {})
    return p


def _groups(key):
    """Sort-based grouping: (order, unique keys, start of each group in the sorted order, group index per element)."""
    o = np.argsort(key, kind="stable")
    ks = key[o]
    starts = np.r_[0, np.flatnonzero(ks[1:] != ks[:-1]) + 1] if len(ks) else np.zeros(0, np.int64)
    inv = np.empty(len(key), np.int64)
    inv[o] = np.repeat(np.arange(len(starts)), np.diff(np.r_[starts, len(ks)]))
    return o, ks[starts], starts, inv


def pack_cells(i, j):
    """2D cell indices -> int64 keys (|i|, |j| < 2^23)."""
    return ((np.asarray(i, np.int64) + _KOFF) << _KB) | (np.asarray(j, np.int64) + _KOFF)


def unpack_cells(k):
    k = np.asarray(k, np.int64)
    return (k >> _KB) - _KOFF, (k & ((1 << _KB) - 1)) - _KOFF


class RangeCurve(object):
    """g(r): additive range term of log(reflectivity + 1), linear between the bin centres, clamped outside.
    normalised reflectivity = exp(log(refl + 1) - g(r)) - 1 (reference: the range where g = 0, 5.25 m by default)."""

    def __init__(self, r_m, g_log):
        self.r = np.asarray(r_m, np.float64)
        self.g = np.asarray(g_log, np.float64)

    @classmethod
    def default(cls, p=None):
        p = merged(p)
        return cls(p["g_r_m"], p["g_log"])

    def __call__(self, r):
        return np.interp(np.asarray(r, np.float64), self.r, self.g)

    def normalise_log(self, r, log_refl):
        """log(refl + 1) - g(r)."""
        return np.asarray(log_refl, np.float64) - self(r)

    def as_dict(self):
        return {"r_m": [round(float(v), 3) for v in self.r], "g_log": [round(float(v), 4) for v in self.g]}

    @classmethod
    def fit(cls, r, log_refl, cell, r_centres=None, min_obs=50, iters=10, ref_r=5.25):
        """Additive fit log(refl + 1) = a_cell + g(r) by alternating means (cells: observations of one physical
        cell; the driven cells of a session). Bins of 0.5 m around r_centres; bins with < min_obs observations are
        interpolated. Returns (RangeCurve referenced to g(ref_r) = 0, info dict) or (None, info) without data."""
        rc = np.asarray(r_centres if r_centres is not None else SURFACE_DEFAULTS["g_r_m"], np.float64)
        r, y, cell = np.asarray(r, np.float64), np.asarray(log_refl, np.float64), np.asarray(cell)
        ok = np.isfinite(r) & np.isfinite(y)
        r, y, cell = r[ok], y[ok], cell[ok]
        half = np.r_[np.diff(rc) / 2, np.diff(rc)[-1:] / 2] if len(rc) > 1 else np.array([0.25])
        edges = np.r_[rc[0] - half[0], rc + half]
        rb = np.clip(np.searchsorted(edges, r, side="right") - 1, 0, len(rc) - 1)
        inb = (r >= edges[0]) & (r <= edges[-1])
        r, y, cell, rb = r[inb], y[inb], cell[inb], rb[inb]
        info = {"n_obs": int(len(r)), "n_cells": int(len(np.unique(cell))) if len(cell) else 0}
        if len(r) < min_obs * 2 or info["n_cells"] < 20:
            return None, info
        _, ci = np.unique(cell, return_inverse=True)
        g = np.zeros(len(rc))
        n = np.bincount(rb, minlength=len(rc))
        for _ in range(iters):
            a = np.bincount(ci, weights=y - g[rb]) / np.bincount(ci)
            res = y - a[ci]
            gg = np.bincount(rb, weights=res, minlength=len(rc)) / np.maximum(n, 1)
            good = n >= min_obs
            if not good.any():
                return None, info
            g = np.interp(np.arange(len(rc)), np.flatnonzero(good), gg[good])
        out = cls(rc, g)
        out.g = out.g - out(ref_r)
        resid = y - a[ci] - out(r) - (g[rb] - out(r) - out(ref_r) * 0)  # residual against the binned fit
        info.update({"n_per_bin": n.tolist(), "resid_sd_log": round(float(np.std(y - a[ci] - g[rb])), 4)})
        del resid
        return out, info


# ---------------------------------------------------------------------------------------------- one scan
def scan_cells(P, rng, refl, valid, sensor_z, p=None, z_out=None):
    """Close-range ground observation of one organised scan.

    P (H, W, 3) points in a levelled frame (z up: the odometry / map frame), deskewed; rng (H, W) ranges (m);
    refl (H, W) Ouster reflectivity; valid (H, W) bool; sensor_z: height of the sensor in that frame. Rows are beams,
    consecutive columns consecutive azimuths of a beam (staggered or destaggered layout both satisfy this; with a
    column step > 1 the texture is measured over a longer baseline).
    Ground candidates: r in [r_min, r_max], z <= sensor_z - min_below_sensor; per cell, the points within
    ground_band of the cell's lowest point in this scan. Texture e_z = z[c] - (z[c-1] + z[c+1]) / 2 where the three
    ring neighbours are ground points with ranges within tex_max_dr of each other.
    z_out: optional (H, W) heights to average as the cells' z instead of P's (the recorder tests with heights levelled
    by the accelerometer relative to the sensor but stores the odometry-frame z).
    Returns dict of per-cell arrays (cells seen in this scan): key (int64), n (points), r (mean range), lrefl
    (log(mean reflectivity + 1)), ez (RMS of e_z, NaN with < 2 values), n_ez, x, y, z (mean position)."""
    p = merged(p)
    P = np.asarray(P)
    H, W = rng.shape
    Z = P[..., 2]
    with np.errstate(invalid="ignore"):
        band = valid & np.isfinite(rng) & (rng >= p["r_min_m"]) & (rng <= p["r_max_m"]) & \
            (Z <= sensor_z - p["min_below_sensor_m"])
    sel = np.flatnonzero(band.ravel())
    empty = {k: np.zeros(0, np.float64) for k in ("n", "r", "lrefl", "ez", "n_ez", "x", "y", "z")}
    empty["key"] = np.zeros(0, np.int64)
    if len(sel) == 0:
        return empty
    cm = p["cell_m"]
    X, Y = P[..., 0].ravel()[sel], P[..., 1].ravel()[sel]
    z = Z.ravel()[sel].astype(np.float64)
    key = pack_cells(np.floor(X / cm).astype(np.int64), np.floor(Y / cm).astype(np.int64))
    o, uq, starts, inv = _groups(key)
    zmin = np.minimum.reduceat(z[o], starts)
    gb = z <= zmin[inv] + p["ground_band_m"]
    sel, inv, z, X, Y = sel[gb], inv[gb], z[gb], X[gb], Y[gb]
    nU = len(uq)
    cnt = np.bincount(inv, minlength=nU).astype(np.float64)
    r = rng.ravel()[sel].astype(np.float64)
    rf = np.asarray(refl).ravel()[sel].astype(np.float64)
    out = {"key": uq, "n": cnt}
    with np.errstate(invalid="ignore", divide="ignore"):
        out["r"] = np.bincount(inv, weights=r, minlength=nU) / cnt
        out["lrefl"] = np.log1p(np.bincount(inv, weights=rf, minlength=nU) / cnt)
        out["x"] = np.bincount(inv, weights=X, minlength=nU) / cnt
        out["y"] = np.bincount(inv, weights=Y, minlength=nU) / cnt
        zo = z if z_out is None else np.asarray(z_out, np.float64).ravel()[sel]
        out["z"] = np.bincount(inv, weights=zo, minlength=nU) / cnt
    # ring texture
    G = np.zeros(H * W, bool)
    G[sel] = True
    G = G.reshape(H, W)
    CI = np.full(H * W, -1, np.int64)
    CI[sel] = inv
    CI = CI.reshape(H, W)
    R = np.where(G, rng, np.nan)
    dr = p["tex_max_dr_m"]
    with np.errstate(invalid="ignore"):
        g3 = G[:, 1:-1] & G[:, :-2] & G[:, 2:] & (np.abs(R[:, :-2] - R[:, 1:-1]) <= dr) & \
            (np.abs(R[:, 2:] - R[:, 1:-1]) <= dr)
    ez = (Z[:, 1:-1] - 0.5 * (Z[:, :-2] + Z[:, 2:]))[g3].astype(np.float64)
    ci = CI[:, 1:-1][g3]
    n_ez = np.bincount(ci, minlength=nU).astype(np.float64)
    s2 = np.bincount(ci, weights=ez * ez, minlength=nU)
    with np.errstate(invalid="ignore", divide="ignore"):
        out["ez"] = np.where(n_ez >= 2, np.sqrt(s2 / np.maximum(n_ez, 1)), np.nan)
    out["n_ez"] = n_ez
    return out


def deskew_columns(xyz, t_col, traj, t_ref, max_gap=0.5):
    """Deskew an organised scan (H, W, 3, sensor frame at each column's time t_col (W,)) into the sensor frame at
    t_ref with a Trajectory of the sensor: one interpolated pose per column (cheaper than per-point deskew).
    Returns (xyz (H, W, 3), ok)."""
    from .geometry import inv
    t_col = np.asarray(t_col, np.float64)
    Ts, valid = traj.interpolate(np.r_[t_col, t_ref], max_gap=max_gap)
    if not valid.all():
        return xyz, False
    Trel = inv(Ts[-1])[None] @ Ts[:-1]
    X = np.asarray(xyz, np.float64)
    return np.einsum("wij,hwj->hwi", Trel[:, :3, :3], X) + Trel[None, :, :3, 3], True


def ground_rows(elevation_deg, sensor_height_m=0.96, r_max_m=6.0, margin_deg=3.0):
    """Indices of the beams that can hit flat ground within r_max (elevations below -asin(h / r_max) + margin):
    lets a caller decode only those rows."""
    el = np.asarray(elevation_deg, np.float64)
    lim = -math.degrees(math.asin(min(sensor_height_m / r_max_m, 1.0))) + margin_deg
    return np.flatnonzero(el <= lim)


# ---------------------------------------------------------------------------------------------- many scans
def _group_median(key, val, weights=None):
    """Per-key median (weighted: lower weighted median) of val (NaN ignored). Returns (unique keys, medians, counts)."""
    ok = np.isfinite(val)
    k, v = key[ok], val[ok]
    w = None if weights is None else np.asarray(weights, np.float64)[ok]
    if len(k) == 0:
        return np.zeros(0, np.int64), np.zeros(0), np.zeros(0, np.int64)
    o = np.lexsort((v, k))
    k, v = k[o], v[o]
    uq, start, cnt = np.unique(k, return_index=True, return_counts=True)
    if w is None:
        mid = start + (cnt - 1) // 2
        lo, hi = v[mid], v[start + cnt // 2]
        return uq, 0.5 * (lo + hi), cnt
    w = w[o]
    cw = np.cumsum(w)
    tot_before = np.r_[0.0, cw][start]
    half = tot_before + 0.5 * np.add.reduceat(w, start)
    pos = np.searchsorted(cw, half, side="left")
    pos = np.minimum(np.maximum(pos, start), start + cnt - 1)
    return uq, v[pos], cnt


def _medians_by_group(inv, n_groups, v):
    """Median of v per group index inv (0..n_groups-1), NaN ignored, with one float argsort (faster than a
    lexsort per value array). Returns (medians (NaN for groups without values), counts of finite values)."""
    v = np.asarray(v, np.float64)
    ok = np.isfinite(v)
    cnt = np.bincount(inv[ok], minlength=n_groups)
    med = np.full(n_groups, np.nan)
    if not ok.any():
        return med, cnt
    lo, hi = float(v[ok].min()), float(v[ok].max())
    span = (hi - lo) or 1.0
    s = np.where(ok, (np.where(ok, v, lo) - lo) / span * 0.5, 0.75)     # NaNs last within their group
    o = np.argsort(inv.astype(np.float64) + s, kind="quicksort")
    vs = v[o]
    starts = np.r_[0, np.cumsum(np.bincount(inv, minlength=n_groups))[:-1]]
    has = cnt > 0
    a = starts[has] + (cnt[has] - 1) // 2
    b = starts[has] + cnt[has] // 2
    med[has] = 0.5 * (vs[a] + vs[b])
    return med, cnt


class SurfaceAccumulator(object):
    """Per-cell observations of the scans (world frame, 0.2 m cells), reduced to per-cell medians.

    Recorder use: add(...) every processed scan, add_pose(...) with the base_link path, emit(path_m) at every keyframe:
    returns the cells not seen for emit_after_m of travel (and drops them), with the raw (range, log reflectivity)
    observations of the cells on the robot's own footprint (the builder refits g(r) on them). Live use: add(...),
    then cells() = the current medians of every cell in memory, forget(mask) / forget_far(...).

    Normalised reflectivity uses the curve given (default: SURFACE_DEFAULTS); the per-cell median range lets the
    builder re-normalise with a refitted curve (first order: refl_new = refl_old - [g_new - g_old](r_med))."""

    _FIELDS = ("key", "r", "l", "ez", "n", "x", "y", "z", "path", "t")

    def __init__(self, params=None, curve=None):
        self.p = merged(params)
        self.curve = curve or RangeCurve.default(self.p)
        self.chunks = []
        self.path_xy = np.zeros((0, 2))       # base_link path (densified) for the footprint test
        self.n_scans = 0

    def __len__(self):
        return int(sum(len(c["key"]) for c in self.chunks))

    def add(self, cells, path_m=0.0, t=0.0):
        """cells: dict from scan_cells (one scan)."""
        if len(cells["key"]) == 0:
            return
        n = len(cells["key"])
        self.chunks.append({"key": cells["key"].astype(np.int64), "r": cells["r"].astype(np.float32),
                            "l": cells["lrefl"].astype(np.float32), "ez": cells["ez"].astype(np.float32),
                            "n": cells["n"].astype(np.float32), "x": cells["x"].astype(np.float64),
                            "y": cells["y"].astype(np.float64), "z": cells["z"].astype(np.float64),
                            "path": np.full(n, float(path_m)), "t": np.full(n, float(t))})
        self.n_scans += 1

    def add_pose(self, xy, keep_m=40.0):
        """base_link xy (map / odometry frame) at a keyframe or scan; densified to 0.1 m."""
        xy = np.asarray(xy, np.float64)[:2]
        if len(self.path_xy):
            last = self.path_xy[-1]
            d = float(np.hypot(*(xy - last)))
            if d < 0.05:
                return
            k = max(1, int(math.ceil(d / 0.1)))
            seg = last + (np.arange(1, k + 1) / k)[:, None] * (xy - last)
            self.path_xy = np.vstack([self.path_xy, seg])
        else:
            self.path_xy = xy[None].copy()
        if len(self.path_xy) > keep_m / 0.1:
            self.path_xy = self.path_xy[-int(keep_m / 0.1):]

    def _all(self):
        if not self.chunks:
            return None
        if len(self.chunks) > 1:
            self.chunks = [{f: np.concatenate([c[f] for c in self.chunks]) for f in self._FIELDS}]
        return self.chunks[0]

    def reduce(self, sel=None, with_cal=False, light=False):
        """Per-cell medians of the stored observations (all, or the boolean mask sel over them). light: skip the
        median range and mean time (live use: two sorts instead of three)."""
        A = self._all()
        if A is None:
            return None
        if sel is not None:
            A = {f: v[sel] for f, v in A.items()}
        if len(A["key"]) == 0:
            return None
        key = A["key"]
        ln = self.curve.normalise_log(A["r"], A["l"])
        _, uq, _, inv = _groups(key)
        G = len(uq)
        med_ln, nobs = _medians_by_group(inv, G, ln)
        med_r = np.full(G, np.nan) if light else _medians_by_group(inv, G, A["r"])[0]
        tex, ntex = _medians_by_group(inv, G, A["ez"])
        w = A["n"].astype(np.float64)
        sw = np.bincount(inv, weights=w, minlength=len(uq))
        out = {"key": uq, "n": nobs, "refl": np.expm1(med_ln), "tex": tex, "n_tex": ntex, "r_med": med_r,
               "x": np.bincount(inv, weights=w * A["x"], minlength=len(uq)) / sw,
               "y": np.bincount(inv, weights=w * A["y"], minlength=len(uq)) / sw,
               "z": np.bincount(inv, weights=w * A["z"], minlength=len(uq)) / sw,
               "t": np.bincount(inv, weights=A["t"], minlength=len(uq)) / np.maximum(nobs, 1)}
        if with_cal:
            fp = self.on_footprint(out["x"], out["y"])
            out["footprint"] = fp
            if fp.any():
                fpk = uq[fp]
                m = np.isin(key, fpk)
                o = np.lexsort((-A["t"][m], key[m]))         # newest first per cell, at most max_cal_obs
                ck, cr, cl = key[m][o], A["r"][m][o], A["l"][m][o]
                first = np.r_[0, np.flatnonzero(ck[1:] != ck[:-1]) + 1]
                rank = np.arange(len(ck)) - np.repeat(first, np.diff(np.r_[first, len(ck)]))
                keep = rank < int(self.p["max_cal_obs"])
                out["cal_idx"] = np.searchsorted(uq, ck[keep])
                out["cal_r"], out["cal_l"] = cr[keep].astype(np.float64), cl[keep].astype(np.float64)
            else:
                out["cal_idx"] = np.zeros(0, np.int64)
                out["cal_r"], out["cal_l"] = np.zeros(0), np.zeros(0)
        return out

    def on_footprint(self, x, y):
        if len(self.path_xy) == 0:
            return np.zeros(len(x), bool)
        from scipy.spatial import cKDTree
        d, _ = cKDTree(self.path_xy).query(np.c_[x, y])
        return d <= self.p["footprint_halfwidth_m"]

    def emit(self, path_m, flush=False):
        """Cells last seen >= emit_after_m of travel ago (all with flush): their medians (+ calibration
        observations), removed from memory. None if nothing is due."""
        A = self._all()
        if A is None or len(A["key"]) == 0:
            return None
        if flush:
            due = np.ones(len(A["key"]), bool)
        else:
            o, _, starts, inv = _groups(A["key"])
            last = np.maximum.reduceat(A["path"][o], starts)
            due = (last <= path_m - self.p["emit_after_m"])[inv]
        if not due.any():
            return None
        out = self.reduce(due, with_cal=True)
        rest = ~due
        self.chunks = [{f: v[rest] for f, v in A.items()}]
        return out

    def forget(self, keep_mask_fn):
        """Live use: keep only the observations whose cell centre passes keep_mask_fn(x, y) -> bool mask."""
        A = self._all()
        if A is None:
            return
        keep = keep_mask_fn(A["x"], A["y"])
        if not keep.all():
            self.chunks = [{f: v[keep] for f, v in A.items()}]


# ---------------------------------------------------------------------------------------------- storage codec
# per-cell arrays of the session stream (surface.bin), positions in the scan frame of a reference keyframe
SURF_SCALE_M = 0.01      # xyz int16 units
REFL_SCALE = 0.1         # refl uint8 units (normalised reflectivity, saturates at 25.5)
TEX_SCALE_M = 1e-4       # tex uint8 units (0.1 mm, saturates at 25.5 mm)
RMED_SCALE_M = 0.02      # r_med uint8 units above r_min
CAL_L_SCALE = 1.0 / 40   # cal_l uint8 units of log(refl + 1) (saturates at 6.4 = refl 600)


def encode_cells(cells, T_ref_inv, p=None):
    """Emitted cells (world frame) -> compact arrays in the reference keyframe's scan frame (T_ref_inv = inverse of
    the keyframe pose T_odom_scan)."""
    p = merged(p)
    P = np.c_[cells["x"], cells["y"], cells["z"]]
    Q = P @ T_ref_inv[:3, :3].T + T_ref_inv[:3, 3]
    q = np.round(Q / SURF_SCALE_M)
    keep = np.all(np.abs(q) <= 32767, axis=1)
    idx_map = np.cumsum(keep) - 1

    def u8(v, scale, off=0.0):
        v = np.asarray(v, np.float64)
        return np.clip(np.round(np.nan_to_num((v - off) / scale, nan=255.0)), 0, 255).astype(np.uint8)
    out = {"xyz": q[keep].T.astype(np.int16),
           "n": np.minimum(cells["n"][keep], 255).astype(np.uint8),
           "refl": u8(np.minimum(cells["refl"][keep], 25.4), REFL_SCALE),
           "tex": np.where(np.isfinite(cells["tex"][keep]), u8(np.minimum(cells["tex"][keep], 0.0254), TEX_SCALE_M),
                           255).astype(np.uint8),
           "n_tex": np.minimum(cells["n_tex"][keep], 255).astype(np.uint8),
           "r_med": u8(cells["r_med"][keep], RMED_SCALE_M, p["r_min_m"])}
    if "cal_idx" in cells and len(cells["cal_idx"]):
        ck = keep[cells["cal_idx"]]
        out["cal_idx"] = idx_map[cells["cal_idx"][ck]].astype(np.uint32)
        out["cal_r"] = u8(cells["cal_r"][ck], RMED_SCALE_M, p["r_min_m"])
        out["cal_l"] = u8(cells["cal_l"][ck], CAL_L_SCALE)
    return out


def decode_cells(arrays, r_min_m=2.5):
    """Inverse of encode_cells: xyz float64 (M, 3) in the reference scan frame, n, refl (normalised with the curve
    stored in session.yaml), tex (m, NaN: none), n_tex, r_med (m); cal_idx, cal_r, cal_l (log(refl + 1))."""
    xyz = arrays["xyz"].T.astype(np.float64) * SURF_SCALE_M
    tex = arrays["tex"].astype(np.float64) * TEX_SCALE_M
    tex[arrays["tex"] == 255] = np.nan
    out = {"xyz": xyz, "n": arrays["n"].astype(np.int64), "refl": arrays["refl"].astype(np.float64) * REFL_SCALE,
           "tex": tex, "n_tex": arrays["n_tex"].astype(np.int64),
           "r_med": arrays["r_med"].astype(np.float64) * RMED_SCALE_M + r_min_m}
    if "cal_idx" in arrays:
        out["cal_idx"] = arrays["cal_idx"].astype(np.int64)
        out["cal_r"] = arrays["cal_r"].astype(np.float64) * RMED_SCALE_M + r_min_m
        out["cal_l"] = arrays["cal_l"].astype(np.float64) * CAL_L_SCALE
    else:
        out["cal_idx"] = np.zeros(0, np.int64)
        out["cal_r"], out["cal_l"] = np.zeros(0), np.zeros(0)
    return out
