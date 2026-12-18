"""Absolute anchoring of a map version with public reference data (ETRS89 / UTM 30N, EPSG:25830).

Reference data (<map_root>/cache/reference/ by default; builder `anchoring.reference_dir`), described by
reference.yaml (format umh_reference/1):

  utm_zone: 30
  ortho:  {source, flight_date, pixel_m, tiles: [{file, e_min, n_max}, ...]}   north-up JPEG / PNG tiles; (e_min, n_max)
          = outer corner of the upper-left pixel. PNOA-MA 2024 (0.25 m GSD, served at 0.2 m): not a true ortho (roofs
          and crowns lean), PNOA spec RMSE <= 0.5 m.
  dtm:    {source, file, geoid_undulation_m, good: {max_dist_ground_m, max_slope_deg}}   npz with `dtm` (orthometric
          heights, row 0 = south edge), `grid` = (e0, n0, res, width, height) and optionally `dist_ground` / `slope`
          (cells farther than max_dist_ground_m from an aerial ground return or steeper than max_slope_deg are not used).

  buildings: {source, flight_date, file}   npz with `buildings` (bool mask, row 0 = south edge) and `grid` as the DTM:
          building footprints of an aerial LiDAR (tools/aerial_buildings.py).

Two uses:
1. Horizontal T_etrs89_map (estimate_T): true = R(yaw) (p - c) + c + t by a grid search over shift (+-8 m) and yaw
   (+-1.5 deg). With `buildings`, the map's facade cells (line-like, >= 1.5 m tall, 2.5-8 m above the ground) are scored
   by their distance to the footprint outlines; walls in two directions fix both axes. Without them (or with too few
   facade cells) the open-sky points of the corrected trajectories (no map structure more than 2.5 m above the ground
   within 1.1 m) are scored by the orthophoto's path contrast (brightness at 0.4 m relative to its 6 m surroundings),
   which is weak along the dominant path direction. With both, the orthophoto's shift is only reported. Accepted when
   the peak beats the best score more than 2 m away by >= 10 % and every session with enough points agrees within 1.5 m
   (sessions of components not linked by loops are reported, not tested). The vertical part (dz) is the median of
   DTM + N - (map ground) under the open-sky points. The map frame is NOT moved: T is stored in georef.yaml and used by
   conversions that claim absolute coordinates (geodesy.Georef).
2. Vertical GNSS bias prior (gnss_vertical_prior): per GNSS bias group, weighted mean of (altitude - (DTM + N + antenna height))
   over the fixes on good DTM cells. The 2026 receiver reports ellipsoidal heights ~1 m low; the 2024 RTK base heights
   were 28-31 m wrong.
Method and numbers: docs/umh_map_builder.md (absolute anchoring)."""
import math
import os

import numpy as np

from .geodesy import MapUtm, ll_to_utm

REFERENCE_FORMAT = "umh_reference/1"

ANCHOR_DEFAULTS = {
    "enable": True,
    "reference_dir": None,          # default <map_root>/cache/reference
    "base_height_m": 0.132,         # base_link above the ground (URDF base_footprint)
    "sample_step_m": 0.5,           # trajectory sampling for the orthophoto score
    "open_sky_radius_m": 1.1,       # no map structure higher than open_sky_height_m above the ground within this radius
    "open_sky_height_m": 2.5,
    "search_m": 8.0,                # translation search +-search_m (coarse step search_step_m), yaw +-yaw_range_deg
    "search_step_m": 0.4,
    "yaw_range_deg": 1.5,
    "yaw_step_deg": 0.25,
    "min_points": 500,              # open-sky points needed for an orthophoto estimate
    "min_session_points": 300,      # sessions with fewer points are not tested for agreement
    "min_facades": 400,             # facade cells needed for a building estimate (fewer: orthophoto)
    "min_session_facades": 150,
    "facade_radius_m": 30.0,        # a facade cell counts for every session that drove this close to it
    "facade_sigma_m": 0.7,          # score = mean exp(-d^2 / 2 sigma^2), d = distance to the nearest outline
    "min_peak_ratio": 1.10,         # best score / best score more than peak_far_m away (literal rule of the study)
    "peak_far_m": 2.0,
    "max_session_disagreement_m": 1.5,
    "sigma_floor_m": 1.0,           # the public references disagree by up to 1 m (docs/umh_map_builder.md)
    "accept": "auto",               # auto: the rules below; force: store as accepted (noted); never
    "bootstrap": 40,                # resamples of 50 m trajectory segments (sigma)
    # vertical GNSS bias prior from the DTM
    "dtm_min_fixes": 3,             # observations of the group on good DTM cells
    "dtm_sigma_floor_m": 0.3,
    "dtm_corr_s": 30.0,             # GNSS altitude errors are correlated: one independent sample per 30 s
}


def merged(params=None):
    p = dict(ANCHOR_DEFAULTS)
    p.update(params or {})
    return p


# ------------------------------------------------------------------------------------------------- reference data
class Reference(object):
    """Orthophoto, DTM and building footprints of reference.yaml in ref_dir (loaded lazily)."""

    def __init__(self, ref_dir):
        import yaml
        self.dir = ref_dir
        with open(os.path.join(ref_dir, "reference.yaml")) as f:
            self.meta = yaml.safe_load(f) or {}
        if self.meta.get("format") != REFERENCE_FORMAT:
            raise ValueError("%s/reference.yaml: not %s" % (ref_dir, REFERENCE_FORMAT))
        self.zone = int(self.meta.get("utm_zone", 30))
        self._ortho = self._lc = self._dtm = self._outline = None

    @classmethod
    def find(cls, ref_dir):
        """Reference in ref_dir, or None when the folder / its reference.yaml does not exist."""
        if ref_dir and os.path.exists(os.path.join(ref_dir, "reference.yaml")):
            return cls(ref_dir)
        return None

    @property
    def has_ortho(self):
        return bool((self.meta.get("ortho") or {}).get("tiles"))

    @property
    def has_dtm(self):
        return bool((self.meta.get("dtm") or {}).get("file"))

    @property
    def has_buildings(self):
        return bool((self.meta.get("buildings") or {}).get("file"))

    @property
    def geoid_undulation_m(self):
        return float((self.meta.get("dtm") or {}).get("geoid_undulation_m", 0.0))

    def ortho(self):
        """(gray float32 (H, W), e0 = west edge, n1 = north edge, pixel_m) of the tile mosaic."""
        if self._ortho is None:
            self._ortho = self._mosaic("L", np.float32, np.nan)
        return self._ortho

    def ortho_rgb(self):
        """(RGB uint8 (H, W, 3), e0, n1, pixel_m) of the tile mosaic, black outside the tiles (not kept in memory)."""
        return self._mosaic("RGB", np.uint8, 0)

    def _mosaic(self, mode, dtype, fill):
        from PIL import Image
        o = self.meta["ortho"]
        px = float(o["pixel_m"])
        imgs = [(t, np.asarray(Image.open(os.path.join(self.dir, t["file"])).convert(mode), dtype)) for t in o["tiles"]]
        e0 = min(float(t["e_min"]) for t, _ in imgs)
        n1 = max(float(t["n_max"]) for t, _ in imgs)
        W = max(int(round((float(t["e_min"]) - e0) / px)) + a.shape[1] for t, a in imgs)
        H = max(int(round((n1 - float(t["n_max"])) / px)) + a.shape[0] for t, a in imgs)
        g = np.full((H, W) + imgs[0][1].shape[2:], fill, dtype)
        for t, a in imgs:
            r0, c0 = int(round((n1 - float(t["n_max"])) / px)), int(round((float(t["e_min"]) - e0) / px))
            g[r0:r0 + a.shape[0], c0:c0 + a.shape[1]] = a
        return g, e0, n1, px

    def path_contrast(self):
        """Local-contrast brightness (0.4 m smoothing vs 6 m surroundings, in surrounding sd, clipped to +-3) of the
        orthophoto; NaN outside the tiles."""
        if self._lc is None:
            from scipy import ndimage
            g, e0, n1, px = self.ortho()
            valid = np.isfinite(g)
            gg = np.where(valid, g, np.nanmean(g))
            s1, s2 = 0.4 / px, 6.0 / px
            g1 = ndimage.gaussian_filter(gg, s1)
            gm = ndimage.gaussian_filter(gg, s2)
            gs = np.sqrt(np.maximum(ndimage.gaussian_filter(gg ** 2, s2) - gm ** 2, 1.0))
            lc = np.clip((g1 - gm) / gs, -3, 3).astype(np.float32)
            lc[~valid] = np.nan
            self._lc = (lc, e0, n1, px)
        return self._lc

    def outline_distance(self):
        """(distance (m) to the nearest building outline, float32 (H, W), row 0 = south; e0, n0, res)."""
        if self._outline is None:
            from scipy import ndimage
            z = np.load(os.path.join(self.dir, self.meta["buildings"]["file"]))
            e0, n0, res = [float(v) for v in z["grid"][:3]]
            b = z["buildings"].astype(bool)
            edge = b & ~ndimage.binary_erosion(b)
            self._outline = ((ndimage.distance_transform_edt(~edge) * res).astype(np.float32), e0, n0, res)
        return self._outline

    def dtm(self):
        if self._dtm is None:
            d = self.meta["dtm"]
            z = np.load(os.path.join(self.dir, d["file"]))
            e0, n0, res, w, h = [float(v) for v in z["grid"]]
            H = z["dtm"].astype(np.float32)
            good = np.isfinite(H)
            g = d.get("good") or {}
            if "dist_ground" in z.files and g.get("max_dist_ground_m") is not None:
                good &= z["dist_ground"] <= float(g["max_dist_ground_m"])
            if "slope" in z.files and g.get("max_slope_deg") is not None:
                good &= z["slope"] < float(g["max_slope_deg"])
            self._dtm = (H, good, e0, n0, res)
        return self._dtm

    def dtm_height(self, E, N):
        """(orthometric DTM height (bilinear), good mask) at UTM points; NaN / False outside."""
        H, good, e0, n0, res = self.dtm()
        E, N = np.asarray(E, float), np.asarray(N, float)
        fx = (E - e0) / res - 0.5
        fy = (N - n0) / res - 0.5
        i0, j0 = np.floor(fx).astype(int), np.floor(fy).astype(int)
        inside = (i0 >= 0) & (j0 >= 0) & (i0 < H.shape[1] - 1) & (j0 < H.shape[0] - 1)
        out = np.full(E.shape, np.nan)
        ok = np.zeros(E.shape, bool)
        if inside.any():
            i, j = i0[inside], j0[inside]
            ax, ay = fx[inside] - i, fy[inside] - j
            h = (H[j, i] * (1 - ax) * (1 - ay) + H[j, i + 1] * ax * (1 - ay) + H[j + 1, i] * (1 - ax) * ay
                 + H[j + 1, i + 1] * ax * ay)
            gi = np.rint(fx[inside]).astype(int).clip(0, H.shape[1] - 1)
            gj = np.rint(fy[inside]).astype(int).clip(0, H.shape[0] - 1)
            out[inside] = h
            ok[inside] = good[gj, gi] & np.isfinite(h)
        return out, ok

    def describe(self):
        o, d, b = self.meta.get("ortho") or {}, self.meta.get("dtm") or {}, self.meta.get("buildings") or {}
        return {"ortho": {k: o.get(k) for k in ("source", "flight_date", "pixel_m")} if o else None,
                "dtm": {k: d.get(k) for k in ("source", "geoid_undulation_m")} if d else None,
                "buildings": {k: b.get(k) for k in ("source", "flight_date")} if b else None,
                "reference_dir": os.path.realpath(self.dir)}   # provenance: the real folder, not a symlinked root


# ------------------------------------------------------------------------------------------------- GNSS vertical prior
def gnss_vertical_prior(ref, t, lat, lon, alt, antenna_h, params=None, sigma_u=None):
    """Prior of a GNSS group's vertical bias (reported altitude - true ellipsoidal antenna height) from the DTM:
    {mean, sigma, n, n_eff, median} or None (no DTM / too few fixes on good cells). Pass the fixes the graph uses
    (the decimated observations) with their vertical sigma: the mean is then weighted like the graph's GNSS factors
    (1 / sigma_u^2, Huber-capped at 1.345 sigma_u), so that the trajectory height the graph derives from them lands
    on the DTM (the 2026 receiver's altitude errors are skewed: night median -0.5 m but weighted mean +0.2 m, so a
    median prior put v0005's first build 0.6 m above the ground)."""
    p = merged(params)
    if ref is None or not ref.has_dtm or len(t) == 0:
        return None
    E, N = ll_to_utm(lat, lon, ref.zone)
    H, good = ref.dtm_height(E, N)
    dz = np.asarray(alt, float) - (H + ref.geoid_undulation_m + float(antenna_h))
    sel = good & np.isfinite(dz)
    if sel.sum() < p["dtm_min_fixes"]:
        return None
    v = dz[sel]
    med = float(np.median(v))
    mad = 1.4826 * float(np.median(np.abs(v - med)))
    if sigma_u is not None:
        su = np.maximum(np.asarray(sigma_u, float)[sel], 1e-3)
        w = 1.0 / su ** 2 * np.minimum(1.0, 1.345 * su / np.maximum(np.abs(v - med), 1e-9))
        mean = float(np.sum(w * v) / np.sum(w))
    else:
        mean = med
    n_eff = max(1, len(np.unique(np.floor(np.asarray(t, float)[sel] / p["dtm_corr_s"]))))
    sigma = max(p["dtm_sigma_floor_m"], 1.25 * mad / math.sqrt(n_eff))
    return {"mean": round(mean, 3), "sigma": round(sigma, 3), "n": int(sel.sum()), "n_eff": int(n_eff),
            "median": round(med, 3), "mad_m": round(mad, 3)}


# ------------------------------------------------------------------------------------------------- trajectories
def trajectory_samples(T_base, step=0.5):
    """(N, 3) base_link positions resampled every `step` m of path (standing still removed)."""
    P = np.asarray(T_base)[:, :3, 3]
    if len(P) < 2:
        return P[:0]
    seg = np.linalg.norm(np.diff(P[:, :2], axis=0), axis=1)
    s = np.r_[0.0, np.cumsum(seg)]
    keep = np.r_[True, seg > 1e-6]
    s, P = s[keep], P[keep]
    if s[-1] < step:
        return P[:1]
    u = np.arange(0.0, s[-1], step)
    return np.c_[np.interp(u, s, P[:, 0]), np.interp(u, s, P[:, 1]), np.interp(u, s, P[:, 2])]


def open_sky(points_ground, samples, radius=1.1, height=2.5, res=0.4):
    """Mask of ground points (x, y, z_ground) with no map voxel (samples x, y, z ...) higher than `height` above them
    within `radius` (roofs, crowns, walls: the orthophoto does not show the path there)."""
    from scipy import ndimage
    P = np.asarray(points_ground, float)
    if len(P) == 0:
        return np.zeros(0, bool)
    if samples is None or len(samples) == 0:
        return np.ones(len(P), bool)
    lo = P[:, :2].min(0) - radius - res
    hi = P[:, :2].max(0) + radius + res
    S = np.asarray(samples)
    m = np.all((S[:, :2] >= lo) & (S[:, :2] <= hi), axis=1)
    S = S[m]
    W, H = int(np.ceil((hi[0] - lo[0]) / res)) + 1, int(np.ceil((hi[1] - lo[1]) / res)) + 1
    top = np.full(W * H, -np.inf, np.float32)
    if len(S):
        ix = ((S[:, 0] - lo[0]) / res).astype(int)
        iy = ((S[:, 1] - lo[1]) / res).astype(int)
        np.maximum.at(top, iy * W + ix, S[:, 2].astype(np.float32))
    r = int(math.ceil(radius / res))
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    fp = (xx ** 2 + yy ** 2) * res * res <= radius * radius
    topf = ndimage.maximum_filter(top.reshape(H, W), footprint=fp, mode="constant", cval=-np.inf)
    ix = ((P[:, 0] - lo[0]) / res).astype(int)
    iy = ((P[:, 1] - lo[1]) / res).astype(int)
    return topf[iy, ix] <= P[:, 2] + height


def facades(samples, ground, cell=0.4, band=(2.5, 8.0), min_extent=1.5, max_dist=40.0, radius=2.5, max_flat=0.03):
    """Centers (M, 2) of the map cells that look like a building facade: static voxels (samples x, y, z ...) `band` m
    above the nearest ground point (x, y, z) within max_dist, at least min_extent m tall in the cell, and lying on a line
    with their neighbours (ratio of the covariance eigenvalues within `radius` < max_flat; crowns and posts are not)."""
    from scipy.spatial import cKDTree
    S, g = np.asarray(samples, float), np.asarray(ground, float)
    if len(S) == 0 or len(g) == 0:
        return np.zeros((0, 2))
    d, i = cKDTree(g[:, :2]).query(S[:, :2], distance_upper_bound=max_dist)
    ok = np.isfinite(d)
    S, h = S[ok], S[ok, 2] - g[i[ok], 2]
    S = S[(h > band[0]) & (h < band[1])]
    if len(S) == 0:
        return np.zeros((0, 2))
    u, inv_idx = np.unique(np.floor(S[:, :2] / cell).astype(int), axis=0, return_inverse=True)
    inv_idx = inv_idx.ravel()
    lo, hi = np.full(len(u), np.inf), np.full(len(u), -np.inf)
    np.minimum.at(lo, inv_idx, S[:, 2])
    np.maximum.at(hi, inv_idx, S[:, 2])
    F = (u[hi - lo > min_extent] + 0.5) * cell
    if len(F) == 0:
        return F
    keep = np.zeros(len(F), bool)
    for k, nb in enumerate(cKDTree(F).query_ball_point(F, radius)):
        if len(nb) > 5:
            w = np.linalg.eigvalsh(np.cov(F[nb].T))
            keep[k] = w[0] < max_flat * w[1]
    return F[keep]


# ------------------------------------------------------------------------------------------------- horizontal fit
class _Scorer(object):
    """Mean path contrast of map points under a 2D rigid correction, via the map -> UTM similarity."""

    def __init__(self, ref, mu):
        self.lc, self.e0, self.n1, self.px = self._raster(ref)
        self.mu = mu
        self.J = np.array([[mu.a, -mu.b], [mu.b, mu.a]])

    def _raster(self, ref):
        """(values (H, W), north-up; west edge, north edge, pixel m)."""
        return ref.path_contrast()

    def pixel_coords(self, P, yaw, c):
        cs, sn = math.cos(yaw), math.sin(yaw)
        q = P[:, :2] - c
        x = cs * q[:, 0] - sn * q[:, 1] + c[0]
        y = sn * q[:, 0] + cs * q[:, 1] + c[1]
        E, N = self.mu.map_to_utm(x, y)
        return (self.n1 - N) / self.px - 0.5, (E - self.e0) / self.px - 0.5

    def scores(self, P, yaw, c, shifts):
        """Mean path contrast for each (dx, dy) of shifts (M, 2) at yaw (points outside the ortho ignored)."""
        r, cc = self.pixel_coords(P, yaw, c)
        d = np.asarray(shifts, float) @ self.J.T / self.px         # (dE, dN) in pixels
        out = np.empty(len(d))
        H, W = self.lc.shape
        for k0 in range(0, len(d), 256):
            dd = d[k0:k0 + 256]
            R = np.rint(r[None, :] - dd[:, 1:2]).astype(int)
            C = np.rint(cc[None, :] + dd[:, 0:1]).astype(int)
            ok = (R >= 0) & (R < H) & (C >= 0) & (C < W)
            v = np.where(ok, self.lc[R.clip(0, H - 1), C.clip(0, W - 1)], np.nan)
            out[k0:k0 + 256] = np.nanmean(v, axis=1) if v.shape[1] else np.nan
        return out


class _OutlineScorer(_Scorer):
    """The same for facade cells: mean exp(-d^2 / 2 sigma^2) of their distance d to the building outlines."""

    def __init__(self, ref, mu, sigma):
        self.sigma = float(sigma)
        super(_OutlineScorer, self).__init__(ref, mu)

    def _raster(self, ref):
        d, e0, n0, res = ref.outline_distance()
        return np.exp(-0.5 * (d[::-1] / self.sigma) ** 2), e0, n0 + d.shape[0] * res, res


def _grid(center, span, step):
    g = np.arange(-span, span + 1e-9, step)
    X, Y = np.meshgrid(center[0] + g, center[1] + g, indexing="ij")
    return np.c_[X.ravel(), Y.ravel()]


def _fit(sc, P, c, p, yaws):
    """Coarse grid over yaws, then 0.1 m x 0.1 deg refinement. Returns (score, dx, dy, yaw, coarse table)."""
    best = (-np.inf, 0.0, 0.0, 0.0)
    G = _grid((0.0, 0.0), p["search_m"], p["search_step_m"])
    table = {}
    for yaw in yaws:
        s = sc.scores(P, yaw, c, G)
        table[yaw] = s
        k = int(np.nanargmax(s))
        if s[k] > best[0]:
            best = (float(s[k]), float(G[k, 0]), float(G[k, 1]), float(yaw))
    fine = _grid((best[1], best[2]), 0.6, 0.1)
    yf = [best[3] + math.radians(d) for d in (-0.2, -0.1, 0.0, 0.1, 0.2)] if len(yaws) > 1 else [best[3]]
    for yaw in yf:
        s = sc.scores(P, yaw, c, fine)
        k = int(np.nanargmax(s))
        if s[k] > best[0]:
            best = (float(s[k]), float(fine[k, 0]), float(fine[k, 1]), float(yaw))
    return best, G, table


def _local(sc, P, c, yaw, center, span=4.0, step=0.2):
    G = _grid(center, span, step)
    s = sc.scores(P, yaw, c, G)
    k = int(np.nanargmax(s))
    return float(s[k]), float(G[k, 0]), float(G[k, 1])


def components(n_sessions, links):
    """Connected components (lists of session indices) of sessions linked by inter-session loops (pairs)."""
    parent = list(range(n_sessions))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a
    for a, b in links:
        parent[find(a)] = find(b)
    out = {}
    for s in range(n_sessions):
        out.setdefault(find(s), []).append(s)
    return sorted(out.values(), key=lambda c: c[0])


def _boot_fit(sc, P, seg_id, c, yaw0, center, yaws_deg, n, span, step, seed=0):
    """Bootstrap over trajectory segments: (n, 3) array of (dx, dy, yaw) local optima (yaw from yaw0 + yaws_deg)."""
    useg = np.unique(seg_id)
    rng = np.random.default_rng(seed)
    G = _grid(center, span, step)
    out = []
    for _ in range(int(n)):
        pick = rng.choice(useg, len(useg))
        Q = np.concatenate([P[seg_id == u] for u in pick])
        best = (-np.inf, 0.0, 0.0, 0.0)
        for dyaw in yaws_deg:
            yaw = yaw0 + math.radians(dyaw)
            s = sc.scores(Q, yaw, c, G)
            k = int(np.nanargmax(s))
            if s[k] > best[0]:
                best = (float(s[k]), float(G[k, 0]), float(G[k, 1]), yaw)
        out.append(best[1:])
    return np.array(out) if out else np.zeros((0, 3))


def _competing_peak(G, s, best_xy, far_m, step):
    """Best score among the local maxima of the coarse surface more than far_m from best_xy (a competing peak; the
    ridge of an elongated peak is not one), and the best score anywhere more than far_m away."""
    from scipy import ndimage
    n = int(round(math.sqrt(len(G))))
    S = np.nan_to_num(s.reshape(n, n), nan=-np.inf)
    w = int(round(far_m / step))
    loc = (S == ndimage.maximum_filter(S, size=2 * w + 1, mode="nearest")).ravel()
    far = np.hypot(G[:, 0] - best_xy[0], G[:, 1] - best_xy[1]) > far_m
    comp = np.nanmax(np.where(loc & far, s, -np.inf)) if (loc & far).any() else -np.inf
    return float(comp), float(np.nanmax(np.where(far, s, -np.inf)))


def _path_points(ref, mu, sky, p):
    """Orthophoto fit: (scorer, open-sky points inside the orthophoto, membership (N, sessions), ~50 m path segments)."""
    sc = _Scorer(ref, mu)
    H, W = sc.lc.shape
    P, S = [], []
    for s, G in enumerate(sky):
        r, cc = sc.pixel_coords(G, 0.0, np.zeros(2))
        P.append(G[(r >= 0) & (r < H - 1) & (cc >= 0) & (cc < W - 1)])
        S.append(np.full(len(P[-1]), s))
    P, S = np.concatenate(P), np.concatenate(S)
    seg = np.floor(np.arange(len(P)) * p["sample_step_m"] / 50.0).astype(int) + 100000 * S
    return sc, P, S[:, None] == np.arange(len(sky))[None], seg


def _facade_points(ref, mu, ground, samples, p):
    """Building fit: (scorer, facade cells, membership (N, sessions): driven past within facade_radius_m, 50 m blocks)."""
    from scipy.spatial import cKDTree
    F = facades(samples, np.concatenate(ground))
    mem = np.zeros((len(F), len(ground)), bool)
    for s, G in enumerate(ground):
        if len(G) and len(F):
            mem[:, s] = np.isfinite(cKDTree(G[:, :2]).query(F, distance_upper_bound=p["facade_radius_m"])[0])
    k = mem.any(1)
    F, mem = F[k], mem[k]
    b = np.floor(F / 50.0).astype(int)
    return _OutlineScorer(ref, mu, p["facade_sigma_m"]), F, mem, b[:, 0] * 100000 + b[:, 1]


def estimate_T(ref, enu, trajs, samples, links=(), params=None, log=print):
    """T_etrs89_map estimate. trajs: list of (session name, (N,4,4) base_link poses in the map frame); samples: static
    map voxels (x, y, z, ...) for the facades and the open-sky test; links: (session index a, b) pairs with inter-session loops.
    Returns the georef.yaml `T_etrs89_map` dict (accepted True / False with reasons), or None without reference data.

    Acceptance: (1) the peak beats the best score more than 2 m away by >= 10 %;
    (2) every session of the main component with enough points has its own estimate (translation at the yaw of T)
    within 1.5 m of T. Reported besides: the best competing local maximum (an elongated peak fails (1) without
    having a rival), per-session scores at T, the other loop-connected components' own offsets. The yaw is kept only
    if it exceeds twice its bootstrap sd. params `accept`: auto (the rules), force (store as accepted, noted), never."""
    p = merged(params)
    if ref is None or not (ref.has_ortho or ref.has_buildings):
        return None
    mu = MapUtm(enu, ref.zone)
    ground, sky = [], []                  # per session: ground points along the path, the open-sky ones
    for name, Tb in trajs:
        G = trajectory_samples(Tb, p["sample_step_m"]).reshape(-1, 3)
        G[:, 2] -= p["base_height_m"]
        ground.append(G)
        sky.append(G[open_sky(G, samples, p["open_sky_radius_m"], p["open_sky_height_m"])])
    out = {"accepted": False, "method": None,
           "convention": "p_etrs89_enu = R(yaw) (p_map - center) + center + (dx, dy, dz); matrix = the same as 4x4 "
                         "(map -> ENU plane of enu_origin in ETRS89 coordinates)",
           "reference": ref.describe(), "points": {}, "reasons": []}
    comps = components(len(trajs), links)
    fit_b = _facade_points(ref, mu, ground, samples, p) if ref.has_buildings else None
    fit_o = _path_points(ref, mu, sky, p) if ref.has_ortho else None
    use_b = fit_b is not None and len(fit_b[1]) >= p["min_facades"]
    if not use_b and fit_o is None:
        out["reasons"].append("only %d facade cells (< %d) and no orthophoto" % (len(fit_b[1]), p["min_facades"]))
        return out
    sc, P, mem, seg = fit_b if use_b else fit_o       # scorer, points, (points, sessions) membership, bootstrap segment
    what, min_n, min_s = ("facade cells", p["min_facades"], p["min_session_facades"]) if use_b else \
        ("open-sky points", p["min_points"], p["min_session_points"])
    out["method"] = ("facade cells of the map on the aerial-LiDAR building outlines" if use_b else
                     "orthophoto path contrast of the open-sky trajectory points") + \
        " (shift + yaw grid search) + DTM ground height"
    out["points"] = {name: int(mem[:, s].sum()) for s, (name, _) in enumerate(trajs)}
    if len(P) == 0:
        out["reasons"].append("no trajectory point inside the orthophoto")
        return out
    main = comps[int(np.argmax([mem[:, cs].any(1).sum() for cs in comps]))]
    mm = mem[:, main].any(1)
    Pm, segm = P[mm], seg[mm]
    if len(Pm) < min_n:
        out["reasons"].append("only %d %s in the main component (< %d)" % (len(Pm), what, min_n))
        return out
    c = Pm[:, :2].mean(0)
    yaws = [math.radians(v) for v in np.arange(-p["yaw_range_deg"], p["yaw_range_deg"] + 1e-9, p["yaw_step_deg"])]
    best_yaw, G, table = _fit(sc, Pm, c, p, yaws)
    best0, G0, table0 = _fit(sc, Pm, c, p, [0.0])
    # bootstrap of the joint estimate (shift and yaw): significance of the yaw, sigma
    nb = int(p["bootstrap"])
    boot = _boot_fit(sc, Pm, segm, c, best_yaw[3], (best_yaw[1], best_yaw[2]), np.arange(-0.5, 0.51, 0.125), nb, 3.0, 0.25)
    sd = boot.std(0) if len(boot) > 1 else np.zeros(3)
    yaw_sig = abs(best_yaw[3]) > 2 * sd[2] and len(boot) > 1
    best, Gb, tb = (best_yaw, G, table[min(table, key=lambda y: abs(y - best_yaw[3]))]) if yaw_sig else \
        (best0, G0, table0[0.0])
    s0 = float(sc.scores(Pm, 0.0, c, np.zeros((1, 2)))[0])
    comp, far_any = _competing_peak(Gb, tb, (best[1], best[2]), p["peak_far_m"], p["search_step_m"])
    ratio = best[0] / comp if comp > 0 else float("inf")
    ratio_any = best[0] / far_any if far_any > 0 else float("inf")
    # per session: own translation estimate at the yaw of T
    per = {}
    for s, (name, _) in enumerate(trajs):
        m = mem[:, s]
        if m.sum() < min_s:
            continue
        v, dx, dy = _local(sc, P[m], c, best[3], (best[1], best[2]))
        per[name] = {"points": int(m.sum()), "dx_m": round(dx, 2), "dy_m": round(dy, 2), "score": round(v, 3),
                     "score_at_T": round(float(sc.scores(P[m], best[3], c, np.array([[best[1], best[2]]]))[0]), 3),
                     "dist_to_T_m": round(math.hypot(dx - best[1], dy - best[2]), 2), "main_component": bool(s in main)}
    # other components: their own translation estimate (not linked by loops to the main one)
    comp_rep = []
    for cs in comps:
        m = mem[:, cs].any(1)
        rec = {"sessions": [trajs[s][0] for s in cs], "points": int(m.sum()), "main": cs == main}
        if cs != main and m.sum() >= min_s:
            v, dx, dy = _local(sc, P[m], c, best[3], (best[1], best[2]), span=6.0)
            rec.update({"dx_m": round(dx, 2), "dy_m": round(dy, 2), "score": round(v, 3),
                        "dist_to_T_m": round(math.hypot(dx - best[1], dy - best[2]), 2),
                        "dz_m": _vertical_check(ref, enu, mu, np.concatenate([sky[s] for s in cs]), (v, dx, dy, best[3]),
                                                c).get("dz_m")})
        comp_rep.append(rec)
    ortho = None
    if use_b and fit_o is not None:                   # cross-check only: weak along the dominant path direction
        so, Po = fit_o[0], fit_o[1][fit_o[2][:, main].any(1)]
        if len(Po) >= p["min_points"]:
            v, dx, dy = _local(so, Po, c, best[3], (best[1], best[2]), span=6.0)
            ortho = {"points": int(len(Po)), "dx_m": round(dx, 2), "dy_m": round(dy, 2), "score": round(v, 3),
                     "dist_to_T_m": round(math.hypot(dx - best[1], dy - best[2]), 2)}
    dz = _vertical_check(ref, enu, mu, np.concatenate([sky[s] for s in main]), best, c)
    yaw = best[3]
    R = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    T = np.eye(4)
    T[:2, :2] = R
    T[:2, 3] = c + np.array([best[1], best[2]]) - R @ c
    T[2, 3] = dz["dz_m"] if dz.get("n", 0) >= 100 else 0.0
    out.update({
        "matrix": T.tolist(), "dx_m": round(best[1], 2), "dy_m": round(best[2], 2), "dz_m": round(float(T[2, 3]), 2),
        "yaw_deg": round(math.degrees(yaw), 3), "center_xy": [round(float(v), 2) for v in c],
        "sigma": {"e_m": round(max(p["sigma_floor_m"], float(sd[0])), 2),
                  "n_m": round(max(p["sigma_floor_m"], float(sd[1])), 2),
                  "u_m": dz.get("sigma_m"), "yaw_deg": round(max(0.05, math.degrees(float(sd[2]))), 3)},
        "checks": {"points_main_component": int(len(Pm)), "score": round(best[0], 3), "score_at_identity": round(s0, 3),
                   "best_far": round(far_any, 3), "peak_ratio": round(ratio_any, 3),
                   "competing_local_max": round(comp, 3), "peak_ratio_vs_competing_max": round(ratio, 3),
                   "yaw_fit_deg": round(math.degrees(best_yaw[3]), 3), "yaw_bootstrap_sd_deg": round(math.degrees(
                       float(sd[2])), 3), "yaw_significant": bool(yaw_sig),
                   "fit_with_yaw": [round(best_yaw[1], 2), round(best_yaw[2], 2), round(best_yaw[0], 3)],
                   "bootstrap_sd_m": [round(float(v), 2) for v in sd[:2]], "per_session": per, "components": comp_rep,
                   "orthophoto": ortho, "vertical": dz}})
    if ratio_any < p["min_peak_ratio"]:
        out["reasons"].append("weak peak: best score %.3f vs %.3f more than %g m away (ratio %.3f < %.2f)" % (
            best[0], far_any, p["peak_far_m"], ratio_any, p["min_peak_ratio"]))
    bad = {n: v["dist_to_T_m"] for n, v in per.items() if v["main_component"]
           and v["dist_to_T_m"] > p["max_session_disagreement_m"]}
    if bad:
        out["reasons"].append("sessions disagree with the joint estimate by more than %g m: %s" % (
            p["max_session_disagreement_m"], bad))
    out["accepted"] = not out["reasons"]
    if p["accept"] == "force" and not out["accepted"]:
        out["accepted"], out["forced"] = True, True
    elif p["accept"] == "never":
        out["accepted"] = False
        out["reasons"].append("anchoring.accept = never")
    log("  anchoring: T_etrs89_map shift (%.2f, %.2f, %.2f) m, yaw %.2f deg (%s), score %.3f (identity %.3f, peak "
        "ratio %.3f), %d points, %s%s" % (best[1], best[2], T[2, 3], math.degrees(yaw), "fitted" if yaw_sig else
                                          "not significant: 0", best[0], s0, ratio_any, len(Pm),
                                          "accepted" if out["accepted"] else "NOT accepted",
                                          "" if out["accepted"] else ": " + "; ".join(out["reasons"])))
    return out


def _vertical_check(ref, enu, mu, Pm, best, c):
    if not ref.has_dtm:
        return {"n": 0}
    yaw = best[3]
    cs, sn = math.cos(yaw), math.sin(yaw)
    q = Pm[:, :2] - c
    x = cs * q[:, 0] - sn * q[:, 1] + c[0] + best[1]
    y = sn * q[:, 0] + cs * q[:, 1] + c[1] + best[2]
    E, N = mu.map_to_utm(x, y)
    H, good = ref.dtm_height(E, N)
    _, _, h_map = enu.to_geodetic(np.c_[x, y, Pm[:, 2]])
    d = (H + ref.geoid_undulation_m - h_map)[good]
    if len(d) < 20:
        return {"n": int(len(d))}
    med = float(np.median(d))
    return {"n": int(len(d)), "dz_m": round(med, 3), "iqr_m": [round(float(np.percentile(d, q)), 3) for q in (25, 75)],
            "sigma_m": round(max(0.15, 1.4826 * float(np.median(np.abs(d - med))) / math.sqrt(max(1, len(d) / 100))), 3),
            "note": "DTM + geoid N - map ground (base_link - base_height) under the open-sky points: true = map + dz"}
