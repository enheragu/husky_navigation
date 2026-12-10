"""Keyframe policy and per-keyframe products (pure numpy, no ROS): keyframe selection, scan reduction
(range crop + voxel filter + novelty filter), coarse range image, GNSS / IMU / wheel buffers."""
import bisect
import collections
import math

import numpy as np

from .geometry import inv, pack_voxel_keys, rot_angle, transform, voxel_downsample


class KeyframeSelector(object):
    """New keyframe when moved >= min_dist, turned >= min_angle, or max_interval elapsed while moving.

    "Moving" means the pose changed by >= still_dist or >= still_angle since the last keyframe, so a
    stationary robot produces no keyframes however long it waits (odometry jitter is not motion)."""

    def __init__(self, min_dist=1.0, min_angle_deg=10.0, max_interval_s=10.0, still_dist=0.1, still_angle_deg=2.0):
        self.min_dist = float(min_dist)
        self.min_angle = math.radians(min_angle_deg)
        self.max_interval = float(max_interval_s)
        self.still_dist = float(still_dist)
        self.still_angle = math.radians(still_angle_deg)
        self.last_T = None
        self.last_t = None

    def params(self):
        return {"min_dist_m": self.min_dist, "min_angle_deg": round(math.degrees(self.min_angle), 6),
                "max_interval_s": self.max_interval, "still_dist_m": self.still_dist,
                "still_angle_deg": round(math.degrees(self.still_angle), 6)}

    def reason(self, stamp, T):
        """Why this pose would be a keyframe ('first', 'dist', 'angle', 'time') or None."""
        if self.last_T is None:
            return "first"
        if stamp <= self.last_t:
            return None
        d, a = relative_motion(self.last_T, T)
        if d >= self.min_dist:
            return "dist"
        if a >= self.min_angle:
            return "angle"
        if stamp - self.last_t >= self.max_interval and (d >= self.still_dist or a >= self.still_angle):
            return "time"
        return None

    def accept(self, stamp, T):
        self.last_T = np.array(T, dtype=np.float64)
        self.last_t = float(stamp)

    def check(self, stamp, T):
        """reason() + accept() in one call; returns the reason or None."""
        r = self.reason(stamp, T)
        if r is not None:
            self.accept(stamp, T)
        return r


def crop_range(xyz, min_range, max_range, *attrs):
    d = np.linalg.norm(xyz, axis=1)
    m = (d >= min_range) & (d <= max_range) & np.isfinite(d)
    return (xyz[m],) + tuple(a[m] for a in attrs)


class RangeImage(object):
    """Coarse spherical range image of a scan in the scan frame, min range per pixel, sqrt-coded uint8.

    code = round(sqrt(r) * scale) (0 = no return); scale 28 covers 82 m with 0.07 m (at 1 m) .. 0.6 m (at 80 m)
    resolution. Rows go from el_max (row 0) down to el_min. Used by the builder for free-space checks
    (dynamic objects) and place descriptors; it is computed from the FULL deskewed scan, so it keeps the
    visibility information that the novelty filter removes from the stored points."""

    def __init__(self, rows=64, cols=360, el_min_deg=-24.0, el_max_deg=24.0, scale=28.0):
        self.rows, self.cols = int(rows), int(cols)
        self.el_min, self.el_max = math.radians(el_min_deg), math.radians(el_max_deg)
        self.scale = float(scale)
        self.max_range = (255.0 / self.scale) ** 2

    def params(self):
        return {"rows": self.rows, "cols": self.cols, "el_min_deg": round(math.degrees(self.el_min), 6),
                "el_max_deg": round(math.degrees(self.el_max), 6), "scale": self.scale, "code": "sqrt_uint8"}

    @classmethod
    def from_params(cls, p):
        return cls(p["rows"], p["cols"], p["el_min_deg"], p["el_max_deg"], p["scale"])

    def pixel(self, xyz):
        """(N, 3) points in the scan frame -> (row, col, range, valid)."""
        xyz = np.asarray(xyz, dtype=np.float64)
        r = np.linalg.norm(xyz, axis=1)
        az = np.arctan2(xyz[:, 1], xyz[:, 0])
        el = np.arcsin(np.clip(xyz[:, 2] / np.maximum(r, 1e-9), -1.0, 1.0))
        col = np.floor((az + math.pi) / (2 * math.pi) * self.cols).astype(np.int64) % self.cols
        row = np.floor((self.el_max - el) / (self.el_max - self.el_min) * self.rows).astype(np.int64)
        valid = (row >= 0) & (row < self.rows) & (r > 0)
        return row, col, r, valid

    def encode(self, xyz):
        row, col, r, valid = self.pixel(xyz)
        pix, r = row[valid] * self.cols + col[valid], r[valid]
        img = np.full(self.rows * self.cols, np.inf)
        if len(pix):
            o = np.lexsort((r, pix))  # per pixel, the closest return first
            first = np.ones(len(o), bool)
            first[1:] = pix[o][1:] != pix[o][:-1]
            img[pix[o][first]] = r[o][first]
        code = np.where(np.isfinite(img), np.clip(np.round(np.sqrt(np.minimum(img, self.max_range)) * self.scale), 1, 255), 0)
        return code.astype(np.uint8).reshape(self.rows, self.cols)

    def decode(self, code):
        """uint8 image -> float32 ranges in metres (NaN where there was no return)."""
        c = np.asarray(code, dtype=np.float32)
        r = (c / self.scale) ** 2
        r[c == 0] = np.nan
        return r

    def range_tolerance(self, r):
        """Quantisation step of the code at range r (m)."""
        return 2.0 * np.sqrt(np.maximum(r, 0.0)) / self.scale + 1.0 / self.scale ** 2

    def directions(self):
        """Unit vectors (rows, cols, 3) of pixel centres (for back-projection)."""
        el = self.el_max - (np.arange(self.rows) + 0.5) / self.rows * (self.el_max - self.el_min)
        az = (np.arange(self.cols) + 0.5) / self.cols * 2 * math.pi - math.pi
        E, A = np.meshgrid(el, az, indexing="ij")
        return np.stack([np.cos(E) * np.cos(A), np.cos(E) * np.sin(A), np.sin(E)], axis=-1)

    def to_points(self, code):
        """Back-project an encoded image to (M, 3) points (pixel centres) in the scan frame."""
        r = self.decode(code)
        m = np.isfinite(r)
        return (self.directions()[m] * r[m][:, None]).astype(np.float64)


class NoveltyFilter(object):
    """Drops points whose voxel (in the odometry frame) was already stored recently in this session.

    A voxel entry expires after `window_m` metres of travel (the place is stored again on a later pass,
    which keeps both passes for intra-session loop closures), and a voxel is stored again when it is now
    seen from less than `refine_ratio` times the range it was stored from (closer = more accurate).
    window_m <= 0 disables the filter (every keyframe keeps its full voxelised scan)."""

    def __init__(self, voxel=0.2, window_m=30.0, refine_ratio=0.5):
        self.voxel = float(voxel)
        self.window = float(window_m)
        self.refine = float(refine_ratio)
        self.keys = np.zeros(0, np.int64)       # sorted
        self.path = np.zeros(0, np.float64)     # path length when stored
        self.rng = np.zeros(0, np.float32)      # range it was stored from
        self.n_since_purge = 0

    def params(self):
        return {"voxel_m": self.voxel, "window_m": self.window, "refine_ratio": self.refine}

    def enabled(self):
        return self.window > 0

    def filter(self, T_odom_scan, xyz_scan, path_m):
        """Boolean mask of the points to store; updates the internal map."""
        n = len(xyz_scan)
        if not self.enabled() or n == 0:
            return np.ones(n, bool)
        rng = np.linalg.norm(xyz_scan, axis=1).astype(np.float32)
        keys = pack_voxel_keys(transform(T_odom_scan, xyz_scan), self.voxel)
        # one candidate per voxel: the closest point of this scan
        order = np.lexsort((rng, keys))
        first = np.ones(n, bool)
        first[1:] = keys[order][1:] != keys[order][:-1]
        cand = order[first]
        ck = keys[cand]
        found = np.zeros(len(ck), bool)
        stale = np.zeros(len(ck), bool)
        closer = np.zeros(len(ck), bool)
        pos_c = np.zeros(len(ck), np.int64)
        if len(self.keys):
            pos_c = np.minimum(np.searchsorted(self.keys, ck), len(self.keys) - 1)
            found = self.keys[pos_c] == ck
            stale = found & (path_m - self.path[pos_c] > self.window)
            closer = found & (rng[cand] < self.refine * self.rng[pos_c])
        store = ~found | stale | closer
        upd = found & store
        self.path[pos_c[upd]] = path_m
        self.rng[pos_c[upd]] = rng[cand[upd]]
        new = ~found
        if new.any():
            allk = np.concatenate([self.keys, ck[new]])
            o = np.argsort(allk, kind="stable")
            self.keys = allk[o]
            self.path = np.concatenate([self.path, np.full(int(new.sum()), float(path_m))])[o]
            self.rng = np.concatenate([self.rng, rng[cand[new]]])[o]
        self.n_since_purge += 1
        if self.n_since_purge >= 20:
            keep = path_m - self.path <= self.window
            self.keys, self.path, self.rng = self.keys[keep], self.path[keep], self.rng[keep]
            self.n_since_purge = 0
        mask = np.zeros(n, bool)
        mask[cand[store]] = True
        return mask


class ScanQueue(object):
    """Scans waiting for the odometry that covers them: FAST-LIO answers a scan late, by several scans on a busy CPU.
    add() them in time order; take() returns the oldest one the odometry has reached. Beyond max_scans the oldest is
    dropped and counted in `lost`."""

    def __init__(self, max_scans=20):
        self.max_scans = int(max_scans)
        self.q = collections.deque()
        self.lost = 0

    def __len__(self):
        return len(self.q)

    def add(self, t_end, scan):
        self.q.append((float(t_end), scan))
        if len(self.q) > self.max_scans:
            self.q.popleft()
            self.lost += 1

    def take(self, t_odom):
        """(t_end, scan), or None while the odometry (its last stamp, None before the first) has not reached any."""
        return self.q.popleft() if self.q and t_odom is not None and self.q[0][0] <= t_odom else None


class TimeBuffer(object):
    """Bounded time-sorted buffer of (stamp, value) with nearest / window queries."""

    def __init__(self, max_age_s=120.0):
        self.max_age = float(max_age_s)
        self.t = []
        self.v = []

    def add(self, stamp, value):
        stamp = float(stamp)
        if self.t and stamp < self.t[-1]:
            i = bisect.bisect_right(self.t, stamp)
            self.t.insert(i, stamp)
            self.v.insert(i, value)
        else:
            self.t.append(stamp)
            self.v.append(value)
        cut = bisect.bisect_left(self.t, self.t[-1] - self.max_age)
        if cut > 0:
            del self.t[:cut]
            del self.v[:cut]

    def __len__(self):
        return len(self.t)

    def last_stamp(self):
        return self.t[-1] if self.t else None

    def nearest(self, stamp, max_dt):
        if not self.t:
            return None
        i = bisect.bisect_left(self.t, stamp)
        best = None
        for j in (i - 1, i):
            if 0 <= j < len(self.t) and abs(self.t[j] - stamp) <= max_dt:
                if best is None or abs(self.t[j] - stamp) < abs(self.t[best] - stamp):
                    best = j
        return None if best is None else (self.t[best], self.v[best])

    def window(self, t0, t1):
        i, j = bisect.bisect_left(self.t, t0), bisect.bisect_right(self.t, t1)
        return self.t[i:j], self.v[i:j]


GnssFix = collections.namedtuple("GnssFix", "stamp recv_stamp status service lat lon alt cov cov_type")
"""One NavSatFix: cov is the 9-element row-major ENU position covariance [m^2]; status as NavSatStatus
(-1 no fix, 0 fix, 1 SBAS, 2 GBAS/RTK); cov_type as NavSatFix (0 unknown .. 3 known)."""


def mean_accel(buf, stamp, window_s=1.0, min_samples=3):
    """Mean accelerometer vector over [stamp - window, stamp] from a TimeBuffer of (3,) arrays, or None."""
    _, vals = buf.window(stamp - window_s, stamp + 0.02)
    if len(vals) < min_samples:
        return None
    return np.mean(np.asarray(vals, dtype=np.float64), axis=0)


def reduce_scan(xyz, attrs, min_range, max_range, voxel):
    """Range crop + centroid voxel filter of a deskewed scan (scan frame).
    attrs: dict name -> (N,) values averaged per voxel. Returns (xyz, attrs, counts)."""
    names = sorted(attrs)
    out = crop_range(np.asarray(xyz, dtype=np.float64), min_range, max_range, *[np.asarray(attrs[k]) for k in names])
    return voxel_downsample(out[0], voxel, dict(zip(names, out[1:])))


def relative_motion(T_a, T_b):
    """Distance [m] and angle [rad] between two poses."""
    D = inv(T_a) @ T_b
    return float(np.linalg.norm(D[:3, 3])), float(rot_angle(D[:3, :3]))


COVERED_DEFAULTS = {
    "el_min_deg": 8.0,         # upward pixels (levelled elevation) used
    "h_min_m": 1.2,            # ceiling / roof height above the sensor (sensor ~0.96 m above the ground):
    "h_max_m": 3.6,            # 2.2-4.6 m above the ground
    "d_max_m": 12.0,           # horizontal distance of the ceiling points considered
    "sectors": 36,             # azimuth sectors (10 deg)
    "min_points": 5,           # a sector sees a ceiling if >= min_points candidates lie within +-flat_tol of the
    "flat_tol_m": 0.12,        # sector's most common height (0.1 m bins), they are >= flat_frac of its candidates
    "flat_frac": 0.35,         # and span >= span_m horizontally (a horizontal surface seen at several elevations;
    "span_m": 2.0,             # a wall gives one height per elevation)
    "block_d_m": 6.0,          # columns whose top pixels see a vertical surface (same horizontal distance over
    "block_dd_m": 0.25,        # block_el_deg of elevation, within block_dd_m) closer than block_d_m look at a wall,
    "block_el_deg": 4.0,       # not at the ceiling; sectors with most columns blocked are left out of the fraction
}


def covered_fraction(code, model, up=None, params=None):
    """Fraction of the informative azimuth sectors of a keyframe's range image that see a flat overhead surface
    (ceiling / roof underside) 2.2-4.6 m above the ground; NaN if fewer than 3 sectors are informative.

    The OS1-128 sees up to +22.5 deg only: a ceiling is seen 5-15 m away, so in a corridor only the sectors along it
    see it while the side sectors are blocked by the near walls (they are left out). Tree canopy returns at scattered
    heights (not flat), open sky does not return (informative, not covered). up: unit 'up' vector in the scan frame
    (accelerometer; default +z)."""
    p = dict(COVERED_DEFAULTS)
    p.update(params or {})
    r = model.decode(code)
    D = model.directions()
    u = np.array([0.0, 0.0, 1.0]) if up is None or not np.all(np.isfinite(up)) else np.asarray(up, float) / np.linalg.norm(up)
    sin_el = np.clip(D @ u, -1.0, 1.0)
    ok = np.isfinite(r)
    h = np.where(ok, r * sin_el, np.nan)
    d = np.where(ok, r * np.sqrt(np.maximum(1.0 - sin_el ** 2, 0.0)), np.nan)
    up_px = sin_el >= np.sin(np.radians(p["el_min_deg"]))
    cols = model.cols
    sec = (np.arange(cols) * int(p["sectors"]) // cols)
    S = int(p["sectors"])
    n_inf = n_cov = 0
    with np.errstate(invalid="ignore"):
        cand = up_px & ok & (h >= p["h_min_m"]) & (h <= p["h_max_m"]) & (d <= p["d_max_m"])
        # top pixels per column on a vertical surface (a wall next to the robot): no view of a ceiling there
        top = np.argmax(sin_el, axis=0)
        el_top = np.degrees(np.arcsin(sin_el[top, np.arange(cols)]))
        low = np.argmin(np.abs(np.degrees(np.arcsin(sin_el)) - (el_top - p["block_el_deg"])[None]), axis=0)
        d0, d1 = d[top, np.arange(cols)], d[low, np.arange(cols)]
        blocked_col = np.isfinite(d0) & np.isfinite(d1) & (np.abs(d0 - d1) < p["block_dd_m"]) & (d0 < p["block_d_m"])
    for s in range(S):
        cm = sec == s
        if blocked_col[cm].mean() > 0.5:
            continue
        n_inf += 1
        cs = cand[:, cm]
        hv, dv = h[:, cm][cs], d[:, cm][cs]
        if len(hv) < p["min_points"]:
            continue
        hist = np.bincount(np.floor((hv - p["h_min_m"]) / 0.1).astype(np.int64))
        mode = p["h_min_m"] + (np.argmax(hist) + 0.5) * 0.1
        sel = np.abs(hv - mode) <= p["flat_tol_m"]
        if sel.sum() >= p["min_points"] and sel.mean() >= p["flat_frac"] and np.ptp(dv[sel]) >= p["span_m"]:
            n_cov += 1
    return float(n_cov) / n_inf if n_inf >= 3 else float("nan")
