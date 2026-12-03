"""Builder-side view of a map_session/1 session: keyframe poses, scans (LRU cache), gravity, GNSS observations."""
import collections
import hashlib
import os
import sys

import numpy as np

try:
    from map_session_logger.session_format import Session
except ImportError:  # plain-Python use from the repo (no catkin): the logger package sits next to this one
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "map_session_logger", "src"))
    from map_session_logger.session_format import Session

from map_session_logger import geometry as geo  # noqa: E402
from map_session_logger.geometry import inv, transform  # noqa: E402


class LRU(object):
    def __init__(self, capacity):
        self.capacity = int(capacity)
        self.d = collections.OrderedDict()
        self.size = 0

    def get(self, k):
        v = self.d.get(k)
        if v is not None:
            self.d.move_to_end(k)
        return v

    def put(self, k, v, size):
        if k in self.d:
            return
        self.d[k] = (v, size)
        self.size += size
        while self.size > self.capacity and len(self.d) > 1:
            _, (_, s) = self.d.popitem(last=False)
            self.size -= s


GnssObs = collections.namedtuple("GnssObs", "kf t enu sigma lever_kf status group")
GnssObs.__new__.__defaults__ = (None,)
"""One GNSS observation attached to keyframe kf: enu (3,) antenna position in the map frame, sigma (3,), lever_kf
(3,) antenna position at the fix time expressed in the keyframe's scan frame (odometry-compensated lever arm), group:
label of the GNSS bias group of the fix ("std", "rtk0", "rtk1", ...; see gnss_groups) or None."""


def rtk_segments(t, E, A, hop_m=0.3, hop_rel=0.01, gap_s=120.0):
    """Segment index per RTK fix: a new segment starts where the fix moves differently from the antenna (odometry)
    between consecutive fixes by more than hop_m + hop_rel x the distance driven (a jump of the RTK solution: wrong
    ambiguities / a new base reference; the 2024 O2 run has "fixed" fixes jumping 2-4 m), or after a gap > gap_s.
    t (N,), E (N, 3) fixes in the map frame, A (N, 3) antenna positions in the session odometry frame (the yaw between
    the two frames is estimated from the displacement directions). Returns (segment (N,) int, jumps list)."""
    n = len(t)
    seg = np.zeros(n, int)
    if n < 2:
        return seg, []
    dE, dA = np.diff(E[:, :2], axis=0), np.diff(A[:, :2], axis=0)
    la = np.linalg.norm(dA, axis=1)
    mov = (la > 0.2) & (np.linalg.norm(dE, axis=1) > 0.2)
    if mov.sum() >= 3:
        ang = np.arctan2(dE[mov, 1], dE[mov, 0]) - np.arctan2(dA[mov, 1], dA[mov, 0])
        yaw = float(np.angle(np.median(np.cos(ang)) + 1j * np.median(np.sin(ang))))
    else:
        yaw = 0.0
    c, s = np.cos(yaw), np.sin(yaw)
    dAr = np.c_[c * dA[:, 0] - s * dA[:, 1], s * dA[:, 0] + c * dA[:, 1]]
    d = np.linalg.norm(dE - dAr, axis=1)
    cut = (d > hop_m + hop_rel * la) | (np.diff(t) > gap_s)
    seg[1:] = np.cumsum(cut)
    jumps = [{"t": round(float(t[i + 1]), 2), "jump_m": round(float(d[i]), 2), "gap_s": round(float(t[i + 1] - t[i]), 1)}
             for i in np.nonzero(cut)[0]]
    return seg, jumps


class SessionData(object):
    _cache = LRU(60e6)  # points, shared by all sessions of a process (~1.2 GB)

    def __init__(self, path):
        self.s = Session(path)
        self.path = self.s.path
        self.name = self.s.name
        self.meta = self.s.meta
        self.n = len(self.s)
        self.stamps = self.s.stamps
        self.T_odom = self.s.poses
        self.path_m = self.s.kf["path_m"]
        acc = np.c_[self.s.kf["acc_x"], self.s.kf["acc_y"], self.s.kf["acc_z"]]
        self.acc = acc
        self.lever = self.s.antenna_in_scan()
        self.odom = self.s.odometry()
        self.rimg_model = self.s.range_image_model()
        self.fingerprint = session_fingerprint(path)
        self.narrow_fov = narrow_fov(self.meta)

    def __repr__(self):
        return "SessionData(%s, %d kf)" % (self.name, self.n)

    # ------------------------------------------------------------- scans
    def scan(self, i):
        key = (self.path, int(i))
        v = self._cache.get(key)
        if v is None:
            d = self.s.load(int(i))
            refl = d.get("reflectivity")
            inten = d.get("intensity")
            n = len(d["xyz"])
            v = (d["xyz"], refl.astype(np.float32) if refl is not None else np.full(n, np.nan, np.float32),
                 inten.astype(np.float32) if inten is not None else np.full(n, np.nan, np.float32), d["rimg"])
            self._cache.put(key, v, n + 1000)
        else:
            v = v[0]
        return v

    def points(self, i):
        return self.scan(i)[0]

    def has_fine(self):
        """The session stores fine voxels in fine-map zones (recorder `fine`)."""
        return bool((self.meta.get("scan") or {}).get("fine"))

    def fine_points(self, i):
        """Fine voxels (float32 (K, 3), scan frame) of keyframe i, or None (outside the zones / not recorded)."""
        if not self.has_fine():
            return None
        key = (self.path, int(i), "fine")
        v = self._cache.get(key)
        if v is not None:
            return v[0]
        names = self.s.array_names(int(i)) if hasattr(self.s, "array_names") else ["fine_xyz"]
        f = None
        if "fine_xyz" in names:
            f = self.s.load(int(i)).get("fine_xyz")
            if f is not None and f.ndim == 2 and f.shape[0] == 3 and f.dtype == np.int16:   # older reader
                f = f.T.astype(np.float32) * np.float32(self.meta["scan"]["fine"].get("xyz_scale_m", 0.005))
        if f is None:
            f = np.zeros((0, 3), np.float32)
        self._cache.put(key, f, len(f) + 100)
        return f

    def covered_fractions(self, cache_dir=None):
        """Per keyframe: share of the range image's informative sectors that see a flat ceiling / roof 2.2-4.6 m
        above the ground (map_session_logger.keyframes.covered_fraction; NaN: not enough view). Cached in
        cache_dir/covered_v1.npz when given."""
        if getattr(self, "_covered", None) is not None:
            return self._covered
        cf = os.path.join(cache_dir, "covered_v1.npz") if cache_dir else None
        if cf and os.path.exists(cf):
            self._covered = np.load(cf)["covered"]
            return self._covered
        from map_session_logger.keyframes import covered_fraction
        up = self.up_body()
        model = self.rimg_model
        out = np.full(self.n, np.nan)
        if model is not None:
            for k in range(self.n):
                img = self.rimg(k)
                if img is not None:
                    out[k] = covered_fraction(img, model, up[k])
        self._covered = out
        if cf:
            os.makedirs(cache_dir, exist_ok=True)
            np.savez_compressed(cf, covered=out)
        return out

    def rimg(self, i):
        return self.scan(i)[3]

    def neighbors_by_path(self, i, radius_m):
        p = self.path_m
        lo = np.searchsorted(p, p[i] - radius_m, side="left")
        hi = np.searchsorted(p, p[i] + radius_m, side="right")
        return np.arange(lo, hi)

    def submap(self, i, radius_m=30.0, path_margin_m=50.0, voxel=0.2, poses=None):
        """The session's stored points within radius_m of keyframe i, in keyframe i's scan frame.

        Sessions store each voxel where it was first seen (novelty filter), often far ahead of the place, so the
        submap gathers the keyframes within +-(radius + path_margin) metres of path and keeps the points that fall
        within the radius; per voxel the closest (most accurate) observation is kept. Relative poses come from
        `poses` (default: the session odometry, accurate over these distances)."""
        P = self.T_odom if poses is None else poses
        Ti_inv = inv(P[i])
        pts_all, rng_all = [], []
        for k in self.neighbors_by_path(i, radius_m + path_margin_m):
            pts = self.points(k)
            if len(pts) == 0:
                continue
            pts = pts.astype(np.float64)
            Trel = Ti_inv @ P[k]
            # cheap rejection: keyframe farther than radius + its max point range
            q = transform(Trel, pts)
            m = np.einsum("ij,ij->i", q, q) <= radius_m * radius_m
            if not m.any():
                continue
            pts_all.append(q[m])
            rng_all.append(np.linalg.norm(pts[m], axis=1))
        if not pts_all:
            return np.zeros((0, 3))
        Q, R = np.concatenate(pts_all), np.concatenate(rng_all)
        if voxel:
            keys = geo.pack_voxel_keys(Q, voxel)
            o = np.lexsort((R, keys))
            first = np.ones(len(o), bool)
            first[1:] = keys[o][1:] != keys[o][:-1]
            Q = Q[o[first]]
        return Q

    # ------------------------------------------------------------- gravity / GNSS
    def accel_bias(self, min_keyframes=50):
        """Horizontal accelerometer bias (body frame, m/s^2) estimated against the odometry: a_k = R_k^T g + b with
        g (odometry frame) and b = (bx, by, 0) constant. The heading changes of a run separate the two; b_z is not
        observable (it trades off with |g|). The Ouster IMU of 2026-11-30 shows b ~ (0.25, 0.01) m/s^2 (1.4 deg) in all
        four sessions, while the odometry frames are level within 0.3 deg; uncorrected, the per-keyframe gravity priors
        pitch every keyframe by 1.4 deg and the graph integrates it into tens of metres of height."""
        if getattr(self, "_bias", None) is not None:
            return self._bias
        A = self.acc
        ok = np.all(np.isfinite(A), axis=1) & (np.abs(np.linalg.norm(A, axis=1) - 9.81) < 2.0)
        self._bias = np.zeros(3)
        if ok.sum() >= min_keyframes:
            Rt = np.swapaxes(self.T_odom[ok, :3, :3], 1, 2)
            M = np.zeros((3 * ok.sum(), 5))
            M[:, :3] = Rt.reshape(-1, 3)
            M[:, 3:] = np.tile(np.eye(3)[:, :2], (int(ok.sum()), 1))
            x = np.linalg.lstsq(M, A[ok].reshape(-1), rcond=None)[0]
            # the yaw diversity must make b observable; otherwise keep 0
            if np.linalg.cond(M) < 1e3:
                self._bias = np.r_[x[3:], 0.0]
        return self._bias

    def up_body(self, correct_bias=True):
        """Unit 'up' vectors (N, 3) in the scan frame from the mean accelerometer, bias-corrected (NaN where missing)."""
        A = self.acc - (self.accel_bias() if correct_bias else 0.0)
        n = np.linalg.norm(A, axis=1, keepdims=True)
        with np.errstate(invalid="ignore", divide="ignore"):
            u = A / n
        bad = ~np.isfinite(n[:, 0]) | (np.abs(n[:, 0] - 9.81) > 2.0)
        u[bad] = np.nan
        return u

    def antenna_height_m(self, base_height_m=0.074):
        """GNSS antenna height above the ground: antenna in base_link + base_link above the ground."""
        a = transform(self.s.T_base_scan(), self.lever[None])[0]
        return float(a[2] + base_height_m)

    def gnss_groups(self, enu, rtk_status_min=2, rtk_max_sigma=0.05, hop_m=0.3, hop_rel=0.01, gap_s=120.0):
        """GNSS bias group of every usable fix (order of gnss_fixes): "std" (no RTK: autonomous / SBAS / float, one
        bias for the session) or "rtk<k>" (RTK fixed: status >= rtk_status_min and horizontal sigma <= rtk_max_sigma;
        segment k of rtk_segments: each jump of the RTK solution starts a new bias). Returns (labels (M,) object,
        info dict)."""
        t, E, S, st = self.gnss_fixes(enu)
        lab = np.array(["std"] * len(t), dtype=object)
        rtk = (st >= rtk_status_min) & (np.sqrt(S[:, 0] * S[:, 1]) <= rtk_max_sigma) if len(t) else np.zeros(0, bool)
        info = {"fixes": int(len(t)), "rtk_fixes": int(rtk.sum()), "rtk_jumps": []}
        idx = np.nonzero(rtk)[0]
        if len(idx):
            Tf, ok = self.odom.interpolate(t[idx], max_gap=1.0)
            A = np.einsum("nij,j->ni", Tf[:, :3, :3], self.lever) + Tf[:, :3, 3]
            seg = np.zeros(len(idx), int)
            if ok.sum() >= 2:
                sv, jumps = rtk_segments(t[idx][ok], E[idx][ok], A[ok], hop_m, hop_rel, gap_s)
                seg[ok] = sv
                # fixes without odometry inherit the segment of the previous one
                last = 0
                for i in range(len(idx)):
                    if ok[i]:
                        last = seg[i]
                    else:
                        seg[i] = last
                info["rtk_jumps"] = jumps
            for i, k in enumerate(idx):
                lab[k] = "rtk%d" % seg[i]
        return lab, info

    def gnss_fixes(self, enu, min_status=0):
        """All usable fixes: (t, enu (M,3), sigma (M,3), status)."""
        g = self.s.gnss()
        if len(g.get("stamp", [])) == 0:
            return np.zeros(0), np.zeros((0, 3)), np.zeros((0, 3)), np.zeros(0)
        ok = (g["status"] >= min_status) & np.isfinite(g["lat"]) & np.isfinite(g["lon"]) & np.isfinite(g["alt"])
        ve, vn, vu = g["c0"], g["c4"], g["c8"]
        ok &= np.isfinite(ve) & (ve > 0)
        t = g["stamp"][ok]
        E = enu.to_enu(g["lat"][ok], g["lon"][ok], g["alt"][ok])
        se, sn = np.sqrt(ve[ok]), np.sqrt(np.where(np.isfinite(vn[ok]) & (vn[ok] > 0), vn[ok], ve[ok]))
        su = np.where(np.isfinite(vu[ok]) & (vu[ok] > 0), np.sqrt(np.abs(vu[ok])), 2 * np.maximum(se, sn))
        return t, E, np.c_[se, sn, su], g["status"][ok]

    def gnss_observations(self, enu, min_dt=5.0, still_dt=30.0, still_dist=1.0, max_kf_dt=5.0, sigma_floor=1.0,
                          sigma_scale=1.0, covered=None, covered_inflate=0.0, covered_ignore=None, groups=None,
                          rtk_sigma_floor=None):
        """Decimated GNSS observations attached to keyframes (fixes are time-correlated: at most one per min_dt
        seconds, and one per still_dt while the robot does not move). covered: optional per-keyframe covered
        fraction (covered_fractions()): fixes at keyframes with covered >= covered_ignore are dropped, the others'
        sigma is scaled by 1 + covered_inflate * covered (roofs: multipath). groups: labels of gnss_groups (stored in
        the observations); fixes of "rtk*" groups get rtk_sigma_floor (scalar or per axis E, N, U) instead of
        sigma_floor."""
        t, E, S, st = self.gnss_fixes(enu)
        out = []
        if len(t) == 0 or self.n == 0:
            return out
        Tf, valid = self.odom.interpolate(t, max_gap=1.0)
        last_t, last_p = -1e18, None
        for m in range(len(t)):
            if not valid[m]:
                continue
            p_ant = transform(Tf[m], self.lever[None])[0]
            moved = last_p is None or np.linalg.norm(p_ant - last_p) >= still_dist
            if t[m] - last_t < (min_dt if moved else still_dt):
                continue
            k = int(np.argmin(np.abs(self.stamps - t[m])))
            if abs(self.stamps[k] - t[m]) > max_kf_dt:
                continue
            lever_kf = transform(inv(self.T_odom[k]) @ Tf[m], self.lever[None])[0]
            g = groups[m] if groups is not None else None
            floor = rtk_sigma_floor if (rtk_sigma_floor is not None and g is not None and str(g).startswith("rtk")) \
                else sigma_floor
            sig = np.maximum(S[m] * sigma_scale, floor)     # floor: scalar or (E, N, U)
            if covered is not None and np.isfinite(covered[k]):
                if covered_ignore is not None and covered[k] >= covered_ignore:
                    continue
                sig = sig * (1.0 + covered_inflate * covered[k])
            out.append(GnssObs(k, t[m], E[m], sig, lever_kf, int(st[m]), g))
            last_t, last_p = t[m], p_ant
        return out


def narrow_fov(meta, max_h_deg=180.0):
    """The session's scans cover a narrow horizontal field of view (session.yaml `sensor.lidar_fov_deg` [h, v], e.g.
    the multispectral captures' camera-FOV crops, ~36 x 22 deg): their submaps are swept corridors, not 360-degree
    surroundings (loops.verify uses them as the source against a full-FOV target)."""
    fov = (meta.get("sensor") or {}).get("lidar_fov_deg")
    try:
        return bool(fov) and float(fov[0]) < max_h_deg
    except (TypeError, ValueError, IndexError):
        return False


def session_fingerprint(path):
    """Content hash of a session's index + metadata (identifies the exact input of a map version)."""
    h = hashlib.sha256()
    for f in ("session.yaml", "keyframes.csv"):
        with open(os.path.join(path, f), "rb") as fh:
            h.update(fh.read())
    return h.hexdigest()[:16]
