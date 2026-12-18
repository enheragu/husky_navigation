"""Live local traversability layer (ROS-free; Python 3.8+): Ouster scans -> rolling 2.5D window around the robot ->
lethal / free cells for costmap_2d.

The scans are deskewed and placed in the FAST-LIO world frame (`camera_init`: 6-DoF, locally drift-free) by the caller
(see `deskew_scan`). They are accumulated in a voxel memory (0.2 m columns = the products' grid, 5 cm slices: point
count, z sum, scans that hit the voxel). Every update, the memory inside a square window around the robot goes through
the same ROS-free cores as the map products: `umh_map_builder.elevation.elevation_layers` (ground traced from the
robot's own footprint, body band = obstacles, overhang above the robot height) and
`umh_map_builder.traversability.classify` (obstacle, step, slope, roughness), plus a negative-obstacle rule (ledges).

Moving objects: each new scan removes the voxels it sees *through* (its range image: no pixel of the 3x3 neighbourhood
returned at or before the voxel and some returned behind it; the map builder's dynamic-object test), so a person who
walked away disappears after two scans, while obstacles that are no longer visible (low objects inside the sensor's near
blind zone, objects behind others) stay in memory.

Outputs (world frame): lethal cells (sub-sampled for finer costmaps) for an ObstacleLayer marking source, free cells
for its clearing (ray-trace) source, and the class grid (nav_msgs/OccupancyGrid values)."""
import numpy as np

from map_session_logger.geometry import inv, matrix_to_tq, pose_matrix, slerp, transform
from umh_map_builder import elevation as E
from umh_map_builder import traversability as T

LIVE_DEFAULTS = {
    # scan filtering (sensor / base_link frames)
    "min_range_m": 0.5,
    "max_range_m": 20.0,       # stored points; farther returns are used by the visibility test only
    "self_box": [-0.70, 0.62, -0.42, 0.42, -0.40, 1.30],   # base_link x0 x1 y0 y1 z0 z1: robot + mast + rig hits
    # memory
    "res_m": 0.2,              # grid = voxel columns (same lattice as the map products)
    "vox_z_m": 0.05,           # voxel slice height
    "window_m": 24.0,          # side of the square window classified around the robot
    "memory_margin_m": 4.0,    # voxels farther than window/2 + margin from the robot are forgotten
    "keep_s": 300.0,           # voxels not hit for this long are forgotten
    # visibility clearing (moving objects)
    "clear_enable": True,
    "clear_margin_m": 0.3,     # a return counts as "behind" the voxel beyond this ...
    "clear_margin_rel": 0.02,  # ... or this fraction of its range
    "clear_min_h_m": 0.08,     # only voxels this high above the last ground are tested (not the ground itself)
    "clear_max_dist_m": 20.0,
    "clear_misses": 2,         # seen-through in this many scans (no hit in between) -> removed
    "clear_min_rays": 3,       # of the 9 neighbouring pixels, at least this many must return behind the voxel
    "az_bins": 256,            # range-image columns (>= 2 scan columns per bin: no empty pixels between columns)
    # ground hint = robot footprint (it stands on the ground)
    "base_height_m": 0.132,    # base_link above the ground (URDF); the offset to the scanned ground is calibrated
    "footprint_m": [0.99, 0.67],
    "hint_margin_m": 0.1,
    "hint_path_m": 15.0,       # footprint sweep along the last metres of the trajectory
    "blind_hint_m": 2.6,       # virtual ground hints on the base plane within this radius (sensor ground blind zone)
    # negative obstacles (ledges, stairs down, the far side of a high curb): a return that lies drop_min_m below the
    # last OBSERVED ground cell its ray passed over, with only unobserved cells in between, marks the drop_band_m of
    # unobserved cells right after that ground as lethal (the ray went over an edge). A ray that went below observed
    # ground (a mirror image under a polished floor) is ignored.
    "drop_enable": True,
    "drop_min_m": 0.25,
    "drop_max_dist_m": 6.0,    # edges farther from the robot are not marked (mirror floors at grazing angles)
    "drop_band_m": 0.4,
    "drop_min_rays": 2,        # rays per cell (accumulated over drop_keep_s)
    "drop_keep_s": 5.0,
    "drop_skip_indoor": True,  # no drop marks while the robot is under a ceiling (overhang < indoor_ceiling_m)
    "indoor_ceiling_m": 5.0,
    "drop_max_candidates": 4000,
    # output
    "lethal_subsample": 2,     # points per lethal cell side (2 -> 4 points at +-res/4: covers a 0.1 m costmap)
    "elevation": {},           # overrides of umh_map_builder.elevation.ELEVATION_DEFAULTS
    "traversability": {},      # overrides of umh_map_builder.traversability.TRAV_DEFAULTS
    # close-range surface rule online (surface v2): per scan the ground cells at 2.5-6 m (range-normalised
    # reflectivity, ring texture: map_session_logger.surface.scan_cells, the session logger's code), medians in the
    # window, then traversability's absolute close-range tests (unpaved = lethal); no growth, no uncertain cost
    "surface_close": False,
    "surface_every": 2,        # every n-th processed scan feeds the surface cells (5 Hz scans -> 2.5 Hz)
    "surface": {},             # overrides of map_session_logger.surface.SURFACE_DEFAULTS
    # fine near zone (nav_bringup.near_cloud): 5 cm voxels of the body band within near_radius_m of the robot, with the
    # returns from near_min_range_m on; same memory and visibility clearing as the 0.2 m voxels
    "near_enable": True,
    "near_radius_m": 5.0,
    "near_res_m": 0.05,
    "near_band_m": [0.10, 1.25],   # over the floor
    "near_min_range_m": 0.3,       # the sensor returns from 0.3 m (parked in its gap: the wall behind at 0.52 m)
    "near_self_box": [-0.515, 0.515, -0.355, 0.355],   # base_link x0 x1 y0 y1, all heights: the footprint + 2 cm.
                                   # The body itself returns nothing (no return within 1 m driving outdoors), so the
                                   # points there are of something the robot stands under
    "near_every": 2,               # every n-th scan adds its points to the near voxels (5 Hz scans -> 2.5 Hz); every
                                   # scan tests them for visibility (with every 2nd, the lowest voxels of a person who
                                   # left 2 m ahead fell below the lowest beam before their second miss)
    "near_min_scans": 2,           # a voxel is published once this many scans hit it (single-scan noise, mixed pixels)
    "near_clear_margin_m": 0.1,    # visibility clearing: a return counts as behind the voxel beyond this (0.3 m for
                                   # the 0.2 m voxels: someone who stood that close to a wall would stay)
}
LIVE_SURFACE_TRAV = {"surface_enable": True, "surface_close_enable": True, "surface_close_absolute_only": True,
                     "nonpaved_lethal": True, "cost_surface_uncertain": 0.0}
# live-scan overrides of the product cores (raw points, not 0.2 m map voxels)
LIVE_ELEVATION = {"trace_hint_calibrate_m": 0.15, "fill_max_m": 1.0,
                  "ground_merge_m": 0.08}   # raw points: a curb face in a cell must not lift its ground level
LIVE_TRAV = {
    "surface_enable": False,        # ground cover is the static map's job (non-paved is lethal there)
    "nonpaved_lethal": False,
    "obstacle_min_m": 0.15,
    "obstacle_min_weight": 3.0,     # raw points in the body band of the cell
    "obstacle_single_min_m": 0.30,  # a single 5 cm slice counts from this height (else >= 2 slices)
    "cost_not_driven": 0.0,
}
R_DROP = 2048
OCC_FREE, OCC_LETHAL, OCC_UNKNOWN = 0, 100, -1

_KB = 21
_KOFF = 1 << (_KB - 1)
_KMASK = (1 << _KB) - 1


def merged(params):
    p = dict(LIVE_DEFAULTS)
    for k, v in (params or {}).items():
        if isinstance(v, dict) and isinstance(p.get(k), dict):
            d = dict(p[k])
            d.update(v)
            p[k] = d
        else:
            p[k] = v
    return p


def interp_poses(T0, T1, s):
    """SE(3) interpolation between T0 and T1 at fractions s (M,) -> (M, 4, 4)."""
    t0, q0 = matrix_to_tq(T0[None])
    t1, q1 = matrix_to_tq(T1[None])
    s = np.asarray(s, float)
    q = slerp(np.repeat(q0, len(s), 0), np.repeat(q1, len(s), 0), s)
    return pose_matrix(t0 + s[:, None] * (t1 - t0), q)


def deskew_scan(xyz, col, t_col, T0, T1, t0, t1):
    """Deskew an organized scan into the world frame: column c measured at t_col[c] (s) with the sensor pose
    interpolated between T0 (time t0) and T1 (time t1) (world <- sensor). xyz (N, 3) sensor frame, col (N,) column
    index of each point. Returns world points (N, 3)."""
    s = np.clip((np.asarray(t_col, float) - t0) / max(t1 - t0, 1e-6), -0.5, 1.5)
    Tc = interp_poses(T0, T1, s)
    R = Tc[col, :3, :3]
    return np.einsum("nij,nj->ni", R, xyz) + Tc[col, :3, 3]


def costmap_obstacles(grid, lethal, reasons, near, center, near_radius, near_res, sub=2):
    """xy (M, 3) (z 0) of the costmap obstacles: sub^2 points per lethal cell. With near (the near zone: (N, 3) xy +
    height, same frame): a cell whose only lethal reason is a body-band obstacle and that holds near points, within
    near_radius - 0.3 m of center (the robot), gives those points instead (one per near_res column): the obstacle's
    surface rather than points at +-5 cm of the cell centre. Steps, slopes, drops and the cells without near points keep
    their cell points."""
    if near is None or not len(near):
        return LiveLayer.cell_points(grid, lethal, sub=sub)
    i, j, ok = grid.index(near[:, :2])
    has = np.zeros(grid.shape, bool)
    has[j[ok], i[ok]] = True
    Xc, Yc = grid.centers()
    inner = np.hypot(Xc - center[0], Yc - center[1]) <= near_radius - 0.3
    other = T.R_STEP | T.R_SLOPE | T.R_ROUGH | T.R_NONPAVED | R_DROP
    fine = lethal & has & inner & ((np.asarray(reasons).astype(np.int64) & other) == 0)
    col = np.unique(np.floor(near[:, :2] / near_res).astype(np.int64), axis=0)
    C = (col + 0.5) * near_res
    ci, cj, cok = grid.index(C)
    use = np.zeros(len(C), bool)
    use[cok] = fine[cj[cok], ci[cok]]
    P = LiveLayer.cell_points(grid, lethal & ~fine, sub=sub)
    return np.r_[P, np.c_[C[use], np.zeros(int(use.sum()))]]


def planar_move(points, T_wb, T_ob):
    """World points (N, 3) of the near zone (z = height over the floor, kept) into the frame where the robot is at T_ob
    (odom): the planar motion that takes the robot's world xy / yaw there. Its roll / pitch are left out: the near
    points' z is a height, and the planar odom frame has none."""
    P = np.asarray(points, float).reshape(-1, 3)
    a = np.arctan2(T_ob[1, 0], T_ob[0, 0]) - np.arctan2(T_wb[1, 0], T_wb[0, 0])
    c, s = np.cos(a), np.sin(a)
    dx, dy = P[:, 0] - T_wb[0, 3], P[:, 1] - T_wb[1, 3]
    return np.c_[T_ob[0, 3] + c * dx - s * dy, T_ob[1, 3] + s * dx + c * dy, P[:, 2]]


def pack_keys(i, j, k):
    return ((i + _KOFF) << (2 * _KB)) | ((j + _KOFF) << _KB) | (k + _KOFF)


def unpack_keys(keys):
    i = ((keys >> (2 * _KB)) & _KMASK) - _KOFF
    j = ((keys >> _KB) & _KMASK) - _KOFF
    k = (keys & _KMASK) - _KOFF
    return i, j, k


class VoxelMemory(object):
    """Sorted-key voxel store: cell indices i, j (0.2 m columns), point count, z sum, scans that hit it, last hit time,
    consecutive seen-through misses; with xy, also the x / y sums (the mean of the points instead of the cell centre)."""
    FIELDS = ("keys", "i", "j", "cnt", "zsum", "nscan", "last_t", "miss")

    def __init__(self, res, vz, xy=False):
        self.res, self.vz = float(res), float(vz)
        self.xy = bool(xy)
        if self.xy:
            self.FIELDS = VoxelMemory.FIELDS + ("xsum", "ysum")
            self.xsum = np.zeros(0, np.float64)
            self.ysum = np.zeros(0, np.float64)
        self.keys = np.zeros(0, np.int64)
        self.i = np.zeros(0, np.int32)
        self.j = np.zeros(0, np.int32)
        self.cnt = np.zeros(0, np.float32)
        self.zsum = np.zeros(0, np.float64)
        self.nscan = np.zeros(0, np.uint16)
        self.last_t = np.zeros(0, np.float64)
        self.miss = np.zeros(0, np.uint8)

    def __len__(self):
        return len(self.keys)

    def insert(self, P, t):
        """Add world points P (N, 3) of one scan at time t."""
        if len(P) == 0:
            return
        i = np.floor(P[:, 0] / self.res).astype(np.int64)
        j = np.floor(P[:, 1] / self.res).astype(np.int64)
        k = np.floor(P[:, 2] / self.vz).astype(np.int64)
        u, inv_idx, c = np.unique(pack_keys(i, j, k), return_inverse=True, return_counts=True)
        zs = np.bincount(inv_idx, weights=P[:, 2], minlength=len(u))
        if self.xy:
            xs = np.bincount(inv_idx, weights=P[:, 0], minlength=len(u))
            ys = np.bincount(inv_idx, weights=P[:, 1], minlength=len(u))
        n0 = len(self.keys)
        pos = np.searchsorted(self.keys, u)
        if n0:
            old = self.keys[np.minimum(pos, n0 - 1)] == u
        else:
            old = np.zeros(len(u), bool)
        if old.any():
            q = pos[old]
            self.cnt[q] += c[old]
            self.zsum[q] += zs[old]
            if self.xy:
                self.xsum[q] += xs[old]
                self.ysum[q] += ys[old]
            self.nscan[q] = np.minimum(self.nscan[q].astype(np.int64) + 1, 65535).astype(np.uint16)
            self.last_t[q] = t
            self.miss[q] = 0
        new = ~old
        if new.any():
            pn = pos[new]
            un = u[new]
            ui, uj, _ = unpack_keys(un)
            n = len(un)
            self.keys = np.insert(self.keys, pn, un)
            self.i = np.insert(self.i, pn, ui.astype(np.int32))
            self.j = np.insert(self.j, pn, uj.astype(np.int32))
            self.cnt = np.insert(self.cnt, pn, c[new].astype(np.float32))
            self.zsum = np.insert(self.zsum, pn, zs[new])
            self.nscan = np.insert(self.nscan, pn, np.ones(n, np.uint16))
            self.last_t = np.insert(self.last_t, pn, np.full(n, t))
            self.miss = np.insert(self.miss, pn, np.zeros(n, np.uint8))
            if self.xy:
                self.xsum = np.insert(self.xsum, pn, xs[new])
                self.ysum = np.insert(self.ysum, pn, ys[new])

    def keep(self, mask):
        for a in self.FIELDS:
            setattr(self, a, getattr(self, a)[mask])

    def z(self, sel=None):
        if sel is None:
            return self.zsum / np.maximum(self.cnt, 1e-6)
        return self.zsum[sel] / np.maximum(self.cnt[sel], 1e-6)

    def centroids(self, sel=None):
        if sel is None:
            sel = slice(None)
        if self.xy:
            n = np.maximum(self.cnt[sel], 1e-6)
            return np.stack([self.xsum[sel] / n, self.ysum[sel] / n, self.zsum[sel] / n], 1)
        return np.stack([(self.i[sel] + 0.5) * self.res, (self.j[sel] + 0.5) * self.res, self.z(sel)], 1)


class RangeImage(object):
    """Range image of one scan in its sensor frame: rows = rings, az_bins columns, min range per pixel (0 = no
    return); ring elevations measured from the scan itself."""

    def __init__(self, P_sensor, ring, n_rings, az_bins):
        x, y, z = P_sensor[:, 0], P_sensor[:, 1], P_sensor[:, 2]
        rxy = np.hypot(x, y)
        r = np.hypot(rxy, z)
        az = np.arctan2(y, x)
        el = np.arctan2(z, rxy)
        self.az_bins = int(az_bins)
        b = np.clip(((az + np.pi) * (self.az_bins / (2 * np.pi))).astype(np.int64), 0, self.az_bins - 1)
        key = ring.astype(np.int64) * self.az_bins + b
        img = np.full(n_rings * self.az_bins, np.inf)
        img[key] = r
        for _ in range(8):            # min per pixel (a few points per pixel: converges in a few passes)
            m = r < img[key]
            if not m.any():
                break
            img[key[m]] = r[m]
        img[~np.isfinite(img)] = 0.0
        self.img = img.reshape(n_rings, self.az_bins)
        cnt = np.bincount(ring, minlength=n_rings)
        s = np.bincount(ring, weights=el, minlength=n_rings)
        ok = cnt > 0
        el_ring = np.full(n_rings, np.nan)
        el_ring[ok] = s[ok] / cnt[ok]
        idx = np.arange(n_rings)
        if ok.sum() >= 2:
            el_ring = np.interp(idx, idx[ok], el_ring[ok])
        self.order = np.argsort(el_ring)
        self.el_sorted = el_ring[self.order]
        self.n_rings = n_rings

    def seen_through(self, Q_sensor, margin_m, margin_rel, min_rays=3):
        """For points Q (sensor frame): True where no pixel of the 3x3 neighbourhood returned at or before the point
        (+ margin) and at least min_rays of them returned behind it (pixels without a return are neutral: sky,
        out of range, absorbing surfaces)."""
        x, y, z = Q_sensor[:, 0], Q_sensor[:, 1], Q_sensor[:, 2]
        rxy = np.hypot(x, y)
        r = np.hypot(rxy, z)
        az = np.arctan2(y, x)
        el = np.arctan2(z, rxy)
        k = np.clip(np.searchsorted(self.el_sorted, el), 1, self.n_rings - 1)
        k = np.where(np.abs(self.el_sorted[k - 1] - el) < np.abs(self.el_sorted[k] - el), k - 1, k)
        inside = (el >= self.el_sorted[0] - 0.005) & (el <= self.el_sorted[-1] + 0.005)
        b = np.clip(((az + np.pi) * (self.az_bins / (2 * np.pi))).astype(np.int64), 0, self.az_bins - 1)
        thr = r + np.maximum(margin_m, margin_rel * r)
        nearer = np.zeros(len(r), bool)
        behind = np.zeros(len(r), np.int64)
        for dk in (-1, 0, 1):
            ring = self.order[np.clip(k + dk, 0, self.n_rings - 1)]
            for db in (-1, 0, 1):
                v = self.img[ring, (b + db) % self.az_bins]
                nearer |= (v > 0) & (v <= thr)
                behind += v > thr
        return inside & ~nearer & (behind >= min_rays)


class LiveLayer(object):
    def __init__(self, params=None, T_base_sensor=None):
        self.p = merged(params)
        self.T_base_sensor = np.eye(4) if T_base_sensor is None else np.asarray(T_base_sensor, float)
        ep = dict(LIVE_ELEVATION)
        ep.update(self.p["elevation"])
        ep["res_m"] = self.p["res_m"]
        tp = dict(LIVE_TRAV)
        if self.p["surface_close"]:
            tp.update(LIVE_SURFACE_TRAV)
        tp.update(self.p["traversability"])
        self.ep, self.tp = ep, tp
        self.reset()

    def reset(self):
        self.mem = VoxelMemory(self.p["res_m"], self.p["vox_z_m"])
        self.near = VoxelMemory(self.p["near_res_m"], self.p["near_res_m"], xy=True) if self.p["near_enable"] else None
        self.path = []            # (t, x, y, yaw, z) of base_link
        self.ground = None        # (GridSpec, ground_z, observed mask) of the last update (clearing / drop tests)
        self.drops = {}           # world cell (i, j) -> [rays, last time]
        self.indoor = False
        self.hint_shift = 0.0
        self.n_scans = 0
        self.last_stats = {}
        self.surf = None
        self.surf_last = None
        self.surf_forget_at = None
        self.surf_calls = 0
        if self.p["surface_close"]:
            from map_session_logger.surface import SurfaceAccumulator
            self.surf = SurfaceAccumulator(self.p["surface"])

    # ------------------------------------------------------------------ scans
    def filter_scan(self, P_sensor):
        """Mask of the scan points of the 0.2 m layer: valid range (>= min_range_m; the farther ones are needed by the
        visibility test, add_scan stores only those within max_range_m), outside the robot self box."""
        return self._masks(P_sensor)[0]

    def _masks(self, P_sensor):
        p = self.p
        r = np.linalg.norm(P_sensor, axis=1)
        B = transform(self.T_base_sensor, P_sensor)
        x0, x1, y0, y1, z0, z1 = p["self_box"]
        inbox = (B[:, 0] > x0) & (B[:, 0] < x1) & (B[:, 1] > y0) & (B[:, 1] < y1) & (B[:, 2] > z0) & (B[:, 2] < z1)
        coarse = np.isfinite(r) & (r >= p["min_range_m"]) & ~inbox
        if not p["near_enable"]:
            return coarse, None
        x0, x1, y0, y1 = p["near_self_box"]
        own = (B[:, 0] > x0) & (B[:, 0] < x1) & (B[:, 1] > y0) & (B[:, 1] < y1)
        return coarse, np.isfinite(r) & (r >= p["near_min_range_m"]) & ~own

    def scan_masks(self, P_sensor):
        """(keep, coarse): the scan points to pass to add_scan and, among them, those of the 0.2 m layer (its
        `coarse` argument). With the near zone, keep adds the close returns (>= near_min_range_m, outside the
        footprint), which the near voxels and the visibility test use; without it keep = filter_scan, coarse = None."""
        coarse, near = self._masks(P_sensor)
        if near is None:
            return coarse, None
        keep = coarse | near
        return keep, coarse[keep]

    def add_scan(self, P_world, T_world_sensor, P_sensor=None, ring=None, n_rings=128, t=0.0, coarse=None):
        """One deskewed scan: world points (N, 3) (filter_scan applied, all ranges; or scan_masks' keep, with its
        coarse mask), the sensor pose at mid-scan, and for the visibility clearing the same points in that sensor frame
        + their ring index. Points beyond max_range_m are used for the visibility test only."""
        p = self.p
        stats = {}
        if P_sensor is None:
            P_sensor = transform(inv(T_world_sensor), P_world)
        img = None
        if p["clear_enable"] and ring is not None:
            img = RangeImage(P_sensor, ring, n_rings, p["az_bins"])
        if img is not None and len(self.mem) and self.ground is not None:
            stats["cleared"] = self._clear(img, T_world_sensor)
        self.n_scans += 1
        if self.near is not None:
            add = (self.n_scans - 1) % max(int(p["near_every"]), 1) == 0
            stats["near_cleared"] = self._near_scan(P_world if add else None, img, T_world_sensor, t)
        if coarse is not None:
            P_world, P_sensor = P_world[coarse], P_sensor[coarse]
        inr = np.einsum("ij,ij->i", P_sensor, P_sensor) <= p["max_range_m"] ** 2
        P_world = P_world[inr]
        if p["drop_enable"] and self.ground is not None and not (p["drop_skip_indoor"] and self.indoor):
            stats["drop_rays"] = self._drops(P_world, T_world_sensor[:3, 3], t)
        self.mem.insert(P_world, t)
        # forget far / old voxels
        res = p["res_m"]
        ci, cj = T_world_sensor[0, 3] / res, T_world_sensor[1, 3] / res
        half = (p["window_m"] / 2 + p["memory_margin_m"]) / res
        m = self.mem
        keep = (np.abs(m.i + 0.5 - ci) <= half) & (np.abs(m.j + 0.5 - cj) <= half) & ((t - m.last_t) <= p["keep_s"])
        if not keep.all():
            m.keep(keep)
        if self.surf is not None:
            cx, cy = T_world_sensor[0, 3], T_world_sensor[1, 3]
            if self.surf_forget_at is None or np.hypot(cx - self.surf_forget_at[0], cy - self.surf_forget_at[1]) > 2.0:
                hm = half * res
                self.surf.forget(lambda x, y: (np.abs(x - cx) <= hm) & (np.abs(y - cy) <= hm))
                self.surf_forget_at = (cx, cy)
        stats["voxels"] = len(m)
        self.last_stats.update(stats)
        return stats

    def surface_due(self):
        """True when the next processed scan should feed the surface cells (call before decoding its ground rows;
        counts the call)."""
        if self.surf is None:
            return False
        self.surf_calls += 1
        return (self.surf_calls - 1) % max(int(self.p["surface_every"]), 1) == 0

    def add_surface_scan(self, P_world, rng, refl, valid, T_world_sensor, t=0.0):
        """Close-range surface cells of one organised scan (ground rows, full column resolution): P_world (R, W, 3)
        deskewed points in the (levelled) world frame, rng / refl / valid (R, W). Skipped while the sensor has not
        moved 0.1 m / turned 2 deg since the last one (no over-weighting of a standing view). Returns the number of
        cells or None when skipped / disabled."""
        if self.surf is None:
            return None
        sp = self.surf.p
        T = np.asarray(T_world_sensor, float)
        if self.surf_last is not None:
            D = inv(self.surf_last) @ T
            ang = np.degrees(np.arccos(np.clip((np.trace(D[:3, :3]) - 1) / 2, -1, 1)))
            if np.linalg.norm(D[:3, 3]) < sp["min_motion_m"] and ang < sp["min_turn_deg"]:
                return None
        self.surf_last = T
        from map_session_logger.surface import scan_cells
        cells = scan_cells(P_world, rng, refl, valid, float(T[2, 3]), sp)
        self.surf.add(cells, t=t)
        self.last_stats["surface_cells"] = int(len(cells["key"]))
        return int(len(cells["key"]))

    def _clear(self, img, T_world_sensor):
        """Seen-through test of the memory's above-ground voxels against the new scan."""
        grid, G, _ = self.ground
        m = self.mem
        res = grid.res
        gi = m.i - int(round(grid.x0 / res))
        gj = m.j - int(round(grid.y0 / res))
        ins = (gi >= 0) & (gi < grid.nx) & (gj >= 0) & (gj < grid.ny)
        idx = np.flatnonzero(ins)
        g = G[gj[idx], gi[idx]]
        zc = m.z(idx)
        sel = np.isfinite(g) & (zc - g > self.p["clear_min_h_m"])
        idx = idx[sel]
        if len(idx) == 0:
            return 0
        C = np.stack([(m.i[idx] + 0.5) * res, (m.j[idx] + 0.5) * res, zc[sel]], 1)
        return self._seen_through(m, idx, C, img, T_world_sensor, self.p["clear_margin_m"])

    def _seen_through(self, m, idx, C, img, T_world_sensor, margin):
        """Counts a miss for the voxels idx (points C, world) the scan sees through; removes those missed
        clear_misses times in a row. Returns how many were removed."""
        Q = transform(inv(T_world_sensor), C)
        dn = np.einsum("ij,ij->i", Q, Q) <= self.p["clear_max_dist_m"] ** 2
        idx, Q = idx[dn], Q[dn]
        st = img.seen_through(Q, margin, self.p["clear_margin_rel"], int(self.p["clear_min_rays"]))
        hit = idx[st]
        m.miss[hit] = np.minimum(m.miss[hit].astype(np.int64) + 1, 255).astype(np.uint8)
        drop = np.zeros(len(m), bool)
        drop[hit] = m.miss[hit] >= int(self.p["clear_misses"])
        if drop.any():
            m.keep(~drop)
        return int(drop.sum())

    # ------------------------------------------------------------------ fine near zone
    def _floor(self, xy, T_world_base):
        """Floor height at world xy (N, 2): the last update's ground, else the plane of the robot's base."""
        nz = T_world_base[:3, 2]
        dx, dy = xy[:, 0] - T_world_base[0, 3], xy[:, 1] - T_world_base[1, 3]
        z = T_world_base[2, 3] - (nz[0] * dx + nz[1] * dy) / max(nz[2], 0.5) - self.p["base_height_m"]
        if self.ground is not None:
            grid, G, _ = self.ground
            i, j, ok = grid.index(xy)
            g = np.full(len(xy), np.nan)
            g[ok] = G[j[ok], i[ok]]
            z = np.where(np.isfinite(g), g, z)
        return z

    def _near_scan(self, P_world, img, T_world_sensor, t):
        """The scan into the near voxels (band points within near_radius_m + 0.5 m of the robot; P_world None: not this
        scan), then the visibility test of the voxels it did not hit (a hit voxel is never seen through: its own pixel
        returned there). Returns how many the scan removed."""
        p, m = self.p, self.near
        T_wb = T_world_sensor @ inv(self.T_base_sensor)
        c = T_wb[:2, 3]
        R = p["near_radius_m"] + 0.5
        Q = np.zeros((0, 3)) if P_world is None else \
            P_world[(P_world[:, 0] - c[0]) ** 2 + (P_world[:, 1] - c[1]) ** 2 <= R * R]
        if len(Q):
            h = Q[:, 2] - self._floor(Q[:, :2], T_wb)
            b0, b1 = p["near_band_m"]
            m.insert(Q[(h >= b0 - 0.05) & (h <= b1 + 0.1)], t)
        if not len(m):
            return 0
        ci = (m.i + 0.5) * m.res - c[0]
        cj = (m.j + 0.5) * m.res - c[1]
        keep = (ci * ci + cj * cj <= (R + 0.5) ** 2) & ((t - m.last_t) <= p["keep_s"])
        if not keep.all():
            m.keep(keep)
        idx = np.flatnonzero(m.last_t < t)
        if img is None or len(idx) == 0:
            return 0
        return self._seen_through(m, idx, m.centroids(idx), img, T_world_sensor, p["near_clear_margin_m"])

    def near_points(self, T_world_base):
        """The near zone now: (N, 3) world x y of the voxels hit by near_min_scans scans or more (the mean of their
        points) within near_radius_m of the robot, and their height over the floor; voxels inside the robot's footprint
        (near_self_box) are dropped from the memory (the robot stands there)."""
        p, m = self.p, self.near
        if m is None or not len(m):
            return np.zeros((0, 3))
        x0, x1, y0, y1 = p["near_self_box"]
        C = m.centroids()
        B = transform(inv(T_world_base), C)
        own = (B[:, 0] > x0) & (B[:, 0] < x1) & (B[:, 1] > y0) & (B[:, 1] < y1)
        if own.any():
            m.keep(~own)
            C = C[~own]
        d2 = (C[:, 0] - T_world_base[0, 3]) ** 2 + (C[:, 1] - T_world_base[1, 3]) ** 2
        sel = (d2 <= p["near_radius_m"] ** 2) & (m.nscan >= int(p["near_min_scans"]))
        C = C[sel]
        h = C[:, 2] - self._floor(C[:, :2], T_world_base)
        b0, b1 = p["near_band_m"]
        ok = (h >= b0) & (h <= b1)
        return np.c_[C[ok, :2], h[ok]]

    def _drops(self, P, O, t):
        """Ray-march test for negative obstacles (see LIVE_DEFAULTS); accumulates rays per world cell."""
        p = self.p
        grid, G, obs = self.ground
        res = grid.res
        gi, gj, inside = grid.index(P)
        own = np.zeros(len(P), bool)
        own[inside] = obs[gj[inside], gi[inside]]
        rob = self.path[-1] if self.path else None
        zr = rob[4] - p["base_height_m"] if rob is not None else O[2] - 1.0
        cand = np.flatnonzero(inside & ~own & (P[:, 2] < zr + 0.5))
        if len(cand) == 0:
            return 0
        if len(cand) > p["drop_max_candidates"]:
            cand = cand[np.linspace(0, len(cand) - 1, int(p["drop_max_candidates"])).astype(np.int64)]
        Q = P[cand]
        d = Q[:, :2] - O[:2]
        L = np.hypot(d[:, 0], d[:, 1])
        u = d / np.maximum(L, 1e-6)[:, None]
        # march outwards from the sensor; the edge = the last observed ground cell before the hit
        steps = np.arange(1.0, float(L.max()), res / 2)
        if len(steps) == 0:
            return 0
        S = np.broadcast_to(steps[None], (len(Q), len(steps)))
        valid = S < (L[:, None] - res / 2)
        ii = np.floor((O[0] + u[:, :1] * S - grid.x0) / res).astype(np.int64)
        jj = np.floor((O[1] + u[:, 1:] * S - grid.y0) / res).astype(np.int64)
        ins = valid & (ii >= 0) & (ii < grid.nx) & (jj >= 0) & (jj < grid.ny)
        ob = np.zeros(S.shape, bool)
        ob[ins] = obs[jj[ins], ii[ins]]
        k = np.where(ob, np.arange(len(steps))[None], -1).max(1)
        rows = np.flatnonzero(k >= 0)
        if len(rows) == 0:
            return 0
        kk = k[rows]
        s_edge = S[rows, kk]
        ge = G[jj[rows, kk], ii[rows, kk]]
        z_ray = O[2] + (Q[rows, 2] - O[2]) * s_edge / np.maximum(L[rows], 1e-6)
        ok = (Q[rows, 2] < ge - p["drop_min_m"]) & (z_ray > ge - 0.1) & (s_edge <= p["drop_max_dist_m"])
        rows, s_edge = rows[ok], s_edge[ok]
        if len(rows) == 0:
            return 0
        n = 0
        for off in np.arange(res / 2, p["drop_band_m"] + 1e-9, res / 2):
            s2 = s_edge + res / 2 + off
            beyond = s2 < L[rows]
            ci = np.floor((O[0] + u[rows, 0] * s2) / res).astype(np.int64)[beyond]
            cj = np.floor((O[1] + u[rows, 1] * s2) / res).astype(np.int64)[beyond]
            for a, b in set(zip(ci.tolist(), cj.tolist())):
                e = self.drops.get((a, b))
                if e is None or t - e[1] > p["drop_keep_s"]:
                    self.drops[(a, b)] = [1, t]
                else:
                    e[0] += 1
                    e[1] = t
                n += 1
        return n

    def add_pose(self, t, T_world_base):
        """Robot trajectory (base_link in the world frame) for the footprint ground hint."""
        x, y, z = T_world_base[:3, 3]
        yaw = float(np.arctan2(T_world_base[1, 0], T_world_base[0, 0]))
        if self.path and np.hypot(x - self.path[-1][1], y - self.path[-1][2]) < 0.05 and \
                abs((yaw - self.path[-1][3] + np.pi) % (2 * np.pi) - np.pi) < 0.05:
            return
        self.path.append((t, x, y, yaw, z))
        P = np.array([q[1:3] for q in self.path])
        d = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))] if len(P) > 1 else np.zeros(1)
        k = np.searchsorted(d, d[-1] - self.p["hint_path_m"])
        if k > 0:
            self.path = self.path[max(k - 1, 0):]

    # ------------------------------------------------------------------ classification
    def update(self, T_world_base):
        """Classify the window around the robot. Returns a dict: grid (GridSpec, world frame), cls, reasons, occ
        (OccupancyGrid values), lethal / free / hint masks, elevation and traversability layers, stats."""
        p = self.p
        res = p["res_m"]
        ctr = T_world_base[:2, 3]
        h = p["window_m"] / 2
        grid = E.GridSpec.covering(ctr - h, ctr + h, res)
        m = self.mem
        gi = m.i - int(round(grid.x0 / res))
        gj = m.j - int(round(grid.y0 / res))
        sel = np.flatnonzero((gi >= 0) & (gi < grid.nx) & (gj >= 0) & (gj < grid.ny))
        xyz = m.centroids(sel)
        w = m.cnt[sel].astype(np.float64)
        sup = m.nscan[sel].astype(np.float64)
        # ground hint: footprint sweep of the recent path (+ the current pose)
        self.add_pose(self.path[-1][0] if self.path else 0.0, T_world_base)
        poses = np.array([[q[1], q[2], q[3], q[4]] for q in self.path], float)
        if len(poses) > 1:
            poses = T.densify_poses(poses[:, 0], poses[:, 1], poses[:, 2], step=0.1, max_gap=2.0, z=poses[:, 3])
        L, Wd = p["footprint_m"]
        hint_mask, hz = T.sweep_footprint(poses[:, :3], grid, L, Wd, margin=p["hint_margin_m"], values=poses[:, 3])
        hint = np.where(hint_mask, hz - p["base_height_m"], np.nan)
        # the sensor's ground blind zone (no ground return within ~2.3 m) would stop the ground tracing at start-up:
        # bridge it with virtual hints on the robot's base plane, reset to unknown afterwards unless scanned ground
        # confirmed them
        virt = np.zeros(grid.shape, bool)
        if p["blind_hint_m"] > 0:
            Xc, Yc = grid.centers()
            dx, dy = Xc - T_world_base[0, 3], Yc - T_world_base[1, 3]
            virt = (np.hypot(dx, dy) <= p["blind_hint_m"]) & ~hint_mask
            nz = T_world_base[:3, 2]
            zp = T_world_base[2, 3] - (nz[0] * dx + nz[1] * dy) / max(nz[2], 0.5) - p["base_height_m"]
            hint = np.where(virt, zp, hint)
        elev = E.elevation_layers(xyz, grid, self.ep, weight=w, support=sup, ground_hint=hint)
        if virt.any():
            unconf = virt & (elev["ground_src"] == E.GROUND_HINT)
            elev["ground_src"][unconf] = E.GROUND_UNKNOWN
            elev["ground_z"][unconf] = np.nan
            elev["ground_fill"][unconf] = -1
        if "hint_shift_m" in elev and np.isfinite(elev["hint_shift_m"]):
            self.hint_shift = float(elev["hint_shift_m"])
        if self.surf is not None:
            from umh_map_builder.surface_map import rasterise
            elev.update(rasterise(self.surf.reduce(light=True), grid, elev["ground_z"]))
        trav = T.classify(elev, res, self.tp, driven=hint_mask)
        cls, reasons = trav["cls"], trav["reasons"]
        G = elev["ground_z"]
        own = (elev["ground_src"] == E.GROUND_OBSERVED) | (elev["ground_src"] == E.GROUND_HINT)
        # negative obstacles accumulated by the scans' ray marching (cells still without observed ground)
        if p["drop_enable"] and self.drops:
            now = max(e[1] for e in self.drops.values())
            self.drops = {c: e for c, e in self.drops.items() if now - e[1] <= p["drop_keep_s"]}
            dk = [c for c, e in self.drops.items() if e[0] >= p["drop_min_rays"]]
            if dk:
                D = np.array(dk, np.int64)
                di = D[:, 0] - int(round(grid.x0 / res))
                dj = D[:, 1] - int(round(grid.y0 / res))
                okd = (di >= 0) & (di < grid.nx) & (dj >= 0) & (dj < grid.ny)
                drop = np.zeros(grid.shape, bool)
                drop[dj[okd], di[okd]] = True
                drop &= ~own
                reasons = reasons | np.where(drop, R_DROP, 0).astype(reasons.dtype)
                cls = np.where(drop, T.LETHAL, cls).astype(np.uint8)
        # indoor (a ceiling above the robot): the drop test is suspended there (mirror floors)
        ri, rj, rin = grid.index(T_world_base[:2, 3][None])
        if rin[0]:
            j0, j1 = max(rj[0] - 3, 0), rj[0] + 4
            i0, i1 = max(ri[0] - 3, 0), ri[0] + 4
            ov = elev["overhang_h"][j0:j1, i0:i1]
            self.indoor = bool(np.isfinite(ov).any() and np.nanmin(ov) < p["indoor_ceiling_m"])
        lethal = (cls == T.LETHAL) & ~hint_mask          # the robot stands / stood there
        free = ((cls == T.FREE) | (cls == T.COSTLY) | hint_mask) & ~lethal
        occ = np.full(grid.shape, OCC_UNKNOWN, np.int8)
        occ[free] = OCC_FREE
        occ[lethal] = OCC_LETHAL
        self.ground = (grid, G, own)
        near = self.near_points(T_world_base) if self.near is not None else None
        st = {"indoor": self.indoor, "voxels_in_window": int(len(sel)), "lethal_cells": int(lethal.sum()),
              "free_cells": int(free.sum()), "hint_cells": int(hint_mask.sum()),
              "hint_shift_m": float(elev.get("hint_shift_m", np.nan))}
        if near is not None:
            st.update(near_points=int(len(near)), near_voxels=int(len(self.near)))
        self.last_stats.update(st)
        return {"grid": grid, "cls": cls, "reasons": reasons, "occ": occ, "lethal": lethal, "free": free,
                "hint": hint_mask, "elev": elev, "trav": trav, "stats": st, "near": near}

    # ------------------------------------------------------------------ outputs
    def obstacle_points(self, res, near=None, center=None):
        """World xy of the costmap obstacles (z 0, set by the caller): costmap_obstacles with this layer's parameters;
        center: the robot's world xy (default the window's centre)."""
        g = res["grid"]
        if center is None:
            center = (g.x0 + g.nx * g.res / 2.0, g.y0 + g.ny * g.res / 2.0)
        return costmap_obstacles(g, res["lethal"], res["reasons"], near, center, self.p["near_radius_m"],
                                 self.p["near_res_m"], int(self.p["lethal_subsample"]))

    @staticmethod
    def cell_points(grid, mask, sub=1, z=0.0):
        """World xy of the masked cells (sub x sub points per cell, inside the cell), z constant. (M, 3)"""
        jj, ii = np.nonzero(mask)
        res = grid.res
        off = np.array([0.5]) if sub <= 1 else (np.arange(sub) + 0.5) / sub
        ox, oy = np.meshgrid(off, off)
        ox, oy = ox.ravel(), oy.ravel()
        X = grid.x0 + (ii[:, None] + ox[None]) * res
        Y = grid.y0 + (jj[:, None] + oy[None]) * res
        return np.stack([X.ravel(), Y.ravel(), np.full(X.size, z)], 1)
