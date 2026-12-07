"""Map products: voxel map from all keyframes with their optimised poses, multi-observation (free-space) dynamic
removal with the keyframes' range images, 50 m tiles (binary PCD) and a top-view raster.

Dynamic test (per voxel, per session): a keyframe whose range image sees *through* the voxel (all returns of the
3x3 pixel neighbourhood are farther than the voxel) gives free-space evidence; a return at the voxel's range gives
hit evidence. A voxel is dynamic when, in some session, free >= min_free and free > hit (it was not re-observed
when the area was seen again: people, cars that left), or when free > hit over all sessions. Exception: what the last
`confirm_days` days that looked there all saw standing is new and fixed (a fence) and stays, whatever older days saw."""
import collections
import os

import numpy as np
from scipy.spatial import cKDTree

from map_session_logger.geometry import inv, pack_voxel_keys, transform, unpack_voxel_keys

MAP_DEFAULTS = {
    "voxel_m": 0.2, "tile_m": 50.0, "block_tiles": 4,
    "map_max_range_m": 40.0,     # points farther than this from their keyframe are not used for the map
    "vis_range_m": 30.0,         # keyframes test voxels up to this range for free space
    "vis_kf_step": 1,            # use every n-th keyframe for the visibility test
    "margin_m": 0.3, "margin_rel": 0.015,
    "min_free": 3,
    "dynamic_enable": True,
    "confirm_days": 2, "confirm_min_hit": 3,     # 0: one session that saw through a voxel always removes it
    "sensor_height_m": 0.96,     # LiDAR above the ground (URDF: os_sensor 0.825 m above base_link, base_link 0.132 m)
    # fine tiles (sessions recorded with fine voxels in fine-map zones): voxel (None: the sessions' own) and the max
    # range of the fine points used; written to tiles_fine/ next to the 0.2 m tiles
    "fine_voxel_m": None, "fine_max_range_m": 12.0,
}


def merged(params):
    p = dict(MAP_DEFAULTS)
    p.update(params or {})
    return p


def tile_of(xy, tile_m):
    return np.floor(np.asarray(xy) / tile_m).astype(np.int64)


def write_pcd(path, fields):
    """Binary PCD v0.7. fields: list of (name, array) with dtypes float32 / uint16 / uint8."""
    n = len(fields[0][1])
    tcode = {np.dtype(np.float32): ("F", 4), np.dtype(np.uint16): ("U", 2), np.dtype(np.uint8): ("U", 1),
             np.dtype(np.uint32): ("U", 4)}
    names = [f[0] for f in fields]
    types = [tcode[np.asarray(f[1]).dtype] for f in fields]
    head = ("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS %s\nSIZE %s\nTYPE %s\nCOUNT %s\n"
            "WIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA binary\n") % (
        " ".join(names), " ".join(str(t[1]) for t in types), " ".join(t[0] for t in types), " ".join("1" for _ in names), n, n)
    dt = np.dtype([(nm, np.asarray(a).dtype) for nm, a in fields])
    rec = np.empty(n, dt)
    for nm, a in fields:
        rec[nm] = a
    tmp = path + ".tmp"
    with open(tmp, "wb") as f:
        f.write(head.encode())
        f.write(rec.tobytes())
    os.replace(tmp, path)


def read_pcd(path):
    with open(path, "rb") as f:
        hdr = {}
        while True:
            ln = f.readline().decode().strip()
            if not ln or ln.startswith("#"):
                continue
            k, _, v = ln.partition(" ")
            hdr[k] = v
            if k == "DATA":
                break
        names, sizes, types = hdr["FIELDS"].split(), [int(s) for s in hdr["SIZE"].split()], hdr["TYPE"].split()
        dt = np.dtype([(n, {"F": "f", "U": "u", "I": "i"}[t] + str(s)) for n, s, t in zip(names, sizes, types)])
        return np.frombuffer(f.read(), dt, count=int(hdr["POINTS"]))


class KeyframeIndex(object):
    """All keyframes of all sessions with their optimised map poses."""

    def __init__(self, sessions, poses):
        self.sessions = sessions
        self.poses = poses
        self.items = [(s, k) for s in range(len(sessions)) for k in range(sessions[s].n)]
        self.pos = np.array([poses[s][k][:3, 3] for s, k in self.items]) if self.items else np.zeros((0, 3))
        self.tree = cKDTree(self.pos[:, :2]) if len(self.items) else None

    def near_box(self, lo, hi, margin):
        if self.tree is None:
            return []
        c = (np.asarray(lo) + np.asarray(hi)) / 2
        r = np.linalg.norm(np.asarray(hi) - np.asarray(lo)) / 2 + margin
        idx = self.tree.query_ball_point(c, r)
        out = []
        for i in idx:
            x, y = self.pos[i, :2]
            if lo[0] - margin <= x <= hi[0] + margin and lo[1] - margin <= y <= hi[1] + margin:
                out.append(self.items[i])
        return sorted(out)


def accumulate(index, kfs, lo, hi, p):
    """Voxelise the points of keyframes kfs that fall inside [lo, hi) (xy). Returns a dict of per-voxel arrays."""
    keys, xs, refl, inten, sess = [], [], [], [], []
    for s, k in kfs:
        pts, r, it, _ = index.sessions[s].scan(k)
        if len(pts) == 0:
            continue
        m = np.linalg.norm(pts, axis=1) <= p["map_max_range_m"]
        q = transform(index.poses[s][k], pts[m].astype(np.float64))
        inb = (q[:, 0] >= lo[0]) & (q[:, 0] < hi[0]) & (q[:, 1] >= lo[1]) & (q[:, 1] < hi[1])
        if not inb.any():
            continue
        q = q[inb]
        keys.append(pack_voxel_keys(q, p["voxel_m"]))
        xs.append(q)
        refl.append(r[m][inb])
        inten.append(it[m][inb])
        sess.append(np.full(len(q), s, np.int32))
    if not keys:
        return None
    keys, xs = np.concatenate(keys), np.concatenate(xs)
    refl, inten, sess = np.concatenate(refl), np.concatenate(inten), np.concatenate(sess)
    uk, inv_idx, cnt = np.unique(keys, return_inverse=True, return_counts=True)
    n = len(uk)
    xyz = np.stack([np.bincount(inv_idx, xs[:, c], n) / cnt for c in range(3)], axis=1)

    def mean_finite(v):
        ok = np.isfinite(v)
        num = np.bincount(inv_idx[ok], v[ok], n)
        den = np.bincount(inv_idx[ok], None, n)
        with np.errstate(invalid="ignore", divide="ignore"):
            return np.where(den > 0, num / np.maximum(den, 1), np.nan)
    n_sess = len(index.sessions)
    smask = np.zeros((n, n_sess), bool)
    smask[inv_idx, sess] = True
    return {"keys": uk, "xyz": xyz, "refl": mean_finite(refl), "intensity": mean_finite(inten), "count": cnt,
            "sessions": smask}


def accumulate_fine(index, kfs, lo, hi, p, voxel, dyn_keys):
    """Fine voxels (centroids, counts) of the keyframes' fine points inside [lo, hi); voxels whose 0.2 m map voxel
    was removed as dynamic are dropped."""
    xs = []
    for s, k in kfs:
        sd = index.sessions[s]
        if not sd.has_fine():
            continue
        f = sd.fine_points(k)
        if f is None or len(f) == 0:
            continue
        m = np.linalg.norm(f, axis=1) <= p["fine_max_range_m"]
        q = transform(index.poses[s][k], f[m].astype(np.float64))
        inb = (q[:, 0] >= lo[0]) & (q[:, 0] < hi[0]) & (q[:, 1] >= lo[1]) & (q[:, 1] < hi[1])
        if inb.any():
            xs.append(q[inb])
    if not xs:
        return None
    X = np.concatenate(xs)
    uk, inv_idx, cnt = np.unique(pack_voxel_keys(X, voxel), return_inverse=True, return_counts=True)
    xyz = np.stack([np.bincount(inv_idx, X[:, c], len(uk)) / cnt for c in range(3)], axis=1)
    if len(dyn_keys):
        keep = ~np.isin(pack_voxel_keys(xyz, p["voxel_m"]), dyn_keys)
        xyz, cnt = xyz[keep], cnt[keep]
    return xyz, cnt


def visibility(index, vox_xyz, kfs, p):
    """Per-session hit / free counts (n_vox, n_sessions) for voxel centres vox_xyz from keyframes kfs."""
    n_s = len(index.sessions)
    hit = np.zeros((len(vox_xyz), n_s), np.uint16)
    free = np.zeros((len(vox_xyz), n_s), np.uint16)
    if len(vox_xyz) == 0:
        return hit, free
    tree = cKDTree(vox_xyz[:, :2])
    R = p["vis_range_m"]
    for n, (s, k) in enumerate(kfs):
        if p["vis_kf_step"] > 1 and k % p["vis_kf_step"]:
            continue
        sd = index.sessions[s]
        model = sd.rimg_model
        img = sd.rimg(k)
        if model is None or img is None:
            continue
        T = index.poses[s][k]
        idx = np.asarray(tree.query_ball_point(T[:2, 3], R), dtype=np.int64)
        if len(idx) == 0:
            continue
        q = transform(inv(T), vox_xyz[idx])
        row, col, rv, valid = model.pixel(q)
        rng = model.decode(img)
        r_px = np.where(np.isfinite(rng), rng, np.inf)
        # 3x3 minimum (azimuth wraps around): free space only if the whole neighbourhood is behind the voxel
        r_min = r_px.copy()
        for dr in (-1, 0, 1):
            sh = np.full_like(r_px, np.inf)
            if dr < 0:
                sh[:dr] = r_px[-dr:]
            elif dr > 0:
                sh[dr:] = r_px[:-dr]
            else:
                sh = r_px
            for dc in (-1, 0, 1):
                r_min = np.minimum(r_min, np.roll(sh, dc, axis=1))
        rr, cc = np.clip(row, 0, model.rows - 1), col
        meas_c = r_px[rr, cc]
        meas_min = r_min[rr, cc]
        margin = np.maximum(p["margin_m"], p["margin_rel"] * rv) + 2 * model.range_tolerance(rv)
        is_free = valid & np.isfinite(meas_min) & (meas_min > rv + margin) & np.isfinite(meas_c)
        is_hit = valid & np.isfinite(meas_c) & (np.abs(meas_c - rv) <= margin)
        hit[idx[is_hit], s] += 1
        free[idx[is_free], s] += 1
    return hit, free


def session_days(sessions):
    """UTC day number of each session: the sessions of one day count once (a car parked all day is not a new wall)."""
    return np.array([int(sd.stamps[0] // 86400) if sd.n else -1 for sd in sessions], np.int64)


def confirmed_mask(hit, free, days, p):
    """Voxels that each of the last `confirm_days` days with evidence saw occupied (no session of the day saw through)."""
    h, f = hit.astype(np.int32), free.astype(np.int32)
    through = (f >= p["min_free"]) & (f > h)
    left = np.full(len(h), p["confirm_days"])        # days still to confirm; -1: a recent day saw it free
    for d in np.unique(days)[::-1]:
        s = days == d
        hs, fs = h[:, s].sum(1), f[:, s].sum(1)
        is_free = through[:, s].any(1) | ((fs >= p["min_free"]) & (fs > hs))
        is_occ = ~is_free & (hs >= p["confirm_min_hit"])
        left = np.where((left > 0) & is_free, -1, np.where((left > 0) & is_occ, left - 1, left))
    return left == 0


def dynamic_mask(hit, free, p, days=None):
    """days: day number per session (session_days); None: no confirmation by recent days."""
    if not p["dynamic_enable"]:
        return np.zeros(len(hit), bool)
    h, f = hit.astype(np.int32), free.astype(np.int32)
    per_session = np.any((f >= p["min_free"]) & (f > h), axis=1)
    overall = (f.sum(1) >= p["min_free"]) & (f.sum(1) > h.sum(1))
    dyn = per_session | overall
    if days is not None and p["confirm_days"] > 0:
        dyn &= ~confirmed_mask(hit, free, days, p)
    return dyn


def build_tiles(sessions, poses, out_dir, params=None, tiles_only=None, log=print):
    """Builds the tiles (all, or only those in tiles_only: set of (ix, iy)) into out_dir/tiles.
    Returns (tile index dict, stats dict, raster samples (x, y, z, refl) of the static map, removed samples)."""
    p = merged(params)
    os.makedirs(os.path.join(out_dir, "tiles"), exist_ok=True)
    index = KeyframeIndex(sessions, poses)
    days = session_days(sessions)
    tm = p["tile_m"]
    bt = p["block_tiles"] * tm
    if len(index.pos) == 0:
        return {}, {}, None, None
    # blocks covering the keyframes + map range
    lo_all = index.pos[:, :2].min(0) - p["map_max_range_m"]
    hi_all = index.pos[:, :2].max(0) + p["map_max_range_m"]
    bx = np.arange(np.floor(lo_all[0] / bt), np.ceil(hi_all[0] / bt))
    by = np.arange(np.floor(lo_all[1] / bt), np.ceil(hi_all[1] / bt))
    tiles = {}
    has_fine = any(sd is not None and hasattr(sd, "has_fine") and sd.has_fine() for sd in sessions)
    fine_voxel = p["fine_voxel_m"] or (min(float(sd.meta["scan"]["fine"]["voxel_m"]) for sd in sessions
                                           if sd is not None and sd.has_fine()) if has_fine else None)
    fine_tiles = {}
    if has_fine:
        os.makedirs(os.path.join(out_dir, "tiles_fine"), exist_ok=True)
    stats = collections.Counter()
    removed_by_session = collections.Counter()
    samples, removed = [], []
    for ibx in bx:
        for iby in by:
            lo = np.array([ibx * bt, iby * bt])
            hi = lo + bt
            if tiles_only is not None:
                t_lo, t_hi = tile_of(lo, tm), tile_of(hi - 1e-6, tm)
                if not any(t_lo[0] <= t[0] <= t_hi[0] and t_lo[1] <= t[1] <= t_hi[1] for t in tiles_only):
                    continue
            kfs = index.near_box(lo, hi, p["map_max_range_m"])
            if not kfs:
                continue
            acc = accumulate(index, kfs, lo, hi, p)
            if acc is None:
                continue
            n = len(acc["keys"])
            stats["voxels_total"] += n
            kv = index.near_box(lo, hi, p["vis_range_m"])
            hit, free = visibility(index, acc["xyz"], kv, p)
            dyn = dynamic_mask(hit, free, p, days)
            stats["voxels_dynamic"] += int(dyn.sum())
            stats["voxels_new_confirmed"] += int((dynamic_mask(hit, free, p) & ~dyn).sum())
            stats["points_dynamic"] += int(acc["count"][dyn].sum())
            stats["points_total"] += int(acc["count"].sum())
            for s in range(len(sessions)):
                removed_by_session[sessions[s].name] += int((dyn & acc["sessions"][:, s]).sum())
            if dyn.any():
                d, j = index.tree.query(acc["xyz"][dyn, :2])
                hz = acc["xyz"][dyn, 2] - (index.pos[j, 2] - p["sensor_height_m"])
                near = d < 3.0
                for name, lo_, hi_ in (("ground_lt_0.3m", -1e9, 0.3), ("human_0.3_2.2m", 0.3, 2.2), ("high_gt_2.2m", 2.2, 1e9)):
                    b = (hz >= lo_) & (hz < hi_)
                    stats["removed_%s_near_path" % name] += int((b & near).sum())
                    stats["removed_%s_far" % name] += int((b & ~near).sum())
            keep = ~dyn
            tix = tile_of(acc["xyz"][:, :2], tm)
            n_sess = acc["sessions"].sum(1)
            for t in {tuple(v) for v in tix[keep].tolist()}:
                if tiles_only is not None and t not in tiles_only:
                    continue
                m = keep & (tix[:, 0] == t[0]) & (tix[:, 1] == t[1])
                name = "tile_%d_%d.pcd" % t
                refl = np.nan_to_num(acc["refl"][m], nan=0.0).astype(np.float32)
                inten = np.nan_to_num(acc["intensity"][m], nan=0.0).astype(np.float32)
                hits_obs = hit[m].sum(1)
                write_pcd(os.path.join(out_dir, "tiles", name),
                          [("x", acc["xyz"][m, 0].astype(np.float32)), ("y", acc["xyz"][m, 1].astype(np.float32)),
                           ("z", acc["xyz"][m, 2].astype(np.float32)), ("reflectivity", refl), ("intensity", inten),
                           ("count", np.minimum(acc["count"][m], 65535).astype(np.uint16)),
                           ("observations", np.minimum(hits_obs, 65535).astype(np.uint16)),
                           ("sessions", np.minimum(n_sess[m], 255).astype(np.uint8))])
                z = acc["xyz"][m, 2]
                tiles[t] = {"file": name, "ix": int(t[0]), "iy": int(t[1]), "points": int(m.sum()),
                            "z_min": round(float(z.min()), 2), "z_max": round(float(z.max()), 2)}
            if has_fine:
                fa = accumulate_fine(index, kfs, lo, hi, p, fine_voxel, acc["keys"][dyn])
                if fa is not None:
                    fx, fc = fa
                    ftix = tile_of(fx[:, :2], tm)
                    for t in {tuple(v) for v in ftix.tolist()}:
                        if tiles_only is not None and t not in tiles_only:
                            continue
                        m = (ftix[:, 0] == t[0]) & (ftix[:, 1] == t[1])
                        name = "tile_%d_%d.pcd" % t
                        write_pcd(os.path.join(out_dir, "tiles_fine", name),
                                  [("x", fx[m, 0].astype(np.float32)), ("y", fx[m, 1].astype(np.float32)),
                                   ("z", fx[m, 2].astype(np.float32)),
                                   ("count", np.minimum(fc[m], 65535).astype(np.uint16))])
                        fine_tiles[t] = {"file": name, "ix": int(t[0]), "iy": int(t[1]), "points": int(m.sum())}
                    stats["fine_voxels"] += int(len(fx))
            sub = np.where(keep)[0]
            samples.append(np.c_[acc["xyz"][sub], np.nan_to_num(acc["refl"][sub], nan=0.0)].astype(np.float32))
            if dyn.any():
                removed.append(np.c_[acc["xyz"][dyn], acc["sessions"][dyn].argmax(1)].astype(np.float32))
            log("    block (%d, %d): %d kf, %d voxels, %d dynamic" % (ibx, iby, len(kfs), n, int(dyn.sum())))
    stats = dict(stats)
    stats["removed_voxels_by_session"] = dict(removed_by_session)
    if has_fine:
        stats["fine_tiles"] = fine_tiles
        stats["fine_voxel_m"] = fine_voxel
    smp = np.concatenate(samples) if samples else np.zeros((0, 4), np.float32)
    rem = np.concatenate(removed) if removed else np.zeros((0, 4), np.float32)
    return tiles, stats, smp, rem


def tiles_touched(sessions, poses, sess_idx, p, extra_margin=0.0):
    """Tiles that receive map points from keyframes of the given sessions (or whose visibility they affect)."""
    p = merged(p)
    tm = p["tile_m"]
    R = max(p["map_max_range_m"], p["vis_range_m"]) + extra_margin
    out = set()
    for s in sess_idx:
        for T in poses[s][::3]:
            x, y = T[0, 3], T[1, 3]
            t0, t1 = tile_of([x - R, y - R], tm), tile_of([x + R, y + R], tm)
            for ix in range(t0[0], t1[0] + 1):
                for iy in range(t0[1], t1[1] + 1):
                    out.add((ix, iy))
    return out


def raster(samples, res=0.25, mode="height"):
    """Top-view raster (max height or mean reflectivity) of (N,4) x,y,z,refl samples -> (img, extent)."""
    if len(samples) == 0:
        return np.zeros((1, 1)), (0, 1, 0, 1)
    x, y = samples[:, 0], samples[:, 1]
    x0, y0 = np.floor(x.min()), np.floor(y.min())
    W = int((x.max() - x0) / res) + 1
    H = int((y.max() - y0) / res) + 1
    ix = ((x - x0) / res).astype(np.int64)
    iy = ((y - y0) / res).astype(np.int64)
    lin = iy * W + ix
    img = np.full(W * H, np.nan)
    if mode == "height":
        z = samples[:, 2]
        o = np.argsort(z)
        img[lin[o]] = z[o]  # last write = max
    else:
        num = np.bincount(lin, samples[:, 3], W * H)
        den = np.bincount(lin, None, W * H)
        img = np.where(den > 0, num / np.maximum(den, 1), np.nan)
    return img.reshape(H, W), (x0, x0 + W * res, y0, y0 + H * res)


def voxel_keys_to_centres(keys, voxel):
    return (unpack_voxel_keys(keys) + 0.5) * voxel
