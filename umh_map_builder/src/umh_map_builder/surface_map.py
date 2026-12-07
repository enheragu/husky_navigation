"""Close-range surface cells of a map version (map_session_logger surface streams -> <version>/surface/).

Sessions recorded with the surface stream (recorder `surface.enable`) carry, per 0.2 m ground cell seen at 2.5-6 m,
the median range-normalised reflectivity, the median ring texture, the observation count and the median range, plus the
raw (range, log reflectivity) observations of the cells under the robot's own footprint. Here, per session:
  1. g(r) is refitted on the footprint cells (RangeCurve.fit) and every cell is re-normalised to first order:
     log(refl_new + 1) = log(refl_old + 1) - [g_new - g_logger](r_med);
  2. cells move to the map frame with the optimised pose of their reference keyframe;
and all sessions' cells are written as 50 m tiles `surface/surf_<ix>_<iy>.npz` (x y z, n, refl, tex, n_tex, session)
+ `surface/index.yaml` (curves, counts). The products rasterise them (`rasterise`) onto their grid as the layers
refl_close / tex_close / n_close / z_close; traversability applies the close-range surface rule and clears false steps with
them when enabled.
Sessions without the stream contribute nothing (old sessions, or a map without any: no surface/ folder)."""
import os

import numpy as np
import yaml

SURFACE_MAP_DEFAULTS = {
    "refit": True,               # refit g(r) per session on its footprint cells
    "refit_min_obs": 50,         # per 0.5 m range bin
    "max_correction_log": 0.7,   # refits that move g by more than this (log units) anywhere are rejected (logged)
    "tile_m": 50.0,
}
Z_MAX_WEIGHT = 30.0          # z_close: observations of one session's cell that count (a long stop does not outvote the rest)
RASTER_DEFAULTS = {"z_tol_m": 0.25}   # cells whose height is farther than this from the products' ground are dropped


def _su():
    from map_session_logger import surface as SU
    return SU


def has_surface(sessions):
    return any(sd.s.has_aux("surface") for sd in sessions if hasattr(sd.s, "has_aux"))


def session_cells(sd, poses, params=None):
    """Cells of one session in the map frame (poses: (n_kf, 4, 4) optimised keyframe poses). Returns (dict of arrays
    x y z n refl tex n_tex r_med, info) or (None, info) without a surface stream."""
    SU = _su()
    p = dict(SURFACE_MAP_DEFAULTS)
    p.update(params or {})
    info = {"session": sd.name}
    if not (hasattr(sd.s, "has_aux") and sd.s.has_aux("surface")):
        info["stream"] = False
        return None, info
    sm = sd.meta.get("surface") or {}
    r_min = float((sm.get("params") or {}).get("r_min_m", 2.5))
    c0 = sm.get("curve") or {}
    curve0 = SU.RangeCurve(c0["r_m"], c0["g_log"]) if c0 else SU.RangeCurve.default()
    kf_row = {int(k): i for i, k in enumerate(sd.s.kf["kf_id"])}
    parts, cal = [], []
    n_off = 0
    for kf, _, arr in sd.s.aux_records("surface"):
        i = kf_row.get(int(kf))
        if i is None:
            continue
        d = SU.decode_cells(arr, r_min)
        T = poses[i]
        X = d["xyz"] @ T[:3, :3].T + T[:3, 3]
        parts.append({"x": X[:, 0], "y": X[:, 1], "z": X[:, 2], "n": d["n"], "refl": d["refl"], "tex": d["tex"],
                      "n_tex": d["n_tex"], "r_med": d["r_med"]})
        if len(d["cal_idx"]):
            cal.append(np.c_[d["cal_idx"] + n_off, d["cal_r"], d["cal_l"]])
        n_off += len(d["n"])
    info.update({"stream": True, "records": len(parts), "cells": n_off, "curve_logger": curve0.as_dict()})
    if not parts:
        return None, info
    out = {k: np.concatenate([q[k] for q in parts]) for k in parts[0]}
    if sm.get("cell_z") != "odom":
        # streams written before 2026-12-03 01:00 stored a sensor-relative height as z: no usable z (the products
        # then skip their ground-consistency test for these cells)
        out["z"] = np.full(len(out["z"]), np.nan)
        info["cell_z"] = "unavailable (old stream)"
    if p["refit"] and cal:
        C = np.concatenate(cal)
        curve1, fi = SU.RangeCurve.fit(C[:, 1], C[:, 2], C[:, 0].astype(np.int64), r_centres=curve0.r,
                                       min_obs=int(p["refit_min_obs"]))
        info["refit"] = fi
        info["cal_obs"] = int(len(C))
        if curve1 is not None:
            dg = curve1(curve0.r) - curve0(curve0.r)
            info["curve_refit"] = curve1.as_dict()
            info["refit_delta_log"] = [round(float(v), 4) for v in dg]
            if np.max(np.abs(dg)) <= p["max_correction_log"]:
                corr = curve1(out["r_med"]) - curve0(out["r_med"])
                out["refl"] = np.expm1(np.log1p(out["refl"]) - corr)
                info["refit_applied"] = True
            else:
                info["refit_applied"] = False
                info["refit_note"] = "correction beyond max_correction_log: logger curve kept"
    return out, info


def build_surface(sessions, poses, vdir, params=None, log=print):
    """All sessions' cells -> <vdir>/surface/ (tiles + index). Returns the index dict or None if no session has a
    surface stream (nothing is written)."""
    p = dict(SURFACE_MAP_DEFAULTS)
    p.update(params or {})
    if not has_surface(sessions):
        return None
    out_dir = os.path.join(vdir, "surface")
    os.makedirs(out_dir, exist_ok=True)
    allc, infos = [], []
    for s, sd in enumerate(sessions):
        c, info = session_cells(sd, poses[s], p)
        infos.append(info)
        if c is None:
            continue
        c["session"] = np.full(len(c["n"]), s, np.int64)
        allc.append(c)
        log("  surface %s: %d records, %d cells, refit %s %s" % (
            sd.name, info.get("records", 0), info.get("cells", 0), info.get("refit_applied"),
            info.get("refit_delta_log")))
    tiles = []
    if allc:
        A = {k: np.concatenate([c[k] for c in allc]) for k in allc[0]}
        tm = float(p["tile_m"])
        tix = np.floor(A["x"] / tm).astype(np.int64)
        tiy = np.floor(A["y"] / tm).astype(np.int64)
        for t in sorted(set(zip(tix.tolist(), tiy.tolist()))):
            m = (tix == t[0]) & (tiy == t[1])
            fn = "surf_%d_%d.npz" % t
            np.savez_compressed(os.path.join(out_dir, fn), x=A["x"][m].astype(np.float32),
                                y=A["y"][m].astype(np.float32), z=A["z"][m].astype(np.float32),
                                n=np.minimum(A["n"][m], 65535).astype(np.uint16), refl=A["refl"][m].astype(np.float16),
                                tex=A["tex"][m].astype(np.float16), n_tex=np.minimum(A["n_tex"][m], 65535).astype(np.uint16),
                                session=A["session"][m].astype(np.uint8))
            tiles.append({"file": fn, "ix": int(t[0]), "iy": int(t[1]), "cells": int(m.sum())})
    idx = {"format": "umh_surface_cells/1", "frame": "map", "tile_m": float(p["tile_m"]),
           "fields": {"x y z": "cell centroid (m, map frame)", "n": "close-range observations (scans)",
                      "refl": "median range-normalised Ouster reflectivity (2.5-6 m)",
                      "tex": "median ring second-difference RMS of z (m)", "n_tex": "observations with a texture",
                      "session": "index into sessions"},
           "sessions": [sd.name for sd in sessions], "params": p, "per_session": infos, "tiles": tiles}
    from map_session_logger.session_format import to_plain
    with open(os.path.join(out_dir, "index.yaml"), "w") as f:
        yaml.safe_dump(to_plain(idx), f, default_flow_style=None, sort_keys=False, width=120)
    return idx


class SurfaceSource(object):
    """Surface cells of a version in a box (products); None-safe when the version has no surface/ folder."""

    def __init__(self, vdir):
        self.dir = os.path.join(vdir, "surface")
        self.ok = os.path.exists(os.path.join(self.dir, "index.yaml"))
        self.tiles = {}
        if self.ok:
            with open(os.path.join(self.dir, "index.yaml")) as f:
                self.index = yaml.safe_load(f)
            self.tile_m = float(self.index["tile_m"])
            self.tiles = {(int(t["ix"]), int(t["iy"])): t["file"] for t in self.index["tiles"]}

    def box(self, lo, hi):
        if not self.ok:
            return None
        tm = self.tile_m
        out = []
        for ix in range(int(np.floor(lo[0] / tm)), int(np.floor((hi[0] - 1e-9) / tm)) + 1):
            for iy in range(int(np.floor(lo[1] / tm)), int(np.floor((hi[1] - 1e-9) / tm)) + 1):
                fn = self.tiles.get((ix, iy))
                if fn is None:
                    continue
                with np.load(os.path.join(self.dir, fn)) as z:
                    m = (z["x"] >= lo[0]) & (z["x"] < hi[0]) & (z["y"] >= lo[1]) & (z["y"] < hi[1])
                    out.append({k: z[k][m] for k in z.files})
        if not out:
            return None
        return {k: np.concatenate([o[k] for o in out]) for k in out[0]}


def rasterise(cells, grid, ground_z=None, params=None):
    """Cells -> layers on grid: n_close (sum of observations), refl_close (observation-weighted median), tex_close
    (texture-weighted median, m), z_close (observation-weighted mean height, m). Cells farther than z_tol from ground_z (where both are known) are dropped."""
    SU = _su()
    p = dict(RASTER_DEFAULTS)
    p.update(params or {})
    shape = grid.shape
    out = {"n_close": np.zeros(shape, np.float32), "refl_close": np.full(shape, np.nan, np.float32),
           "tex_close": np.full(shape, np.nan, np.float32), "z_close": np.full(shape, np.nan, np.float32)}
    if cells is None or len(cells["x"]) == 0:
        return out
    xy = np.c_[cells["x"], cells["y"]].astype(np.float64)
    i, j, ins = grid.index(xy)
    if ground_z is not None:
        gz = np.full(len(xy), np.nan)
        gz[ins] = ground_z[j[ins], i[ins]]
        with np.errstate(invalid="ignore"):
            ins &= ~(np.abs(cells["z"].astype(np.float64) - gz) > p["z_tol_m"])
    lin = (j * grid.nx + i)[ins]
    n = cells["n"][ins].astype(np.float64)
    refl = cells["refl"][ins].astype(np.float64)
    tex = cells["tex"][ins].astype(np.float64)
    ntex = cells["n_tex"][ins].astype(np.float64)
    tot = np.bincount(lin, weights=n, minlength=grid.nx * grid.ny)
    out["n_close"] = tot.reshape(shape).astype(np.float32)
    uq, med, _ = SU._group_median(lin, refl, weights=np.maximum(n, 1e-6))
    out["refl_close"].ravel()[uq] = med
    z = cells["z"][ins].astype(np.float64)
    ok = np.isfinite(z) & (n > 0)
    if ok.any():
        w = np.minimum(n[ok], Z_MAX_WEIGHT)
        sw = np.bincount(lin[ok], weights=w, minlength=grid.nx * grid.ny)
        sz = np.bincount(lin[ok], weights=w * z[ok], minlength=grid.nx * grid.ny)
        out["z_close"] = np.where(sw > 0, sz / np.maximum(sw, 1e-9), np.nan).reshape(shape).astype(np.float32)
    ok = np.isfinite(tex) & (ntex > 0)
    if ok.any():
        uq, med, _ = SU._group_median(lin[ok], tex[ok], weights=ntex[ok])
        out["tex_close"].ravel()[uq] = med
    return out
