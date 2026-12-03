"""Covered / indoor layer of the map products and the fine-map zones (ROS-free, map-version-free).

Per 0.2 m cell, from the elevation layers: a roof / ceiling is an overhang (lowest point above the robot's body band)
lower than max_h_m above the ground that is *thin* (little structure above it: top_h - overhang_h <= max_extent_m;
tree crowns are metres thick), *flat* (RMS of a 1 m plane fit of the overhang surface <= max_rms_m; crown bottoms are
ragged) and *continuous* (>= fill_frac of the 2.2 m window has such an overhang). The mask is closed, small holes are
filled (the ceiling right above the robot's path is seen only from a few metres away) and small pieces dropped.
Covered cells enclosed by walls (>= interior_min_rays of `rays` horizontal rays hit body-band structure >= wall_min_h_m
within ray_m) are interior; the rest covered (arcades, porches).

Layer `cover` (uint8): 0 exterior / unknown, 1 covered (cubierto), 2 interior. Used for: path-graph edge classes
(cover_class interior / cubierto / exterior, covered_frac, interior_frac), the web layer (cover.geojson) and the
fine-map zones (zones.yaml: covered areas + annotated points)."""
import math

import numpy as np
from scipy import ndimage

from .traversability import plane_fit

COVER_DEFAULTS = {
    "enable": False,
    "max_h_m": 4.5,          # overhang above the ground lower than this (UMH arcades / corridors: 2.3-3.5 m)
    "max_extent_m": 0.6,     # top_h - overhang_h: structure above the roof underside (crowns: metres)
    "max_rms_m": 0.10,       # 1 m plane fit of the overhang surface
    "plane_window": 5,
    "fill_window": 11,       # cells (2.2 m): continuity window ...
    "fill_frac": 0.5,        # ... share of roof-like cells in it
    "close_iter": 3,         # closing (3x3) iterations of the covered mask
    "hole_fill_m2": 12.0,    # holes up to this are covered (ceiling right above the path, light wells)
    "min_area_m2": 4.0,      # smaller covered pieces are dropped
    "grow_m": 1.0,           # then grown this far through cells with any overhang <= max_h_m (near walls the
                             # wall points above the body band make the roof look thick)
    "wall_min_h_m": 1.0,     # interior: body-band structure at least this high...
    "rays": 16,              # ... hit by >= interior_min_rays of these rays ...
    "ray_m": 8.0,            # ... within this distance
    "interior_min_rays": 12,
    "edge_frac": 0.5,        # edge cover_class: interior / cubierto if that share of its centreline is so
}
ZONE_DEFAULTS = {
    "covered": True,             # covered / interior areas are zones
    "covered_min_area_m2": 20.0,
    "covered_buffer_m": 1.0,
    "poi_radius_m": {"home": 10.0, "handover": 8.0, "puerta": 6.0},   # annotated points of these kinds
}
COVER_EXTERIOR, COVER_COVERED, COVER_INTERIOR = 0, 1, 2
COVER_NAMES = {COVER_EXTERIOR: "exterior", COVER_COVERED: "cubierto", COVER_INTERIOR: "interior"}


def merged(params, defaults=COVER_DEFAULTS):
    p = dict(defaults)
    p.update(params or {})
    return p


def roof_cells(grid, L, p):
    """Roof-like cells (thin, flat, low overhang) before the continuity / morphology steps."""
    ov = L["overhang_h"].astype(np.float64)
    top = L["top_h"].astype(np.float64)
    G = L["ground_z"].astype(np.float64)
    with np.errstate(invalid="ignore"):
        has = np.isfinite(ov) & np.isfinite(G) & (ov <= p["max_h_m"])
        thin = has & ~((top - ov) > p["max_extent_m"])
    Z = np.where(thin, G + ov, np.nan)
    _, rms, _ = plane_fit(Z, thin, grid.res, int(p["plane_window"]), 6)
    with np.errstate(invalid="ignore"):
        return thin & (rms <= p["max_rms_m"])


def cover_layer(grid, L, params=None):
    """cover (uint8 0 exterior, 1 covered, 2 interior) from elevation layers ground_z, overhang_h, top_h, obstacle_h."""
    p = merged(params)
    roof = roof_cells(grid, L, p)
    fill = ndimage.uniform_filter(roof.astype(np.float64), int(p["fill_window"]), mode="constant")
    cov = roof & (fill >= p["fill_frac"])
    if p["close_iter"] > 0:
        cov = ndimage.binary_closing(cov, np.ones((3, 3), bool), iterations=int(p["close_iter"])) | cov
    holes = ndimage.binary_fill_holes(cov) & ~cov
    lab, n = ndimage.label(holes)
    if n:
        sizes = np.bincount(lab.ravel()) * grid.res ** 2
        small = sizes <= p["hole_fill_m2"]
        small[0] = False
        cov |= small[lab]
    lab, n = ndimage.label(cov, np.ones((3, 3), bool))
    if n:
        sizes = np.bincount(lab.ravel()) * grid.res ** 2
        keep = sizes >= p["min_area_m2"]
        keep[0] = False
        cov = keep[lab]
    g = int(round(p["grow_m"] / grid.res))
    if g > 0 and cov.any():
        with np.errstate(invalid="ignore"):
            anyov = np.isfinite(L["overhang_h"]) & (L["overhang_h"] <= p["max_h_m"])
        cov = cov | (ndimage.binary_dilation(cov, np.ones((3, 3), bool), iterations=g, mask=anyov | cov))
    out = np.where(cov, COVER_COVERED, COVER_EXTERIOR).astype(np.uint8)
    if cov.any():
        wall = np.isfinite(L["obstacle_h"]) & (L["obstacle_h"] >= p["wall_min_h_m"])
        hits = enclosure(wall, cov, grid.res, int(p["rays"]), p["ray_m"])
        out[cov & (hits >= p["interior_min_rays"])] = COVER_INTERIOR
    return out


def enclosure(wall, cells, res, rays=16, ray_m=8.0, chunk=200000):
    """Number of the `rays` horizontal rays from each of `cells` that hit a wall cell within ray_m (0 elsewhere)."""
    ny, nx = wall.shape
    jj, ii = np.nonzero(cells)
    out = np.zeros(wall.shape, np.uint8)
    steps = np.arange(1, int(math.ceil(ray_m / res)) + 1)
    ang = np.arange(rays) * 2 * math.pi / rays
    for s in range(0, len(jj), chunk):
        j0, i0 = jj[s:s + chunk], ii[s:s + chunk]
        cnt = np.zeros(len(j0), np.uint8)
        for a in ang:
            di = np.round(np.cos(a) * steps).astype(np.int64)
            dj = np.round(np.sin(a) * steps).astype(np.int64)
            I = i0[:, None] + di[None]
            J = j0[:, None] + dj[None]
            ok = (I >= 0) & (I < nx) & (J >= 0) & (J < ny)
            hit = np.zeros(I.shape, bool)
            hit[ok] = wall[J[ok], I[ok]]
            cnt += hit.any(axis=1).astype(np.uint8)
        out[j0, i0] = cnt
    return out


def edge_cover(cover, pix, p=None):
    """Cover shares and class of an edge centreline (pixel (row, col) array)."""
    p = merged(p)
    c = cover[pix[:, 0], pix[:, 1]]
    cf = float(np.mean(c >= COVER_COVERED))
    inf = float(np.mean(c == COVER_INTERIOR))
    cls = "interior" if inf >= p["edge_frac"] else ("cubierto" if cf >= p["edge_frac"] else "exterior")
    return {"covered_frac": cf, "interior_frac": inf, "cover_class": cls}


# ------------------------------------------------------------------------------------------------ polygons
def mask_polygons(grid, mask, simplify_m=0.3):
    """Outer boundaries of the mask's components as (M, 2) map-frame polygons (matplotlib's contour tracer)."""
    if not mask.any():
        return []
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from .pathgraph import douglas_peucker
    m = ndimage.binary_fill_holes(mask)
    pad = np.pad(m.astype(np.float64), 1)
    X = grid.x0 + (np.arange(grid.nx + 2) - 0.5) * grid.res
    Y = grid.y0 + (np.arange(grid.ny + 2) - 0.5) * grid.res
    fig = plt.figure()
    cs = plt.contour(X, Y, pad, [0.5])
    segs = cs.allsegs[0]
    plt.close(fig)
    out = []
    for sg in segs:
        if len(sg) < 4:
            continue
        keep = douglas_peucker(np.asarray(sg), simplify_m)
        P = np.asarray(sg)[keep]
        if len(P) >= 3 and abs(_area(P)) >= 4 * grid.res ** 2:
            out.append(P)
    return out


def _area(P):
    x, y = P[:, 0], P[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))


def cover_geojson(grid, cover, enu, version=None):
    """GeoJSON FeatureCollection (lon/lat) of the covered / interior areas (polygons, property cover_class)."""
    feats = []
    for cls in (COVER_COVERED, COVER_INTERIOR):
        mask = cover == cls if cls == COVER_INTERIOR else cover >= COVER_COVERED
        for P in mask_polygons(grid, mask):
            lat, lon, _ = enu.to_geodetic(np.c_[P, np.zeros(len(P))])
            ring = [[round(float(a), 7), round(float(b), 7)] for a, b in zip(lon, lat)]
            ring.append(ring[0])
            feats.append({"type": "Feature", "geometry": {"type": "Polygon", "coordinates": [ring]},
                          "properties": {"kind": "cover", "cover_class": COVER_NAMES[cls],
                                         "area_m2": round(abs(_area(P)), 1)}})
    return {"type": "FeatureCollection", "features": feats,
            "umh_cover": {"map_version": version, "classes": "cubierto = covered (roof / ceiling overhead, "
                          "includes interior); interior = covered and enclosed by walls"}}


def zones(grid, cover, pois=(), params=None):
    """Fine-map zones (map frame): covered areas (buffered polygons) + circles around annotated points.
    pois: iterable of dicts with kind, x, y (already in this version's frame), name."""
    p = merged(params, ZONE_DEFAULTS)
    out = []
    if p["covered"] and (cover > 0).any():
        m = cover > 0
        lab, n = ndimage.label(m, np.ones((3, 3), bool))
        sizes = np.bincount(lab.ravel()) * grid.res ** 2
        keep = sizes >= p["covered_min_area_m2"]
        keep[0] = False
        m = keep[lab]
        b = int(round(p["covered_buffer_m"] / grid.res))
        if b > 0 and m.any():
            m = ndimage.binary_dilation(m, iterations=b)
        for k, P in enumerate(mask_polygons(grid, m)):
            out.append({"name": "covered_%d" % k, "kind": "covered",
                        "polygon": [[round(float(x), 2), round(float(y), 2)] for x, y in P]})
    rad = p["poi_radius_m"]
    for q in pois:
        if q.get("deleted") or q.get("kind") not in rad or q.get("x") is None:
            continue
        out.append({"name": q.get("name") or q.get("id"), "kind": q["kind"], "id": q.get("id"),
                    "center": [round(float(q["x"]), 2), round(float(q["y"]), 2)], "radius_m": float(rad[q["kind"]])})
    return out
