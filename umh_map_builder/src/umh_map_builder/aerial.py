"""What the ground looks like from above, on the map grid: the aerial orthophoto (colour, texture and surroundings, with
a classifier fitted to the ground of the map itself) and OpenStreetMap (footways, paved and green areas). Each is a layer
between -1 (not a path) and 1 (a path), 0 where it says nothing. They are one source for the navigation grid
(navgrid.py), not two votes, since OSM is often drawn on the photo: the pair of classes is looked up in a table of
shares of path measured on ground whose nature was known. Buildings say nothing (arcades); the geometry of the ground is
the LiDAR's. Plain numpy / scipy."""
import json
import os

import numpy as np
from scipy import ndimage, optimize

from .geodesy import MapUtm

PERIMETER = "perimeter.geojson"      # limits of the campus, in the reference folder (ETRS89 lat/lon)

AERIAL_DEFAULTS = {
    # position of each source (E, N) against the frame of T_etrs89_map, which is fitted to the buildings of the aerial
    # LiDAR: public references differ by about a metre. Measured on the map: the shift where the source best tells the
    # driven ground from the lawns and beds within 8 m of it
    "photo_shift_m": [1.0, 0.4],
    "osm_shift_m": [0.5, 0.4],
    # orthophoto: logistic regression on the features and their products, fitted to this map (driven ground against
    # ground known not to be a path), so it follows the flight's light and the campus' paving
    "photo_samples": 20000,       # cells of each class
    "photo_min_samples": 1000,    # fewer: the photo says nothing
    "photo_l2": 1e-3,
    "photo_veg_refl": 10.5,       # close-range reflectivity / texture of lawns and beds (as traversability's surface
    "photo_veg_tex_mm": 3.0,      #     rule): ground known not to be a path
    "photo_full_logit": 3.0,      # log-odds at which the layer reaches +-1
    "photo_dark": 0.22,           # brightness (0..1) of a shadow: the photo says nothing there
    "photo_cover_grow_m": 0.4,    # nor under crowns and roofs (overhang_h), grown by this: the photo is not a true ortho
    # OpenStreetMap: drawn by hand, 1-2 m off in places
    "osm_way_m": [1.5, 3.5],      # full evidence up to this distance from a footway's line, none from the second one
    "osm_area_m": 1.5,            # the edge of a green or paved area is blurred by this
    # share of path (path and not-path ground weighing the same) by what the photo and OSM say, measured on ground seen
    # only from afar; a class holds from |layer| >= photo_class / osm_class
    "photo_class": 0.25,
    "osm_class": 0.4,
    #         OSM: path  nothing  garden  (no OSM)
    "table": [[0.97, 0.80, 0.90, 0.95],      # photo: path
              [0.95, 0.40, 0.55, 0.70],      #        doubtful
              [0.65, 0.08, 0.05, 0.10],      #        not a path
              [0.85, 0.60, 0.06, 0.43],      #        hidden (crowns, roofs, shadow)
              [0.94, 0.48, 0.08, 0.50]],     #        (no photo)
}
WALK = ("footway", "path", "pedestrian", "cycleway", "corridor", "living_street", "service")     # (streets with traffic
                                                                                               #  say nothing)
F_NAMES = ("bright", "r", "g", "exg", "sat", "sd06", "sd14", "grad", "bright3", "exg3", "sat3", "sd3", "bright_rel",
           "exg_rel", "sat_rel")


def photo_on_grid(ref, georef, grid, shift=(0.0, 0.0), rows=500):
    """RGB uint8 (ny, nx, 3) of the orthophoto (anchoring.Reference) at the cell centres, taken `shift` (E, N, m) from
    where T_etrs89_map puts them; black = no photo."""
    img, e0, n1, px = ref.ortho_rgb()
    mu, T = MapUtm(georef.enu, ref.zone), georef.T_etrs89_map
    out = np.zeros(grid.shape + (3,), np.uint8)
    x = grid.x0 + (np.arange(grid.nx) + 0.5) * grid.res
    for j in range(0, grid.ny, rows):
        X, Y = np.meshgrid(x, grid.y0 + (np.arange(j, min(j + rows, grid.ny)) + 0.5) * grid.res)
        E, N = mu.map_to_utm(T[0, 0] * X + T[0, 1] * Y + T[0, 3] + shift[0],
                             T[1, 0] * X + T[1, 1] * Y + T[1, 3] + shift[1])
        r, c = np.floor((n1 - N) / px).astype(int), np.floor((E - e0) / px).astype(int)
        ok = (r >= 0) & (r < img.shape[0]) & (c >= 0) & (c < img.shape[1])
        out[j:j + rows][ok] = img[r[ok], c[ok]]
    return out


def read_perimeter(ref_dir, georef):
    """(GeoJSON document with the coordinates as map-frame lat/lon, outer rings [(N, 2) map xy]) of the campus limits in
    the reference folder, or (None, []) without them."""
    path = os.path.join(ref_dir or "", PERIMETER)
    if not ref_dir or not os.path.exists(path):
        return None, []
    with open(path) as f:
        doc = json.load(f)
    rings = []
    for ft in doc["features"]:
        g = ft["geometry"]
        for poly in [g["coordinates"]] if g["type"] == "Polygon" else g["coordinates"]:
            for k, ring in enumerate(poly):
                q = np.asarray(ring, float)
                xy = georef.etrs89_to_map(q[:, 1], q[:, 0])[:, :2]
                lat, lon, _ = georef.map_to_latlon(np.c_[xy, np.zeros(len(xy))])
                poly[k] = [[round(float(a), 7), round(float(b), 7)] for a, b in zip(lon, lat)]
                if k == 0:
                    rings.append(xy)
    doc["frame"] = "map-frame lat/lon"
    return doc, rings


def photo_features(rgb, res, cells):
    """(n, len(F_NAMES)) float32 at the cells (bool (ny, nx)): colour and texture of the spot (0.6-1.4 m) and of its
    surroundings (3 m)."""
    s = rgb.sum(2, dtype=np.float32) + 1.0
    I = s / 765.0
    k = [max(1, 2 * int(round(m / 2 / res)) + 1) for m in (0.6, 1.4, 3.0)]

    def sm(a, w):
        return ndimage.uniform_filter(a, w, mode="nearest")

    def sd(a, m, w):
        return np.sqrt(np.maximum(sm(a * a, w) - m * m, 0.0))
    I1, I3 = sm(I, k[0]), sm(I, k[2])
    r, g = sm(rgb[..., 0] / s, k[0]), sm(rgb[..., 1] / s, k[0])
    exg = 3.0 * g - 1.0
    sat = sm(1.0 - (rgb.min(2) + 1.0) / (rgb.max(2) + 1.0), k[0]).astype(np.float32)
    exg3, sat3 = sm(exg, k[2]), sm(sat, k[2])
    feats = (I1, r, g, exg, sat, sd(I, I1, k[0]), sd(I, sm(I, k[1]), k[1]),
             sm(np.hypot(ndimage.sobel(I, 0), ndimage.sobel(I, 1)), k[1]), I3, exg3, sat3, sd(I, I3, k[2]), I1 - I3,
             exg - exg3, sat - sat3)
    return np.stack([f[cells] for f in feats], 1).astype(np.float32)


class Logistic(object):
    """Two-class logistic regression on standardised features and their pairwise products (L2, L-BFGS)."""

    def fit(self, X, y, l2):
        self.mu, self.sd = X.mean(0), X.std(0) + 1e-6
        Z, t = self._basis(X), np.where(y, 1.0, -1.0).astype(np.float32)
        w = np.where(y, 0.5 / max(y.sum(), 1), 0.5 / max((~y).sum(), 1)).astype(np.float32)      # balanced classes

        def fg(b):
            m = t * (Z @ b.astype(np.float32))
            e = np.exp(-np.logaddexp(0, m)) * t * w
            reg = np.r_[b[:-1], 0.0]
            return float((w * np.logaddexp(0, -m)).sum() + l2 * (reg ** 2).sum()), -(Z.T @ e) + 2 * l2 * reg
        self.b = optimize.minimize(fg, np.zeros(Z.shape[1]), jac=True, method="L-BFGS-B",
                                   options={"maxiter": 200}).x.astype(np.float32)
        return self

    def _basis(self, X):
        S = np.clip((X - self.mu) / self.sd, -5, 5)
        i, j = np.triu_indices(S.shape[1])
        return np.concatenate([S, S[:, i] * S[:, j] / 2.0, np.ones((len(S), 1), np.float32)], 1).astype(np.float32)

    def logit(self, X, chunk=100000):
        return np.concatenate([self._basis(X[k:k + chunk]) @ self.b for k in range(0, len(X), chunk)]) if len(X) \
            else np.zeros(0, np.float32)


def photo_layer(rgb, res, cells, hidden, path, other, p):
    """Layer of the photo (float32 -1..1) on `cells`: how much they look like the ground of the mask `path` (driven)
    and not like that of `other`; hidden: cells whose ground the photo does not show. Returns (layer, info)."""
    out = np.zeros(cells.shape, np.float32)
    seen = rgb.any(2) & ~ndimage.binary_dilation(hidden, iterations=max(1, int(round(p["photo_cover_grow_m"] / res))))
    seen &= ndimage.uniform_filter(rgb.sum(2, dtype=np.float32) / 765.0, 3, mode="nearest") > p["photo_dark"]
    use = cells & seen
    F = photo_features(rgb, res, use)
    a, b = np.flatnonzero(path[use]), np.flatnonzero((other & ~path)[use])
    info = {"cells": int(use.sum()), "path_samples": len(a), "other_samples": len(b)}
    if min(len(a), len(b)) < p["photo_min_samples"]:
        info["used"] = False
        return out, info
    rng = np.random.RandomState(0)
    a, b = [q if len(q) <= p["photo_samples"] else rng.choice(q, p["photo_samples"], replace=False) for q in (a, b)]
    k = np.r_[a, b]
    model = Logistic().fit(F[k], np.arange(len(k)) < len(a), p["photo_l2"])
    out[use] = np.clip(model.logit(F) / p["photo_full_logit"], -1.0, 1.0)
    info.update(used=True, path_called_path=round(float((out[use][a] > 0).mean()), 3),
                other_called_path=round(float((out[use][b] > 0).mean()), 3))
    return out, info


def osm_layer(overpass, georef, grid, p):
    """Layer of OpenStreetMap (Overpass JSON, out geom): 1 on footways, service roads and paved areas, -1 in gardens, grass and
    sand away from them and on stairs, with blurred edges."""
    from PIL import Image, ImageDraw
    shift = np.asarray(p["osm_shift_m"], float)
    img = {k: Image.new("L", (grid.nx, grid.ny)) for k in ("way", "steps", "paved", "green")}
    draw = {k: ImageDraw.Draw(v) for k, v in img.items()}
    for e in overpass.get("elements", []):
        if e.get("type") != "way" or not e.get("geometry"):
            continue
        t = e.get("tags", {})
        P = georef.etrs89_to_map([q["lat"] for q in e["geometry"]], [q["lon"] for q in e["geometry"]])[:, :2] - shift
        q = [((x - grid.x0) / grid.res, (y - grid.y0) / grid.res) for x, y in P]
        closed = len(P) > 3 and np.allclose(P[0], P[-1], atol=0.01)
        hw = t.get("highway")
        if hw == "steps":
            draw["steps"].line(q, fill=1, width=2)
        elif closed and (t.get("area") == "yes" or "area:highway" in t or t.get("amenity") == "parking"):
            draw["paved"].polygon(q, fill=1)
        elif hw in WALK:
            draw["way"].line(q, fill=1)
        elif closed and (t.get("leisure") in ("garden", "park") or t.get("landuse") in ("grass", "meadow", "flowerbed",
                         "forest") or t.get("natural") in ("sand", "scrub", "wood", "grassland", "heath")):
            draw["green"].polygon(q, fill=1)
    m = {k: np.asarray(v) > 0 for k, v in img.items()}

    def near(mask, lo, hi):
        if not mask.any():
            return np.zeros(grid.shape, np.float32)
        d = ndimage.distance_transform_edt(~mask) * grid.res
        return np.clip((hi - d) / (hi - lo), 0.0, 1.0).astype(np.float32)

    def inside(mask):
        w = max(1, 2 * int(round(p["osm_area_m"] / grid.res)) + 1)
        return ndimage.uniform_filter(mask.astype(np.float32), w)
    way = np.maximum(near(m["way"], *p["osm_way_m"]), inside(m["paved"]))
    out = way - inside(m["green"]) * (1.0 - way)
    steps = near(m["steps"], 0.5 * p["osm_way_m"][0], p["osm_way_m"][0])
    return np.clip(out * (1.0 - steps) - steps, -1.0, 1.0).astype(np.float32)


def evidence(L, ok, driven, close, res, photo, osm, p):
    """Log-odds of path (float32) of the cells `ok` by the photo (RGB on the grid or None) and OSM (osm_layer or None)
    together. The photo's classifier learns from the driven ground against the lawns and beds that the close-range
    evidence shows and the gardens of OSM, all of it away from the driven ground. Returns (array, info)."""
    table = np.log(np.array(p["table"], np.float32) / (1.0 - np.array(p["table"], np.float32)))
    row = np.full(ok.shape, 4, np.int8)
    col = np.full(ok.shape, 3, np.int8)
    info = {"photo": photo is not None, "osm": osm is not None}
    if osm is not None:
        col = np.select([osm >= p["osm_class"], osm <= -p["osm_class"]], [0, 2], 1).astype(np.int8)
    if photo is not None:
        far = ~ndimage.binary_dilation(driven, iterations=int(round(1.0 / res)))
        other = np.zeros(ok.shape, bool)
        if close.any():
            other |= close & ((L["refl_close"] > p["photo_veg_refl"]) | (L["tex_close"] * 1000.0 > p["photo_veg_tex_mm"]))
        if osm is not None:
            other |= ok & (osm <= -0.9)
        other &= far
        hidden = np.isfinite(L["overhang_h"])
        if "cover" in L:
            hidden |= L["cover"] > 0
        lay, inf = photo_layer(photo, res, ok | other, hidden, driven, other, p)
        info["photo"] = inf
        if inf["used"]:
            row = np.select([lay == 0, lay >= p["photo_class"], lay <= -p["photo_class"]], [3, 0, 2], 1).astype(np.int8)
    return np.where(ok, table[row, col], 0.0).astype(np.float32), info
