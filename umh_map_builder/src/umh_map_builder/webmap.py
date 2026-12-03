"""Web map of a map version (<version>/products/web/): what the navigation GUI (nav_gui) draws on its Leaflet map,
rendered once per version so that a browser downloads and caches it once (static files that never change for a version).

  meta.json               format umh_web_map/1, map version, georef, lat/lon bounds, zooms, layers, files
  base/{z}/{x}/{y}.png    map view: XYZ Web Mercator tiles, palette PNG (paved / other ground, costly, obstacles, steps,
                          slope / rough; unknown transparent)
  trav/{z}/{x}/{y}.png    traversability classes, semi-transparent (the colours of products.class_rgb)
  path_graph.geojson      the path graph, small: edges (id, driven, length, p10 width, surface), simplified to 0.1 m
  osm.geojson             offline OpenStreetMap layer from the Overpass cache (tools/osm_overpass.py): buildings with
                          names, footways / steps / service roads, green areas, parkings, barriers; each way with its
                          coverage by OUR graph (driven / any edge within 3 m) and each named building with a goal on
                          the nearest driven edge (the GUI's "go to <building>"); entrance nodes (Point, kind
                          "entrance", with the building whose outline they are on). OSM is for display and goal
                          picking only: routes always come from the path graph. OSM coordinates are absolute: when
                          the version has an accepted T_etrs89_map they are brought into the map frame with it and
                          written as map-frame lat/lon like every other layer (meta.json "osm_frame").

Tiles are sampled from the 0.2 m traversability tiles; zoom levels below the native one (z19 = 0.23 m / px at the UMH)
keep the highest-priority class inside each pixel (obstacles survive the overview). The map frame is the local ENU
plane of the version's georef; every pixel centre goes Web Mercator -> WGS84 -> ENU exactly (geodesy).
"""
import datetime
import json
import math
import os
import shutil

import numpy as np

from . import traversability as T
from .geodesy import EnuFrame, Georef

WEB_DEFAULTS = {
    "enable": True,
    "zoom_min": 16,
    "zoom_max": 19,              # native: 0.23 m / px at 38.3 deg (the products' 0.2 m cells)
    "graph_simplify_m": 0.1,
    "osm_cache": None,           # Overpass JSON (tools/osm_overpass.py); default <map_root>/cache/osm_overpass.json
    "osm_cover_m": 3.0,          # an OSM way point within this of an edge counts as covered by our graph
    "goal_max_m": 40.0,          # building goal: nearest driven edge point within this of the building outline
    "entrance_building_m": 3.0,  # an entrance node within this of a building outline belongs to that building
}
TILE = 256

# palette index = priority when zooming out (the higher index wins inside a pixel)
BASE_PALETTE = [  # (r, g, b, a)
    (0, 0, 0, 0),             # 0 unknown
    (238, 238, 233, 255),     # 1 free, paved
    (219, 228, 208, 255),     # 2 free, other surface
    (232, 222, 192, 255),     # 3 costly
    (176, 158, 138, 255),     # 4 lethal: slope / rough / surface
    (128, 104, 92, 255),      # 5 step (curbs, stairs)
    (72, 78, 90, 255),        # 6 obstacle (walls, trunks, columns)
]
TRAV_PALETTE = [
    (0, 0, 0, 0),             # 0 unknown
    (60, 180, 75, 70),        # 1 free
    (255, 196, 40, 130),      # 2 costly
    (40, 130, 40, 150),       # 3 lethal for its surface (grass, sand)
    (140, 70, 200, 160),      # 4 lethal slope / rough
    (220, 40, 220, 170),      # 5 lethal step
    (200, 30, 30, 175),       # 6 lethal obstacle
]
LAYERS = {
    "base": {"name": "Mapa UMH", "palette": BASE_PALETTE},
    "trav": {"name": "Transitabilidad", "palette": TRAV_PALETTE},
}


def merged(params):
    p = dict(WEB_DEFAULTS)
    p.update(params or {})
    return p


# ------------------------------------------------------------------------------------------------- classes
def base_index(cls, reasons, surface):
    idx = np.zeros(cls.shape, np.uint8)
    idx[(cls == T.FREE) & (surface == T.SURF_PAVED)] = 1
    idx[(cls == T.FREE) & (surface != T.SURF_PAVED)] = 2
    idx[cls == T.COSTLY] = 3
    leth = cls == T.LETHAL
    idx[leth] = 4
    idx[leth & ((reasons & T.R_STEP) > 0)] = 5
    idx[leth & ((reasons & T.R_OBSTACLE) > 0)] = 6
    return idx


def trav_index(cls, reasons):
    idx = np.zeros(cls.shape, np.uint8)
    idx[cls == T.FREE] = 1
    idx[cls == T.COSTLY] = 2
    leth = cls == T.LETHAL
    idx[leth] = 3
    idx[leth & ((reasons & (T.R_SLOPE | T.R_ROUGH)) > 0)] = 4
    idx[leth & ((reasons & T.R_STEP) > 0)] = 5
    idx[leth & ((reasons & T.R_OBSTACLE) > 0)] = 6
    return idx


# ------------------------------------------------------------------------------------------------- tiles
def lonlat_to_tile(lon, lat, z):
    """Fractional XYZ tile coordinates (Web Mercator)."""
    n = 2.0 ** z
    x = (np.asarray(lon, float) + 180.0) / 360.0 * n
    la = np.radians(np.asarray(lat, float))
    y = (1.0 - np.arcsinh(np.tan(la)) / math.pi) / 2.0 * n
    return x, y


def tile_pixel_lonlat(z, tx, ty, size=TILE):
    """(lon, lat) of the pixel centres of tile (z, tx, ty): arrays (size, size), row 0 = north."""
    n = 2.0 ** z
    f = (np.arange(size) + 0.5) / size
    xs = (tx + f) / n * 360.0 - 180.0
    ys = np.degrees(np.arctan(np.sinh(math.pi * (1.0 - 2.0 * (ty + f) / n))))
    return np.meshgrid(xs, ys)


def metres_per_pixel(lat, z):
    return 156543.03392 * math.cos(math.radians(lat)) / 2.0 ** z


def _png(path, idx, palette):
    from PIL import Image
    im = Image.fromarray(np.ascontiguousarray(idx, np.uint8), "P")
    pal = []
    for r, g, b, _ in palette:
        pal += [r, g, b]
    im.putpalette(pal + [0] * (768 - len(pal)))
    im.save(path, optimize=True, transparency=bytes(a for _, _, _, a in palette))


def write_tiles(out_dir, grid, idx, enu, palette, zooms, log=print):
    """XYZ tiles of the palette-index raster idx (grid cells, row j = y) for the zoom levels; empty tiles are not
    written. Returns {zoom: tile count}."""
    from scipy import ndimage
    valid = idx > 0
    if not valid.any():
        return {}
    jj, ii = np.nonzero(valid)
    lo = np.array([grid.x0 + ii.min() * grid.res, grid.y0 + jj.min() * grid.res])
    hi = np.array([grid.x0 + (ii.max() + 1) * grid.res, grid.y0 + (jj.max() + 1) * grid.res])
    corners = np.array([[lo[0], lo[1], 0], [hi[0], lo[1], 0], [hi[0], hi[1], 0], [lo[0], hi[1], 0]], float)
    lat, lon, _ = enu.to_geodetic(corners)
    counts = {}
    for z in zooms:
        k = int(round(metres_per_pixel(enu.lat0, z) / grid.res))
        src = ndimage.maximum_filter(idx, size=k) if k > 1 else idx
        x0, y1 = lonlat_to_tile(lon.min(), lat.min(), z)
        x1, y0 = lonlat_to_tile(lon.max(), lat.max(), z)
        n = 0
        for tx in range(int(x0), int(x1) + 1):
            for ty in range(int(y0), int(y1) + 1):
                LON, LAT = tile_pixel_lonlat(z, tx, ty)
                e = enu.to_enu(LAT, LON, np.full(LAT.shape, enu.h0))
                i = np.floor((e[..., 0] - grid.x0) / grid.res).astype(np.int64)
                j = np.floor((e[..., 1] - grid.y0) / grid.res).astype(np.int64)
                ok = (i >= 0) & (i < grid.nx) & (j >= 0) & (j < grid.ny)
                tile = np.zeros(LAT.shape, np.uint8)
                tile[ok] = src[j[ok], i[ok]]
                if not tile.any():
                    continue
                d = os.path.join(out_dir, str(z), str(tx))
                os.makedirs(d, exist_ok=True)
                _png(os.path.join(d, "%d.png" % ty), tile, palette)
                n += 1
        counts[z] = n
    log("  web tiles %s: %s" % (os.path.basename(out_dir), counts))
    return counts


# ------------------------------------------------------------------------------------------------- path graph
def _ll(enu, xy):
    lat, lon, _ = enu.to_geodetic(np.c_[xy[:, 0], xy[:, 1], np.zeros(len(xy))])
    return [[round(float(a), 7), round(float(b), 7)] for a, b in zip(lon, lat)]


def graph_geojson(graph, enu, version, simplify_m=0.1):
    """The path graph (pathgraph.load_yaml) as a small GeoJSON for the map layer: edges only."""
    from .pathgraph import douglas_peucker
    feats = []
    for e in graph["edges"]:
        P = np.asarray(e["points"], float)[:, :2]
        P = P[douglas_peucker(P, simplify_m)]
        w = e.get("width_p10_m")
        feats.append({"type": "Feature", "geometry": {"type": "LineString", "coordinates": _ll(enu, P)},
                      "properties": {"id": int(e["id"]), "driven": bool(e["driven"]),
                                     "length_m": round(float(e["length_m"]), 1),
                                     "width_p10_m": None if w is None else round(float(w), 2),
                                     "surface": e.get("surface")}})
    return {"type": "FeatureCollection", "map_version": version, "features": feats}


def edge_points(graph, step=0.5):
    """Dense points of the graph edges (N, 2), their edge id and driven flag."""
    P, E, D = [], [], []
    for e in graph["edges"]:
        Q = np.asarray(e["points"], float)[:, :2]
        if len(Q) > 1:
            seg = np.hypot(*np.diff(Q, axis=0).T)
            s = np.r_[0.0, np.cumsum(seg)]
            u = np.arange(0.0, s[-1] + 1e-9, step)
            Q = np.c_[np.interp(u, s, Q[:, 0]), np.interp(u, s, Q[:, 1])]
        P.append(Q)
        E.append(np.full(len(Q), int(e["id"])))
        D.append(np.full(len(Q), bool(e["driven"])))
    if not P:
        return np.zeros((0, 2)), np.zeros(0, int), np.zeros(0, bool)
    return np.vstack(P), np.concatenate(E), np.concatenate(D)


# ------------------------------------------------------------------------------------------------- OSM
HIGHWAY_KINDS = ("footway", "path", "pedestrian", "steps", "service", "corridor", "cycleway", "living_street",
                 "residential", "track", "unclassified", "tertiary", "secondary", "primary")
GREEN = {"leisure": ("garden", "park", "pitch", "playground"), "landuse": ("grass", "meadow", "forest", "flowerbed"),
         "natural": ("sand", "scrub", "wood", "grassland", "tree_row", "heath")}


def _osm_kind(tags):
    if "building" in tags:
        return "building"
    if tags.get("highway") in HIGHWAY_KINDS:
        return "way"
    for k, vals in GREEN.items():
        if tags.get(k) in vals:
            return "sand" if tags.get(k) == "sand" else "tree_row" if tags.get(k) == "tree_row" else "green"
    if tags.get("amenity") == "parking":
        return "parking"
    if "barrier" in tags:
        return "barrier"
    return None


def _name(tags):
    return tags.get("name") or tags.get("name:es") or tags.get("name:ca") or tags.get("ref")


def _seg_dist(P, A, B):
    """Distance of points P (N, 2) to the segments A[k] -> B[k] (M, 2): (N,)."""
    d = B - A
    L2 = np.maximum((d * d).sum(1), 1e-12)
    t = np.clip(((P[:, None, :] - A[None]) * d[None]).sum(2) / L2[None], 0.0, 1.0)
    Q = A[None] + t[..., None] * d[None]
    return np.sqrt(((P[:, None, :] - Q) ** 2).sum(2)).min(1)


def _inside(P, poly):
    """Points P (N, 2) inside the closed polygon poly (M, 2) (even-odd rule)."""
    x, y = P[:, 0][:, None], P[:, 1][:, None]
    A, B = poly[:-1][None], poly[1:][None]
    c = ((A[..., 1] > y) != (B[..., 1] > y)) & \
        (x < (B[..., 0] - A[..., 0]) * (y - A[..., 1]) / np.where(B[..., 1] != A[..., 1], B[..., 1] - A[..., 1], 1e-12)
         + A[..., 0])
    return (c.sum(1) % 2) == 1


def osm_geojson(overpass, enu, graph=None, params=None, georef=None):
    """Overpass JSON (out geom) -> compact GeoJSON of the kinds above, with coverage by the graph and building goals.
    georef: the version's geodesy.Georef; with an accepted T_etrs89_map the (absolute) OSM geometry is moved into the
    map frame and written as map-frame lat/lon (without one: OSM lat/lon are taken as map-frame lat/lon, as before)."""
    p = merged(params)
    absolute = georef is not None and georef.anchored

    def to_map(lat, lon):
        if absolute:
            return georef.etrs89_to_map(lat, lon)[:, :2]
        return enu.to_enu(lat, lon, np.full(len(lat), enu.h0))[:, :2]

    def out_ll(lat, lon, xy):
        if absolute:
            la, lo, _ = enu.to_geodetic(np.c_[xy, np.zeros(len(xy))])
            return la, lo
        return lat, lon
    from scipy.spatial import cKDTree
    EP, EID, EDRV = edge_points(graph) if graph is not None else (np.zeros((0, 2)), np.zeros(0, int), np.zeros(0, bool))
    tree_all = cKDTree(EP) if len(EP) else None
    tree_drv = cKDTree(EP[EDRV]) if EDRV.any() else None
    feats, outlines, entrances = [], [], []
    for el in overpass.get("elements", []):
        if el.get("type") == "node" and "entrance" in el.get("tags", {}) and "lat" in el:
            entrances.append(el)
            continue
        if el.get("type") != "way" or not el.get("geometry"):
            continue
        tags = el.get("tags", {})
        kind = _osm_kind(tags)
        if kind is None:
            continue
        lat = np.array([g["lat"] for g in el["geometry"]], float)
        lon = np.array([g["lon"] for g in el["geometry"]], float)
        xy = to_map(lat, lon)
        closed = len(xy) > 3 and np.allclose(xy[0], xy[-1])
        la_o, lo_o = out_ll(lat, lon, xy)
        coords = [[round(float(a), 7), round(float(b), 7)] for a, b in zip(lo_o, la_o)]
        pr = {"kind": kind, "osm_id": int(el["id"])}
        nm = _name(tags)
        if nm:
            pr["name"] = nm
        if kind == "way":
            pr["highway"] = tags.get("highway")
            for k in ("surface", "footway", "indoor"):
                if k in tags:
                    pr[k] = tags[k]
            if tree_all is not None and len(xy) > 1:
                seg = np.hypot(*np.diff(xy, axis=0).T)
                s = np.r_[0.0, np.cumsum(seg)]
                u = np.arange(0.0, s[-1] + 1e-9, 1.0)
                S = np.c_[np.interp(u, s, xy[:, 0]), np.interp(u, s, xy[:, 1])]
                pr["graph_cover"] = round(float((tree_all.query(S)[0] <= p["osm_cover_m"]).mean()), 2)
                pr["driven_cover"] = round(float((tree_drv.query(S)[0] <= p["osm_cover_m"]).mean()), 2) \
                    if tree_drv is not None else 0.0
        elif kind in ("barrier",):
            pr["barrier"] = tags.get("barrier")
        geom = {"type": "Polygon", "coordinates": [coords]} if closed and kind in (
            "building", "green", "sand", "parking") else {"type": "LineString", "coordinates": coords}
        if kind == "building" and nm and closed and tree_drv is not None:
            pr["goal"] = building_goal(xy, EP, EID, EDRV, enu, p["goal_max_m"])
        if kind == "building" and closed:
            outlines.append((int(el["id"]), xy))
        feats.append({"type": "Feature", "geometry": geom, "properties": pr})
    for el in entrances:
        feats.append(entrance_feature(el, enu, outlines, p["entrance_building_m"], to_map if absolute else None))
    order = {"green": 0, "sand": 0, "parking": 1, "tree_row": 2, "building": 3, "barrier": 4, "way": 5, "entrance": 6}
    feats.sort(key=lambda f: order.get(f["properties"]["kind"], 9))
    out = {"type": "FeatureCollection", "attribution": "© OpenStreetMap contributors (ODbL)",
           "source": overpass.get("source", "Overpass API"), "osm_timestamp": overpass.get("osm3s", {}).get(
               "timestamp_osm_base"), "features": feats}
    if absolute:
        out["frame"] = "map-frame lat/lon (OSM moved into the map frame with T_etrs89_map^-1)"
    return out


def entrance_feature(el, enu, outlines, max_m, to_map=None):
    """An OSM entrance node (Overpass "node" element) -> Point feature: entrance type (main / yes / service /
    emergency ...), name or ref, door tags, and the building whose outline is nearest (within max_m) or None.
    to_map: absolute lat/lon -> map xy (osm_geojson with an accepted T_etrs89_map; output in map-frame lat/lon)."""
    tags = el.get("tags", {})
    lat_lon = (float(el["lat"]), float(el["lon"]))
    if to_map is not None:
        q = to_map(np.array([lat_lon[0]]), np.array([lat_lon[1]]))
        la, lo, _ = enu.to_geodetic(np.array([[q[0, 0], q[0, 1], 0.0]]))
        lat_lon = (float(la[0]), float(lo[0]))
    else:
        q = enu.to_enu(np.array([float(el["lat"])]), np.array([float(el["lon"])]), np.array([enu.h0]))[:, :2]
    best, bd = None, max_m
    for bid, poly in outlines:
        d = float(_seg_dist(q, poly[:-1], poly[1:])[0])
        if _inside(q, poly)[0]:
            d = 0.0
        if d <= bd:
            best, bd = bid, d
    pr = {"kind": "entrance", "osm_id": int(el["id"]), "entrance": tags.get("entrance"), "building": best}
    nm = _name(tags)
    if nm:
        pr["name"] = nm
    for k in ("door", "automatic_door", "wheelchair", "access", "level"):
        if k in tags:
            pr[k] = tags[k]
    return {"type": "Feature", "geometry": {"type": "Point", "coordinates": [round(lat_lon[1], 7), round(lat_lon[0], 7)]},
            "properties": pr}


def building_goal(poly_xy, EP, EID, EDRV, enu, max_m, search_m=300.0):
    """Goal for "go to <building>": the driven edge point nearest to the building outline (inside counts as 0).
    reachable = within max_m; farther (up to search_m) the GUI says how far the nearest driven path is. None if
    there is no driven edge within search_m."""
    lo, hi = poly_xy.min(0) - search_m, poly_xy.max(0) + search_m
    sel = np.nonzero(EDRV & np.all((EP >= lo) & (EP <= hi), axis=1))[0]
    if len(sel) == 0:
        return None
    P = EP[sel]
    d = np.concatenate([_seg_dist(P[k:k + 2000], poly_xy[:-1], poly_xy[1:]) for k in range(0, len(P), 2000)])
    d[_inside(P, poly_xy)] = 0.0
    k = int(np.argmin(d))
    lat, lon, _ = enu.to_geodetic(np.array([[P[k, 0], P[k, 1], 0.0]]))
    return {"lat": round(float(lat[0]), 7), "lon": round(float(lon[0]), 7), "dist_m": round(float(d[k]), 1),
            "reachable": bool(d[k] <= max_m), "edge": int(EID[sel[k]]), "x": round(float(P[k, 0]), 2),
            "y": round(float(P[k, 1]), 2)}


# ------------------------------------------------------------------------------------------------- main
def build_web(vdir, params=None, log=print, products_dir=None):
    """products/web of the map version folder vdir from its products (traversability tiles, path graph) and the OSM
    cache. products_dir: the products folder to read and write (default vdir/products)."""
    import yaml
    from . import products as PRD
    from .pathgraph import load_yaml
    p = merged(params)
    pdir = products_dir or os.path.join(vdir, "products")
    version = os.path.basename(os.path.normpath(vdir))
    with open(os.path.join(vdir, "georef.yaml")) as f:
        geo = yaml.safe_load(f)
    enu = EnuFrame.from_dict(geo["enu_origin"])
    out = os.path.join(pdir, "web")
    tmp = out + ".tmp"
    if os.path.exists(tmp):
        shutil.rmtree(tmp)
    os.makedirs(tmp)
    grid, L = PRD.read_layers(vdir, "traversability", ["cls", "reasons", "surface"],
                              sub=os.path.relpath(pdir, vdir))
    zooms = list(range(int(p["zoom_min"]), int(p["zoom_max"]) + 1))
    tiles = {}
    for name, idx in (("base", base_index(L["cls"], L["reasons"], L["surface"])),
                      ("trav", trav_index(L["cls"], L["reasons"]))):
        tiles[name] = write_tiles(os.path.join(tmp, name), grid, idx, enu, LAYERS[name]["palette"], zooms, log=log)
    graph = load_yaml(os.path.join(pdir, "path_graph", "path_graph.yaml"))
    with open(os.path.join(tmp, "path_graph.geojson"), "w") as f:
        json.dump(graph_geojson(graph, enu, version, p["graph_simplify_m"]), f, separators=(",", ":"))
    osm_src = p["osm_cache"] or os.path.join(os.path.dirname(os.path.normpath(vdir)), "cache", "osm_overpass.json")
    osm_n = None
    if os.path.exists(osm_src):
        with open(osm_src) as f:
            osm = osm_geojson(json.load(f), enu, graph, p, Georef(geo))
        osm_n = len(osm["features"])
        with open(os.path.join(tmp, "osm.geojson"), "w") as f:
            json.dump(osm, f, separators=(",", ":"), ensure_ascii=False)
    else:
        log("  web: no OSM cache %s (tools/osm_overpass.py): no OSM layer" % osm_src)
    cover_src = os.path.join(pdir, "cover.geojson")      # covered / interior areas (products cover layer)
    if os.path.exists(cover_src):
        shutil.copyfile(cover_src, os.path.join(tmp, "cover.geojson"))
    lat, lon, _ = enu.to_geodetic(np.array([[grid.x0, grid.y0, 0], [grid.x0 + grid.nx * grid.res,
                                                                    grid.y0 + grid.ny * grid.res, 0]], float))
    meta = {"format": "umh_web_map/1", "map_version": version, "georef": geo["enu_origin"],
            "created_utc": datetime.datetime.utcnow().isoformat() + "Z",
            "bounds": [[round(float(lat.min()), 7), round(float(lon.min()), 7)],
                       [round(float(lat.max()), 7), round(float(lon.max()), 7)]],
            "zoom_min": zooms[0], "zoom_max": zooms[-1], "tile_size": TILE,
            "layers": {k: {"name": v["name"], "url": "%s/{z}/{x}/{y}.png" % k, "tiles": tiles[k],
                           "legend": [list(c) for c in v["palette"]]} for k, v in LAYERS.items()},
            "path_graph": "path_graph.geojson", "osm": "osm.geojson" if osm_n is not None else None,
            "osm_features": osm_n, "osm_source": osm_src if osm_n is not None else None}
    ta = geo.get("T_etrs89_map")
    if ta:      # absolute anchoring of the version (informational; every layer above is in map-frame lat/lon)
        meta["T_etrs89_map"] = {k: ta.get(k) for k in ("accepted", "dx_m", "dy_m", "dz_m", "yaw_deg", "sigma")}
        meta["osm_frame"] = "map-frame lat/lon (moved with T_etrs89_map)" if Georef(geo).anchored else \
            "OSM lat/lon as published (no accepted T_etrs89_map)"
    if os.path.exists(cover_src):
        meta["cover"] = "cover.geojson"     # polygons, property cover_class (cubierto / interior): a subtle overlay
    with open(os.path.join(tmp, "meta.json"), "w") as f:
        json.dump(meta, f, indent=1)
    if os.path.exists(out):
        shutil.rmtree(out)
    os.rename(tmp, out)
    size = sum(os.path.getsize(os.path.join(r, n)) for r, _, fs in os.walk(out) for n in fs)
    log("  web map written to %s (%.1f MB, %d tiles, OSM features %s)" % (
        out, size / 1e6, sum(sum(v.values()) for v in tiles.values()), osm_n))
    return out, meta
