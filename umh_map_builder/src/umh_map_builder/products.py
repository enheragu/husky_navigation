"""Map products of a map version (the planners' inputs): 2.5D elevation tiles, traversability tiles, whole-map global
costmap (map_server), path graph (GeoJSON + YAML), renders and a report, written to <version>/products/.

Inputs are the version's own outputs only: the 0.2 m voxel tiles (z, reflectivity, intensity, count, observations,
sessions) and the corrected base_link trajectories (footprint sweeps = driven cells, and ground hints). The algorithms
live in elevation.py / traversability.py / pathgraph.py and know nothing about map versions.

Layout (<version>/products/):
  manifest.yaml             format umh_map_products/1, parameters, inputs, layer semantics, sizes, runtime, summary
  report.md                 summary tables (driven cells, classes, graph)
  elevation/index.yaml      grid + layer description; elev_<ix>_<iy>.npz per 50 m tile (same tiling as tiles/)
  traversability/index.yaml trav_<ix>_<iy>.npz per tile
  costmap/global_costmap.png + .yaml        map_server `mode: raw`: 0..99 cost, 100 lethal, 255 unknown
  costmap/global_occupancy.png + .yaml      trinary fallback (black lethal, white traversable, grey unknown)
  navgrid/navgrid.npz, navgrid.yaml         confidence that the robot can drive each 0.2 m cell (navgrid.py)
  path_graph/path_graph.geojson, path_graph.yaml
  web/                      web map for the navigation GUI (XYZ tiles, small graph and OSM GeoJSON; webmap.py)
  top_*.png                 renders
"""
import copy
import csv
import datetime
import os
import resource
import shutil
import time

import numpy as np
import yaml

from . import __version__
from . import covered as CV
from . import elevation as E
from . import navgrid as NG
from . import pathgraph as PG
from . import surface_map as SM
from . import traversability as T
from .geodesy import EnuFrame
from .mapgen import read_pcd

PRODUCT_DEFAULTS = {
    "robot": {"length_m": 0.99, "width_m": 0.67, "base_height_m": 0.132,   # Husky A200 (URDF base_footprint)
              "core_margin_m": 0.1},                                       # footprint shrunk for hints / validation
    "grid": {"res_m": 0.2, "tile_m": 50.0, "max_block_m": 400.0, "block_margin_m": 40.0},
    "elevation": {},        # overrides of elevation.ELEVATION_DEFAULTS
    "traversability": {},   # overrides of traversability.TRAV_DEFAULTS
    "costmap": {"enable": True},
    "navgrid": {},          # overrides of navgrid.NAVGRID_DEFAULTS (enable: false skips it)
    "graph": {},            # overrides of pathgraph.GRAPH_DEFAULTS
    "web": {},              # overrides of webmap.WEB_DEFAULTS (enable: false skips the web map)
    "renders": True,
    "surface_raster": {},   # overrides of surface_map.RASTER_DEFAULTS (versions with a surface/ folder)
    "semistatic_margin_m": 0.0,    # free evidence = session footprints (shrunk by this) where the robot body was
    "cover": {},            # overrides of covered.COVER_DEFAULTS (enable: true -> cover layer, edge classes, zones)
    "zones": {},            # overrides of covered.ZONE_DEFAULTS (fine-map zones, written with the cover layer)
    "conflicts": {"enable": True, "halfwidth_m": 0.335},   # report driven edges with lethal cells in their swept path
}
SURFACE_LAYERS = {   # elevation layers of versions whose sessions carry the close-range surface stream
    "n_close": ("uint16", "obs", "close-range (2.5-6 m) observations of the cell (scans)"),
    "refl_close": ("float16", "", "median range-normalised Ouster reflectivity at 2.5-6 m (paving ~2-8, lawn 11-14)"),
    "tex_close": ("float16", "m", "median ring texture (second difference of z along a beam) at 2.5-6 m"),
    "z_close": ("float32", "m", "ground height in the map frame from the close-range observations"),
}
COVER_LAYER = {"cover": ("uint8", "", "0 exterior / unknown, 1 covered (roof / ceiling <= 4.5 m overhead), 2 interior "
                                      "(covered and enclosed by walls)")}

ELEV_LAYERS = {  # name: (dtype, unit, meaning)
    "ground_z": ("float32", "m", "ground height in the map frame (NaN: unknown)"),
    "ground_src": ("uint8", "", "0 unknown, 1 observed (traced from the robot footprint), 2 filled from neighbours "
                                "(<= fill_max_m), 3 robot footprint without mapped ground"),
    "obstacle_h": ("float16", "m", "highest point above the ground within the body band (ground_band, robot height "
                                   "+ margin]; NaN none"),
    "overhang_h": ("float16", "m", "lowest point above the body band (canopy, ceiling, lintel) above the ground; NaN none"),
    "top_h": ("float16", "m", "highest point of the column above the ground"),
    "n_ground": ("uint16", "points", "raw points (voxel counts) in the ground band"),
    "n_obstacle": ("uint16", "points", "raw points in the body band"),
    "nv_obstacle": ("uint16", "voxels", "map voxels in the body band"),
    "n_overhang": ("uint16", "points", "raw points above the body band"),
    "obs": ("uint16", "", "sum of the voxels' range-image observations (confidence)"),
    "sessions": ("uint8", "", "max number of sessions that saw a voxel of the cell"),
    "refl": ("float16", "", "mean Ouster reflectivity of the ground-band voxels"),
    "intensity": ("float16", "", "mean Ouster intensity of the ground-band voxels"),
    "driven": ("uint8", "sessions", "number of sessions whose footprint (length x width) covered the cell centre"),
}
TRAV_LAYERS = {
    "cls": ("uint8", "", "0 unknown, 1 free, 2 costly, 3 lethal"),
    "reasons": ("uint16", "bits", "1 obstacle, 2 step, 4 slope, 8 rough, 16 nonpaved, 32 no_ground, 64 soft_slope, "
                                  "128 soft_rough, 256 surface_uncertain, 512 low_obs, 1024 driven"),
    "cost": ("uint8", "", "0..99 traversal cost, 100 lethal, 255 unknown"),
    "surface": ("uint8", "", "0 unknown, 1 paved (grown from driven cells), 2 unpaved (rough / vegetation), "
                             "3 uncertain"),
    "slope_deg": ("float16", "deg", "slope of the 1 m plane fit"),
    "rough_m": ("float16", "m", "RMS residual of the ground cells to the 1 m plane"),
    "step_m": ("float16", "m", "height jump to the 8 neighbours (k-th largest, k = step_min_neighbours)"),
    "step2_m": ("float16", "m", "largest height jump within 0.4 m"),
    "drop_m": ("float16", "m", "largest downward jump within 0.4 m"),
    "clearance_m": ("float16", "m", "distance to the nearest lethal cell (capped 10 m)"),
}


def merged_params(user=None):
    p = copy.deepcopy(PRODUCT_DEFAULTS)
    for k, v in (user or {}).items():
        if isinstance(v, dict) and isinstance(p.get(k), dict):
            p[k].update(v)
        else:
            p[k] = v
    return p


# ------------------------------------------------------------------------------------------------- inputs
def load_inputs(vdir):
    with open(os.path.join(vdir, "manifest.yaml")) as f:
        man = yaml.safe_load(f)
    with open(os.path.join(vdir, "georef.yaml")) as f:
        geo = yaml.safe_load(f)
    with open(os.path.join(vdir, "tiles", "index.yaml")) as f:
        tidx = yaml.safe_load(f)
    tiles = tidx["tiles"]
    if isinstance(tiles, dict):
        tiles = list(tiles.values())
    traj = {}
    for s in man["sessions"]:
        fn = os.path.join(vdir, "trajectories", "%s_base_link.csv" % s["name"])
        with open(fn) as f:
            rows = list(csv.DictReader(f))
        traj[s["name"]] = np.array([[float(r["stamp"]), float(r["x"]), float(r["y"]), float(r["z"]),
                                     np.radians(float(r["yaw_deg"]))] for r in rows])
    return man, geo, tidx, tiles, traj


def session_poses(traj, step=0.1):
    """Densified (x, y, yaw, z) base_link poses of one session."""
    t = traj
    return T.densify_poses(t[:, 1], t[:, 2], t[:, 4], step=step, max_gap=3.0, z=t[:, 3])


class TileSource(object):
    """Points of the map version's voxel tiles in a box (with a small LRU of decoded tiles)."""

    def __init__(self, vdir, tiles, tile_m, cache=12):
        self.vdir, self.tile_m = vdir, float(tile_m)
        self.files = {(int(t["ix"]), int(t["iy"])): t["file"] for t in tiles}
        self.cache, self.order, self.cap = {}, [], cache

    def tile(self, key):
        if key in self.cache:
            return self.cache[key]
        a = np.array(read_pcd(os.path.join(self.vdir, "tiles", self.files[key])))
        self.cache[key] = a
        self.order.append(key)
        while len(self.order) > self.cap:
            self.cache.pop(self.order.pop(0), None)
        return a

    def box(self, lo, hi):
        tm = self.tile_m
        out = []
        for ix in range(int(np.floor(lo[0] / tm)), int(np.floor((hi[0] - 1e-9) / tm)) + 1):
            for iy in range(int(np.floor(lo[1] / tm)), int(np.floor((hi[1] - 1e-9) / tm)) + 1):
                if (ix, iy) not in self.files:
                    continue
                a = self.tile((ix, iy))
                m = (a["x"] >= lo[0]) & (a["x"] < hi[0]) & (a["y"] >= lo[1]) & (a["y"] < hi[1])
                out.append(a[m])
        if not out:
            return None
        return np.concatenate(out)


def elevation_inputs(a):
    """Map-voxel record array -> keyword arguments of elevation.elevation_layers."""
    xyz = np.c_[a["x"], a["y"], a["z"]].astype(np.float64)
    return xyz, dict(weight=a["count"].astype(np.float64), support=a["observations"].astype(np.float64) + 1.0,
                     obs=a["observations"], sessions=a["sessions"],
                     attrs={"refl": a["reflectivity"].astype(np.float64), "intensity": a["intensity"].astype(np.float64)})


# ------------------------------------------------------------------------------------------------- tiles io
def _cast(a, dtype):
    dt = np.dtype(dtype)
    if dt.kind == "u":
        info = np.iinfo(dt)
        return np.clip(np.nan_to_num(np.round(a.astype(np.float64)), nan=0), 0, info.max).astype(dt)
    return a.astype(dt)


def write_tile_npz(path, layers, spec):
    arrs = {k: _cast(layers[k], spec[k][0]) for k in spec if k in layers}
    tmp = path + ".tmp.npz"
    np.savez_compressed(tmp, **arrs)
    os.replace(tmp, path)


def read_layers(vdir, kind, names=None, lo=None, hi=None, sub="products", optional=False):
    """Mosaic of product tiles (kind 'elevation' or 'traversability') over [lo, hi) (default: all tiles); optional:
    leave out the names these products do not have. Returns (GridSpec, dict name -> array (float layers as float32))."""
    d = os.path.join(vdir, sub, kind)
    with open(os.path.join(d, "index.yaml")) as f:
        idx = yaml.safe_load(f)
    res, tm, n = float(idx["res_m"]), float(idx["tile_m"]), int(idx["tile_cells"])
    tiles = idx["tiles"]
    keys = [(t["ix"], t["iy"]) for t in tiles]
    if lo is None:
        k = np.array(keys)
        lo, hi = k.min(0) * tm, (k.max(0) + 1) * tm
    grid = E.GridSpec.covering(lo, hi, res)
    spec = idx["layers"]
    names = list(spec) if names is None else [n for n in names if n in spec or not optional]
    out = {}
    for nm in names:
        dt = np.dtype(spec[nm]["dtype"])
        fill = np.nan if dt.kind == "f" else (255 if nm in ("cost",) else 0)
        out[nm] = np.full(grid.shape, fill, np.float32 if dt.kind == "f" else dt)
    for t in tiles:
        tg = E.GridSpec(t["ix"] * tm, t["iy"] * tm, res, n, n)
        tlo, thi = np.array([tg.x0, tg.y0]), np.array([tg.x0 + tm, tg.y0 + tm])
        if np.any(thi <= np.asarray(lo)) or np.any(tlo >= np.asarray(hi)):
            continue
        with np.load(os.path.join(d, t["file"])) as z:
            for nm in names:
                if nm not in z:
                    continue
                a = z[nm]
                a = a.astype(np.float32) if a.dtype.kind == "f" else a
                di, dj = tg.offset_of(grid)
                i0, j0 = max(di, 0), max(dj, 0)
                i1, j1 = min(di + n, grid.nx), min(dj + n, grid.ny)
                out[nm][j0:j1, i0:i1] = a[j0 - dj:j1 - dj, i0 - di:i1 - di]
    return grid, out


# ------------------------------------------------------------------------------------------------- costmap
def write_costmap(out_dir, grid, cost, name="global_costmap"):
    """map_server image + yaml. Raw: pixel = occupancy value (0..99 cost, 100 lethal, 255 = -1 unknown); read with
    `mode: raw` (map_server >= 1.16) and a costmap_2d static layer with trinary_costmap: false, lethal_cost_threshold:
    100, track_unknown_space: true. Trinary fallback: 0 = lethal (black), 254 = traversable, 205 = unknown."""
    from PIL import Image
    os.makedirs(out_dir, exist_ok=True)
    img = np.ascontiguousarray(np.flipud(cost).astype(np.uint8))   # image row 0 = top = max y
    Image.fromarray(img).save(os.path.join(out_dir, name + ".png"), optimize=True)
    meta = {"image": name + ".png", "resolution": grid.res, "origin": [grid.x0, grid.y0, 0.0], "negate": 0,
            "occupied_thresh": 0.65, "free_thresh": 0.196, "mode": "raw"}
    with open(os.path.join(out_dir, name + ".yaml"), "w") as f:
        yaml.safe_dump(meta, f, default_flow_style=None, sort_keys=False)
    tri = np.full(cost.shape, 205, np.uint8)
    tri[cost < 100] = 254
    tri[cost == 100] = 0
    Image.fromarray(np.ascontiguousarray(np.flipud(tri))).save(os.path.join(out_dir, "global_occupancy.png"), optimize=True)
    meta2 = dict(meta, image="global_occupancy.png", mode="trinary")
    with open(os.path.join(out_dir, "global_occupancy.yaml"), "w") as f:
        yaml.safe_dump(meta2, f, default_flow_style=None, sort_keys=False)


# ------------------------------------------------------------------------------------------------- main
def _peak_rss_mb():
    return resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0


def folder_size(path):
    tot = 0
    for root, _, files in os.walk(path):
        for f in files:
            tot += os.path.getsize(os.path.join(root, f))
    return tot


def outside_data(vdir, geo, grid, p, nav, log=print):
    """What the navigation grid takes from outside the map, each None when its file is missing: {photo, osm, perimeter}
    for navgrid.build and {name: file} of what was found."""
    import json
    from . import aerial as A
    from . import webmap
    from .anchoring import Reference
    from .geodesy import Georef
    georef = Georef(geo)
    ref_dir = os.path.join(os.path.dirname(os.path.normpath(vdir)), "cache", "reference")
    data, src = {"photo": None, "osm": None, "perimeter": None}, {}
    ap = E.merged(nav["aerial"], A.AERIAL_DEFAULTS)
    ref = Reference.find(ref_dir) if nav["photo"] else None
    if ref is not None and ref.has_ortho:
        data["photo"] = A.photo_on_grid(ref, georef, grid, ap["photo_shift_m"])
        src["photo"] = ref.meta["ortho"].get("source", "orthophoto")
    osm = webmap.osm_cache_path(vdir, p["web"])
    if nav["osm"] and os.path.exists(osm):
        with open(osm) as f:
            data["osm"] = A.osm_layer(json.load(f), georef, grid, ap)
        src["osm"] = os.path.basename(osm)
    doc, rings = A.read_perimeter(ref_dir, georef)
    if rings:
        data["perimeter"], src["perimeter"] = rings, doc.get("source", A.PERIMETER)
    log("  navgrid: from outside the map: %s" % (sorted(src) or "nothing"))
    return data, src


def write_navgrid(vdir, out, p, names, traj, geo, log=print):
    """<out>/navgrid from the product tiles of <out>, the trajectories and the reference data of the map root. Returns
    (parameters, summary)."""
    sub = os.path.relpath(out, vdir)
    np_ = NG.merged(dict({k: v for k, v in p["traversability"].items() if k == "surface_close_unpaved_max_cover"},
                         **p["navgrid"]))
    grid, L = read_layers(vdir, "traversability", NG.INPUTS["traversability"], sub=sub, optional=True)
    L.update(read_layers(vdir, "elevation", NG.INPUTS["elevation"], (grid.x0, grid.y0),
                         (grid.x0 + grid.nx * grid.res, grid.y0 + grid.ny * grid.res), sub=sub,
                         optional=True)[1])
    data, src = outside_data(vdir, geo, grid, p, np_, log)
    limit = bool(np_["perimeter_limit"] and data["perimeter"])
    layers, info = NG.build(grid, L, {nm: traj[nm] for nm in names}, p["robot"], np_, log=log, **data)
    NG.write(os.path.join(out, "navgrid"), grid, layers, _plain({
        "format": NG.FORMAT, "map_version": os.path.basename(os.path.normpath(vdir)), "frame": "map",
        "georef": geo["enu_origin"], "known_min": np_["known_min"], "use_min": np_["use_min"], "grid": grid.as_dict(),
        "array_layout": "(ny, nx) uint8, row j = y (north), column i = x (east), row 0 = south",
        "perimeter": {"limit": limit, "margin_m": np_["perimeter_margin_m"], "source": src.get("perimeter")},
        "evidence": {k: src.get(k) for k in ("photo", "osm")},
        "layers": NG.LAYERS, "kinds": {str(k): v for k, v in NG.KIND_NAMES.items()}, "sessions": names, "params": np_,
        "summary": info}))
    return np_, info


def rebuild_navgrid(vdir, params=None, log=print, out_dir=None):
    """Recomputes only the navigation grid (+ web map, manifest summary) from existing product tiles."""
    p = merged_params(params)
    out = out_dir or os.path.join(vdir, "products")
    tic = time.time()
    man, geo, _, _, traj = load_inputs(vdir)
    np_, info = write_navgrid(vdir, out, p, [s["name"] for s in man["sessions"]], traj, geo, log)
    secs = round(time.time() - tic, 1)
    if p["web"].get("enable", True):
        from . import webmap
        webmap.build_web(vdir, p["web"], log=log, products_dir=out)
    with open(os.path.join(out, "manifest.yaml")) as f:
        manifest = yaml.safe_load(f)
    manifest["summary"]["navgrid"] = info
    manifest["params"]["navgrid"] = np_
    manifest["timings_s"]["navgrid_s"] = secs
    for k in ("navgrid", "web"):
        if os.path.isdir(os.path.join(out, k)):
            manifest["sizes_bytes"][k] = folder_size(os.path.join(out, k))
    tmp = os.path.join(out, "manifest.yaml.tmp")
    with open(tmp, "w") as f:
        yaml.safe_dump(_plain(manifest), f, default_flow_style=None, sort_keys=False, width=120)
    os.replace(tmp, os.path.join(out, "manifest.yaml"))
    log("navigation grid rebuilt in %s (%.0f s + web map %.0f s, peak RSS %.0f MB)" % (
        out, secs, time.time() - tic - secs, _peak_rss_mb()))
    return info


def rebuild_graph(vdir, params=None, log=print, out_dir=None):
    """Recomputes only the path graph (+ renders, manifest summary) from existing product tiles (graph tuning)."""
    p = merged_params(params)
    out = out_dir or os.path.join(vdir, "products")
    tic = time.time()
    man, geo, tidx, tiles, traj = load_inputs(vdir)
    enu = EnuFrame.from_dict(geo["enu_origin"])
    sub = os.path.relpath(out, vdir)
    grid, L = read_layers(vdir, "traversability", sub=sub)
    _, L2 = read_layers(vdir, "elevation", ["ground_z", "overhang_h", "obstacle_h", "driven"], sub=sub)
    L.update(L2)
    rob = p["robot"]
    names = [s["name"] for s in man["sessions"]]
    poses = {nm: session_poses(traj[nm]) for nm in names}
    per_session = {nm: T.sweep_footprint(poses[nm][:, :3], grid, rob["length_m"], rob["width_m"]) for nm in names}
    gparams = dict(p["graph"])
    gparams.setdefault("robot_width_m", rob["width_m"])
    graph = PG.build_graph(grid, L, per_session, poses, gparams, log=log)
    meta = {"map_version": os.path.basename(vdir), "frame": "map", "georef": geo["enu_origin"], "sessions": names}
    PG.write_geojson(os.path.join(out, "path_graph", "path_graph.geojson"), graph, enu, meta)
    PG.write_yaml(os.path.join(out, "path_graph", "path_graph.yaml"), graph, meta)
    with open(os.path.join(out, "manifest.yaml")) as f:
        manifest = yaml.safe_load(f)
    manifest["summary"]["graph"] = PG.graph_summary(graph)
    manifest["params"]["graph"] = PG.merged(gparams)
    manifest["timings_s"]["graph_s"] = round(time.time() - tic, 1)
    manifest["sizes_bytes"]["path_graph"] = folder_size(os.path.join(out, "path_graph"))
    with open(os.path.join(out, "manifest.yaml"), "w") as f:
        yaml.safe_dump(_plain(manifest), f, default_flow_style=None, sort_keys=False, width=120)
    write_report(os.path.join(out, "report.md"), manifest)
    if p.get("renders", True):
        render_overviews(out, grid, L, traj, graph)
    if p["web"].get("enable", True):
        from . import webmap
        webmap.build_web(vdir, p["web"], log=log, products_dir=out)
    log("path graph rebuilt in %s (%.0f s): %s" % (out, time.time() - tic, PG.graph_summary(graph)))
    return graph


def build_products(vdir, params=None, log=print, out_dir=None):
    """Builds all products of the map version folder vdir into vdir/products (or out_dir), atomically replaced."""
    p = merged_params(params)
    tic = time.time()
    timings = {}
    man, geo, tidx, tiles, traj = load_inputs(vdir)
    enu = EnuFrame.from_dict(geo["enu_origin"])
    res, tm = float(p["grid"]["res_m"]), float(p["grid"]["tile_m"])
    tile_cells = int(round(tm / res))
    if abs(tile_cells * res - tm) > 1e-6:
        raise ValueError("tile_m must be a multiple of res_m")
    keys = np.array([[t["ix"], t["iy"]] for t in tiles])
    lo_all, hi_all = keys.min(0) * tm, (keys.max(0) + 1) * tm
    grid = E.GridSpec.covering(lo_all, hi_all, res)
    names = [s["name"] for s in man["sessions"]]
    log("products of %s: %d sessions, %d tiles, grid %s" % (os.path.basename(vdir), len(names), len(tiles), grid))
    # ---- driven cells and ground hints (whole map)
    t0 = time.time()
    rob = p["robot"]
    driven = np.zeros(grid.shape, np.uint8)
    per_session = {}
    hs, hc = np.zeros(grid.shape), np.zeros(grid.shape)
    for nm in names:
        P = session_poses(traj[nm])
        m = T.sweep_footprint(P[:, :3], grid, rob["length_m"], rob["width_m"])
        core, hz = T.sweep_footprint(P[:, :3], grid, rob["length_m"], rob["width_m"], margin=rob["core_margin_m"],
                                     values=P[:, 3] - rob["base_height_m"])
        driven += m
        per_session[nm] = m
        ok = np.isfinite(hz)
        hs[ok] += hz[ok]
        hc[ok] += 1
    hint = np.where(hc > 0, hs / np.maximum(hc, 1), np.nan)
    free_ev = None
    if T.merged(p["traversability"], T.TRAV_DEFAULTS)["driven_semistatic"]:
        free_ev = np.zeros(grid.shape, bool)
        for nm in names:
            P = session_poses(traj[nm])
            free_ev |= T.sweep_footprint(P[:, :3], grid, rob["length_m"], rob["width_m"],
                                         margin=float(p["semistatic_margin_m"]))
    timings["driven_s"] = round(time.time() - t0, 1)
    surf_src = SM.SurfaceSource(vdir)
    elev_spec = dict(ELEV_LAYERS)
    if surf_src.ok:
        elev_spec.update(SURFACE_LAYERS)
        log("  close-range surface cells: %d tiles (%s)" % (len(surf_src.tiles), surf_src.dir))
    # ---- blocks
    src = TileSource(vdir, tiles, float(tidx.get("tile_m", tm)))
    mb, mg = float(p["grid"]["max_block_m"]), float(p["grid"]["block_margin_m"])
    nbx = max(1, int(np.ceil((hi_all[0] - lo_all[0]) / mb)))
    nby = max(1, int(np.ceil((hi_all[1] - lo_all[1]) / mb)))
    # block edges on tile boundaries
    bx = np.unique(np.round(np.linspace(lo_all[0], hi_all[0], nbx + 1) / tm) * tm)
    by = np.unique(np.round(np.linspace(lo_all[1], hi_all[1], nby + 1) / tm) * tm)
    ep = dict(p["elevation"], res_m=res)
    tp = dict(p["traversability"])
    tpm = T.merged(tp, T.TRAV_DEFAULTS)
    cover_p = CV.merged(p["cover"])
    # the close-range unpaved decision is limited to cover <= surface_close_unpaved_max_cover: per block cover layer
    # (the block margin holds the cover's windows and 8 m rays; checked against the whole-map layer below)
    block_cover = None
    if surf_src.ok and tpm["surface_close_enable"] and int(tpm["surface_close_unpaved_max_cover"]) < CV.COVER_INTERIOR:
        block_cover = np.zeros(grid.shape, np.uint8)
    mosaic = {}
    for nm, (dt, _, _) in list(elev_spec.items()) + list(TRAV_LAYERS.items()):
        dt = np.dtype(dt)
        mosaic[nm] = np.full(grid.shape, np.nan if dt.kind == "f" else (255 if nm == "cost" else 0),
                             np.float32 if dt.kind == "f" else dt)
    mosaic["surface_contrast"] = np.full(grid.shape, np.nan, np.float32)
    hint_shifts = []
    t_elev = t_trav = 0.0
    for i in range(len(bx) - 1):
        for j in range(len(by) - 1):
            blo, bhi = np.array([bx[i], by[j]]), np.array([bx[i + 1], by[j + 1]])
            glo, ghi = blo - mg, bhi + mg
            pts = src.box(glo, ghi)
            if pts is None or len(pts) == 0:
                continue
            g = E.GridSpec.covering(glo, ghi, res)
            xyz, kw = elevation_inputs(pts)
            t0 = time.time()
            el = E.elevation_layers(xyz, g, ep, ground_hint=g.crop_from(grid, hint, np.nan), **kw)
            dt_e = time.time() - t0
            t_elev += dt_e
            if "hint_shift_m" in el:
                hint_shifts.append(float(el.pop("hint_shift_m")))
            el["driven"] = g.crop_from(grid, driven, 0)
            if surf_src.ok:
                el.update(SM.rasterise(surf_src.box(glo, ghi), g, el["ground_z"], p["surface_raster"]))
            t0 = time.time()
            cov = CV.cover_layer(g, el, cover_p) if block_cover is not None else None
            tr = T.classify(el, res, tp, driven=el["driven"],
                            free_evidence=None if free_ev is None else g.crop_from(grid, free_ev, False), cover=cov)
            dt_t = time.time() - t0
            t_trav += dt_t
            # paste the block interior
            inner = E.GridSpec.covering(blo, bhi, res)
            di, dj = inner.offset_of(g)
            gi, gj = inner.offset_of(grid)
            if cov is not None:
                block_cover[gj:gj + inner.ny, gi:gi + inner.nx] = cov[dj:dj + inner.ny, di:di + inner.nx]
            for nm in mosaic:
                srcl = el.get(nm, tr.get(nm))
                if srcl is None:
                    continue
                part = srcl[dj:dj + inner.ny, di:di + inner.nx]
                if mosaic[nm].dtype.kind == "u" and part.dtype != mosaic[nm].dtype:
                    part = _cast(part, mosaic[nm].dtype)
                mosaic[nm][gj:gj + inner.ny, gi:gi + inner.nx] = part
            log("  block %d,%d: %d voxels, elevation %.1f s, traversability %.1f s" % (i, j, len(pts), dt_e, dt_t))
            del el, tr, pts, xyz
    timings["elevation_s"], timings["traversability_s"] = round(t_elev, 1), round(t_trav, 1)
    # ---- clearance (whole map: distances do not stop at block seams)
    lethal = mosaic["cls"] == T.LETHAL
    mosaic["clearance_m"] = T.clearance(lethal, res)
    trav_spec = dict(TRAV_LAYERS)
    if cover_p["enable"]:
        t0 = time.time()
        mosaic["cover"] = CV.cover_layer(grid, mosaic, cover_p)
        trav_spec.update(COVER_LAYER)
        timings["cover_s"] = round(time.time() - t0, 1)
    close_cover = None
    if block_cover is not None:
        close_cover = {"unpaved_max_cover": int(tpm["surface_close_unpaved_max_cover"]),
                       "cells_above": int(np.sum(block_cover > tpm["surface_close_unpaved_max_cover"]))}
        if "cover" in mosaic:
            close_cover["block_vs_map_cover_mismatch_cells"] = int(np.sum(block_cover != mosaic["cover"]))
        log("  close-range unpaved decision limited to cover <= %d: %s" % (close_cover["unpaved_max_cover"], close_cover))
        del block_cover
    # ---- output folder
    out = out_dir or os.path.join(vdir, "products")
    tmp = out + ".tmp"
    if os.path.exists(tmp):
        shutil.rmtree(tmp)
    os.makedirs(tmp)
    t0 = time.time()
    written = {"elevation": [], "traversability": []}
    for t in tiles:
        ix, iy = int(t["ix"]), int(t["iy"])
        tg = E.GridSpec(ix * tm, iy * tm, res, tile_cells, tile_cells)
        sub = {nm: tg.crop_from(grid, mosaic[nm], np.nan if mosaic[nm].dtype.kind == "f" else 0) for nm in mosaic}
        if not (np.isfinite(sub["ground_z"]).any() or (sub["cls"] != T.UNKNOWN).any()):
            continue
        sub["cost"] = tg.crop_from(grid, mosaic["cost"], 255)
        for kind, spec, prefix in (("elevation", elev_spec, "elev"), ("traversability", trav_spec, "trav")):
            os.makedirs(os.path.join(tmp, kind), exist_ok=True)
            fn = "%s_%d_%d.npz" % (prefix, ix, iy)
            write_tile_npz(os.path.join(tmp, kind, fn), sub, spec)
            written[kind].append({"file": fn, "ix": ix, "iy": iy})
    for kind, spec in (("elevation", elev_spec), ("traversability", trav_spec)):
        idx = {"format": "umh_%s_tiles/1" % kind, "frame": "map", "res_m": res, "tile_m": tm, "tile_cells": tile_cells,
               "array_layout": "row j = y (north), column i = x (east); cell (i, j) of tile (ix, iy) covers "
                               "[ix*tile_m + i*res, +res) x [iy*tile_m + j*res, +res) (nav_msgs/OccupancyGrid order)",
               "naming": "%s_<ix>_<iy>.npz (numpy savez_compressed), ix = floor(x / tile_m)" %
                         ("elev" if kind == "elevation" else "trav"),
               "layers": {k: {"dtype": v[0], "unit": v[1], "meaning": v[2]} for k, v in spec.items()},
               "sessions": names, "tiles": written[kind]}
        with open(os.path.join(tmp, kind, "index.yaml"), "w") as f:
            yaml.safe_dump(idx, f, default_flow_style=None, sort_keys=False, width=120)
    timings["tiles_write_s"] = round(time.time() - t0, 1)
    if p["costmap"].get("enable", True):
        write_costmap(os.path.join(tmp, "costmap"), grid, mosaic["cost"])
    nav_p = {"enable": False}
    nav_info = None
    if NG.merged(p["navgrid"])["enable"]:
        t0 = time.time()
        nav_p, nav_info = write_navgrid(vdir, tmp, p, names, traj, geo, log)
        timings["navgrid_s"] = round(time.time() - t0, 1)
    # ---- path graph
    t0 = time.time()
    gparams = dict(p["graph"])
    gparams.setdefault("robot_width_m", rob["width_m"])
    graph = PG.build_graph(grid, mosaic, per_session, {nm: session_poses(traj[nm]) for nm in names}, gparams,
                           log=log)
    os.makedirs(os.path.join(tmp, "path_graph"), exist_ok=True)
    meta = {"map_version": os.path.basename(vdir), "frame": "map", "georef": geo["enu_origin"], "sessions": names}
    PG.write_geojson(os.path.join(tmp, "path_graph", "path_graph.geojson"), graph, enu, meta)
    PG.write_yaml(os.path.join(tmp, "path_graph", "path_graph.yaml"), graph, meta)
    timings["graph_s"] = round(time.time() - t0, 1)
    extra = {}
    if cover_p["enable"]:
        extra["zones"] = write_cover_outputs(tmp, vdir, grid, mosaic["cover"], enu, p["zones"], log)
    if p["conflicts"].get("enable"):
        extra["driven_conflicts"] = driven_conflicts(grid, mosaic, graph, p["conflicts"], tmp)
    # ---- summary
    summary = summarize(grid, mosaic, per_session, graph, hint_shifts)
    summary.update(extra)
    if nav_info:
        summary["navgrid"] = nav_info
    if close_cover is not None:
        summary["surface_close_cover"] = close_cover
    if p.get("renders", True):
        t0 = time.time()
        render_overviews(tmp, grid, mosaic, traj, graph)
        timings["renders_s"] = round(time.time() - t0, 1)
    if p["web"].get("enable", True):
        from . import webmap
        t0 = time.time()
        webmap.build_web(vdir, p["web"], log=log, products_dir=tmp)
        timings["web_s"] = round(time.time() - t0, 1)
    timings["total_s"] = round(time.time() - tic, 1)
    sizes = {k: folder_size(os.path.join(tmp, k)) for k in ("elevation", "traversability", "costmap", "navgrid", "path_graph", "web")
             if os.path.isdir(os.path.join(tmp, k))}
    manifest = {"format": "umh_map_products/1", "map_version": os.path.basename(vdir),
                "created_utc": datetime.datetime.utcnow().isoformat() + "Z",
                "software": {"package": "umh_map_builder", "version": __version__},
                "inputs": {"tiles": "tiles/index.yaml", "trajectories": ["trajectories/%s_base_link.csv" % n for n in names]},
                "grid": dict(grid.as_dict(), tile_m=tm),
                "params": {"products": p, "elevation": E.merged(ep), "traversability": T.merged(tp, T.TRAV_DEFAULTS),
                           "navgrid": nav_p, "graph": PG.merged(gparams)},
                "semantics": {"costmap": "0..99 traversal cost, 100 lethal, 255 unknown (no ground evidence); "
                                         "inscribed/inflation are left to the costmap_2d inflation layer"},
                "summary": summary, "timings_s": timings, "peak_rss_mb": round(_peak_rss_mb(), 0),
                "sizes_bytes": sizes}
    if surf_src.ok:
        manifest["inputs"]["surface"] = "surface/index.yaml"
    with open(os.path.join(tmp, "manifest.yaml"), "w") as f:
        yaml.safe_dump(_plain(manifest), f, default_flow_style=None, sort_keys=False, width=120)
    write_report(os.path.join(tmp, "report.md"), manifest)
    # ---- atomic swap
    old = out + ".old"
    if os.path.exists(old):
        shutil.rmtree(old)
    if os.path.exists(out):
        os.rename(out, old)
    os.rename(tmp, out)
    if os.path.exists(old):
        shutil.rmtree(old)
    log("products written to %s in %.0f s (peak RSS %.0f MB)" % (out, timings["total_s"], _peak_rss_mb()))
    return out, manifest


def write_cover_outputs(out, vdir, grid, cover, enu, zone_params, log=print):
    """cover.geojson (web / GUI) and zones.yaml (fine-map zones: covered areas + annotated points of
    <map_root>/annotations/pois.json re-projected onto this version) into the products folder."""
    import json
    from . import annotations as AN
    version = os.path.basename(os.path.normpath(vdir))
    with open(os.path.join(out, "cover.geojson"), "w") as f:
        json.dump(CV.cover_geojson(grid, cover, enu, version), f, separators=(",", ":"))
    pois = []
    ap = os.path.join(os.path.dirname(os.path.normpath(vdir)), "annotations", "pois.json")
    if os.path.exists(ap):
        kfs = AN.keyframes(vdir)
        for q in AN.load(ap).get("pois", []):
            if q.get("deleted"):
                continue
            r = AN.reproject(q, kfs, enu)
            if r.get("x") is not None:
                pois.append(dict(q, x=r["x"], y=r["y"]))
    zs = CV.zones(grid, cover, pois, zone_params)
    doc = {"format": "umh_zones/1", "frame": "map", "map_version": version,
           "note": "fine-map zones: the session logger keeps finer voxels of close points inside them "
                   "(map_session_logger recorder `fine`, zones.ZoneSet); covered areas buffered + annotated points",
           "zones": zs}
    with open(os.path.join(out, "zones.yaml"), "w") as f:
        yaml.safe_dump(doc, f, default_flow_style=None, sort_keys=False, width=200)
    a = float(np.sum(cover > 0)) * grid.res ** 2
    log("  cover: %.0f m2 covered (%.0f m2 interior), %d zones" % (a, float(np.sum(cover == CV.COVER_INTERIOR)) *
                                                                   grid.res ** 2, len(zs)))
    return {"covered_m2": round(a, 0), "interior_m2": round(float(np.sum(cover == CV.COVER_INTERIOR)) * grid.res ** 2, 0),
            "zones": len(zs), "zones_by_kind": {k: sum(1 for z in zs if z["kind"] == k) for k in set(z["kind"] for z in zs)}}


def driven_conflicts(grid, L, graph, params=None, out=None):
    """Driven edges whose swept path (centreline +- halfwidth_m: the robot body) contains lethal cells: list (edge,
    sessions, lethal cells, their reasons and positions) -> driven_conflicts.json + driven_conflicts.png in `out`.
    The graph and the costmap disagree there (the robot drove it, the costmap blocks it)."""
    import json
    p = {"halfwidth_m": 0.335}
    p.update(params or {})
    cls, reasons = L["cls"], L["reasons"]
    lethal = cls == T.LETHAL
    rows = []
    hw = float(p["halfwidth_m"])
    for e in graph["edges"]:
        if not e["driven"]:
            continue
        cells, d = T.swept_hits(np.asarray(e["points"])[:, :2], grid, lethal, hw)
        if not len(cells):
            continue
        cx, cy = grid.x0 + (cells[:, 1] + 0.5) * grid.res, grid.y0 + (cells[:, 0] + 0.5) * grid.res
        rs = reasons[cells[:, 0], cells[:, 1]]
        rows.append({"edge": int(e["id"]), "sessions": e.get("session_names", []), "length_m": round(e["length_m"], 1),
                     "lethal_cells": len(cells), "min_dist_m": round(float(d.min()), 2),
                     "reasons": {T.REASON_NAMES[b]: int(np.sum((rs & b) > 0)) for b in
                                 (T.R_OBSTACLE, T.R_STEP, T.R_SLOPE, T.R_ROUGH, T.R_NONPAVED)},
                     "where": [round(float(np.mean(cx)), 1), round(float(np.mean(cy)), 1)],
                     "cells_xy": [[round(float(a), 1), round(float(b), 1)] for a, b in zip(cx[:50], cy[:50])]})
    rows.sort(key=lambda q: -q["lethal_cells"])
    summary = {"driven_edges": sum(1 for e in graph["edges"] if e["driven"]), "edges_with_lethal": len(rows),
               "lethal_cells": int(sum(q["lethal_cells"] for q in rows)), "halfwidth_m": hw}
    if out is not None:
        with open(os.path.join(out, "driven_conflicts.json"), "w") as f:
            json.dump({"summary": summary, "edges": rows}, f, indent=1)
        if rows:
            _render_conflicts(os.path.join(out, "driven_conflicts.png"), grid, L, graph, rows)
    return summary


def _render_conflicts(path, grid, L, graph, rows, n_max=12, box_m=12.0):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    k = min(len(rows), n_max)
    nc = min(4, k)
    nr = int(np.ceil(k / nc))
    fig, axs = plt.subplots(nr, nc, figsize=(4.2 * nc, 4.2 * nr), squeeze=False)
    rgb = class_rgb(L["cls"], L["reasons"], L["surface"])
    for a in range(nr * nc):
        ax = axs[a // nc][a % nc]
        if a >= k:
            ax.axis("off")
            continue
        q = rows[a]
        x, y = q["where"]
        ax.imshow(rgb, origin="lower", extent=grid.extent, interpolation="nearest")
        for e in graph["edges"]:
            P = np.asarray(e["points"])
            ax.plot(P[:, 0], P[:, 1], "-", color="tab:green" if e["driven"] else "tab:orange", lw=1.2)
        C = np.asarray(q["cells_xy"])
        ax.plot(C[:, 0], C[:, 1], "s", mfc="none", mec="tab:red", ms=4)
        ax.set_xlim(x - box_m / 2, x + box_m / 2)
        ax.set_ylim(y - box_m / 2, y + box_m / 2)
        ax.set_title("edge %d: %d lethal cells (%s)" % (q["edge"], q["lethal_cells"],
                                                       ",".join(k_ for k_, v in q["reasons"].items() if v)), fontsize=8)
        ax.set_aspect("equal")
    fig.tight_layout()
    fig.savefig(path, dpi=90)
    plt.close(fig)


def _plain(o):
    if isinstance(o, dict):
        return {str(k): _plain(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_plain(v) for v in o]
    if isinstance(o, np.generic):
        return o.item()
    if isinstance(o, float):
        return round(o, 6)
    return o


def summarize(grid, mosaic, per_session, graph, hint_shifts):
    cls = mosaic["cls"]
    reasons = mosaic["reasons"]
    s = {"cells": int(cls.size), "class_cells": {T.CLASS_NAMES[k]: int((cls == k).sum()) for k in range(4)},
         "surface_cells": {T.SURF_NAMES[k]: int((mosaic["surface"] == k).sum()) for k in range(4)},
         "hint_shift_m": [round(v, 3) for v in hint_shifts]}
    d = {}
    for nm, m in list(per_session.items()) + [("all", np.any(np.stack(list(per_session.values())), 0))]:
        c = cls[m]
        r = reasons[m]
        blocked = (c == T.LETHAL) | (c == T.UNKNOWN)
        d[nm] = {"cells": int(m.sum()), "blocked_pct": round(100.0 * blocked.mean(), 2),
                 "lethal_pct": round(100.0 * (c == T.LETHAL).mean(), 2),
                 "unknown_pct": round(100.0 * (c == T.UNKNOWN).mean(), 2),
                 "lethal_reasons_pct": {T.REASON_NAMES[b]: round(100.0 * (((r & b) > 0) & (c == T.LETHAL)).mean(), 2)
                                        for b in (T.R_OBSTACLE, T.R_STEP, T.R_SLOPE, T.R_ROUGH, T.R_NONPAVED)}}
    s["driven_cells"] = d
    s["graph"] = PG.graph_summary(graph)
    return s


def write_report(path, man):
    s = man["summary"]
    L = ["# Map products %s" % man["map_version"], "",
         "Generated %s, total %.0f s, peak RSS %.0f MB." % (man["created_utc"], man["timings_s"]["total_s"], man["peak_rss_mb"]),
         "", "## Driven cells (robot footprint along the corrected trajectories)", "",
         "| session | cells | blocked % | lethal % | unknown % | obstacle | step | slope | rough | nonpaved |",
         "|---|---|---|---|---|---|---|---|---|---|"]
    for nm, d in s["driven_cells"].items():
        r = d["lethal_reasons_pct"]
        L.append("| %s | %d | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f |" % (
            nm, d["cells"], d["blocked_pct"], d["lethal_pct"], d["unknown_pct"], r["obstacle"], r["step"], r["slope"],
            r["rough"], r["nonpaved"]))
    L += ["", "## Classes (cells)", "", "```", yaml.safe_dump(s["class_cells"], default_flow_style=False).strip(),
          yaml.safe_dump(s["surface_cells"], default_flow_style=False).strip(), "```", "",
          "## Navigation grid (m2 by kind)", "", "```",
          yaml.safe_dump(s.get("navgrid") or "none", default_flow_style=False).strip(), "```", "",
          "## Path graph", "", "```", yaml.safe_dump(s["graph"], default_flow_style=False).strip(), "```", "",
          "## Sizes (bytes)", "", "```", yaml.safe_dump(man["sizes_bytes"], default_flow_style=False).strip(), "```",
          "", "## Timings (s)", "", "```", yaml.safe_dump(man["timings_s"], default_flow_style=False).strip(), "```", ""]
    with open(path, "w") as f:
        f.write("\n".join(L))


def class_rgb(cls, reasons, surface):
    img = np.zeros(cls.shape + (3,), np.float32)
    img[cls == T.UNKNOWN] = (0.78, 0.78, 0.82)
    img[cls == T.FREE] = (1.0, 1.0, 1.0)
    img[cls == T.COSTLY] = (1.0, 0.86, 0.45)
    img[cls == T.LETHAL] = (0.35, 0.0, 0.0)
    only = lambda b: (cls == T.LETHAL) & ((reasons & b) > 0) & ((reasons & T.R_OBSTACLE) == 0)  # noqa: E731
    img[only(T.R_STEP)] = (0.85, 0.1, 0.85)
    img[only(T.R_SLOPE) | only(T.R_ROUGH)] = (0.55, 0.3, 0.8)
    img[(cls == T.LETHAL) & ((reasons & (T.LETHAL_REASONS & ~T.R_NONPAVED)) == 0)] = (0.25, 0.6, 0.25)
    return img


def render_overviews(out, grid, mosaic, traj, graph):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ext = grid.extent
    fig, ax = plt.subplots(figsize=(22, 13))
    ax.imshow(class_rgb(mosaic["cls"], mosaic["reasons"], mosaic["surface"]), origin="lower", extent=ext,
              interpolation="nearest")
    for nm, t in traj.items():
        ax.plot(t[:, 1], t[:, 2], "-", lw=0.6, color="tab:blue")
    PG.plot_graph(ax, graph)
    ax.set_title("traversability: white free, yellow costly, grey unknown, dark red obstacle, magenta step, purple "
                 "slope/rough, green non-paved; blue trajectories; graph: green driven, orange inferred edges")
    ax.set_aspect("equal")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "top_traversability.png"), dpi=110)
    plt.close(fig)
    fig, ax = plt.subplots(figsize=(22, 13))
    G = mosaic["ground_z"]
    ok = np.isfinite(G)
    if ok.any():
        gy, gx = np.gradient(np.where(ok, G, np.nanmedian(G[ok])), grid.res)
        shade = np.clip(0.75 + 0.6 * (-gx - gy) / np.sqrt(2), 0, 1)
        vmin, vmax = np.nanpercentile(G[ok], [1, 99])
        rgb = plt.get_cmap("terrain")((np.clip(G, vmin, vmax) - vmin) / max(vmax - vmin, 1e-6))[..., :3] * shade[..., None]
        rgb[~ok] = 1.0
        ax.imshow(rgb, origin="lower", extent=ext, interpolation="nearest")
        ov = np.isfinite(mosaic["overhang_h"]) & ok
        ax.contour(np.linspace(ext[0], ext[1], grid.nx), np.linspace(ext[2], ext[3], grid.ny), ov.astype(float),
                   [0.5], colors="k", linewidths=0.3)
    ax.set_title("ground height (hill-shaded, %.1f..%.1f m); black contours: overhang above (canopy, roofs)" % (vmin, vmax)
                 if ok.any() else "ground")
    ax.set_aspect("equal")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "top_elevation.png"), dpi=110)
    plt.close(fig)
