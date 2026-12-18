"""Aerial photo background of the GUI (ROS-free; Python 3.8+): PNOA orthophoto of the Spanish IGN, as a small offline
tile cache of the campus stored with the map data, so the robot's router needs no internet.

Source: IGN WMS https://www.ign.es/wms-inspire/pnoa-ma, layer OI.OrthoimageCoverage (EPSG:3857, JPEG), licence CC BY
4.0, attribution «PNOA cedido por © Instituto Geográfico Nacional de España».

Cache: <map_root>/cache/pnoa/{z}/{x}/{y}.jpg (XYZ / slippy-map numbering, 256 px) + meta.json (bounds, zooms, source,
licence, when). Shared by every map version (the photo does not depend on our map). The GUI serves it at
/basemap/pnoa/{z}/{x}/{y}.jpg; without a cache the page asks the WMS itself (the phone / laptop may have internet even
when the robot has not).

    python3 -m nav_gui.basemap fetch --map-root "$NAV_MAP_ROOT" [--version v0005]
        [--zmin 16] [--zmax 20] [--pad-m 60] [--rate-s 1.2]
fetches the tiles of the map version's bounds and the limits of the campus (+ pad) once, slowly (one request every rate_s, each for
a block of up to 8 x 8 tiles), skipping the ones already there; a generic client name, nothing else is sent. Needs Pillow.
"""
import argparse
import io
import json
import math
import os
import sys
import time
import urllib.request

WMS = "https://www.ign.es/wms-inspire/pnoa-ma"
LAYER = "OI.OrthoimageCoverage"
ATTRIBUTION = "PNOA cedido por © Instituto Geográfico Nacional de España"
LICENSE = "CC BY 4.0"
USER_AGENT = "nav-gui-basemap/1.0 (offline tile cache)"
R_EARTH = 6378137.0
BLOCK = 8                                # tiles per side of a request
HALF = math.pi * R_EARTH                 # EPSG:3857 half extent (m)


def tile_xy(lat, lon, z):
    """XYZ tile containing (lat, lon) at zoom z."""
    n = 2 ** z
    x = (lon + 180.0) / 360.0 * n
    la = math.radians(lat)
    y = (1.0 - math.log(math.tan(la) + 1.0 / math.cos(la)) / math.pi) / 2.0 * n
    return int(math.floor(x)), int(math.floor(y))


def tile_bbox_3857(z, x, y):
    """(minx, miny, maxx, maxy) of an XYZ tile in EPSG:3857 metres."""
    size = 2.0 * HALF / 2 ** z
    minx = -HALF + x * size
    maxy = HALF - y * size
    return minx, maxy - size, minx + size, maxy


def tiles_in(bounds, z):
    """bounds [[south, west], [north, east]] -> XYZ tiles (x, y) covering it at zoom z."""
    (s, w), (n, e) = bounds
    x0, y0 = tile_xy(n, w, z)
    x1, y1 = tile_xy(s, e, z)
    return [(x, y) for x in range(x0, x1 + 1) for y in range(y0, y1 + 1)]


def padded(bounds, pad_m):
    (s, w), (n, e) = bounds
    dlat = pad_m / 110540.0
    dlon = pad_m / (111320.0 * math.cos(math.radians((s + n) / 2.0)))
    return [[s - dlat, w - dlon], [n + dlat, e + dlon]]


def wms_url(z, x, y, size=256, nx=1, ny=1):
    """GetMap of the nx x ny tiles whose north-west one is (x, y)."""
    b = tile_bbox_3857(z, x, y)
    e = tile_bbox_3857(z, x + nx - 1, y + ny - 1)
    b = (b[0], e[1], e[2], b[3])
    return ("%s?SERVICE=WMS&VERSION=1.3.0&REQUEST=GetMap&LAYERS=%s&STYLES=&CRS=EPSG:3857&BBOX=%.3f,%.3f,%.3f,%.3f"
            "&WIDTH=%d&HEIGHT=%d&FORMAT=image/jpeg" % (WMS, LAYER, b[0], b[1], b[2], b[3], size * nx, size * ny))


def cache_dir(map_root):
    return os.path.join(map_root, "cache", "pnoa")


def cache_info(map_root):
    """What the page needs to use the cache ({url, zmin, zmax, bounds, attribution, tiles}) or None (no cache)."""
    d = cache_dir(map_root)
    try:
        with open(os.path.join(d, "meta.json")) as f:
            m = json.load(f)
    except (OSError, ValueError):
        return None
    if not m.get("tiles"):
        return None
    return {"url": "/basemap/pnoa/{z}/{x}/{y}.jpg", "zmin": m.get("zmin"), "zmax": m.get("zmax"),
            "bounds": m.get("bounds"), "attribution": m.get("attribution", ATTRIBUTION), "tiles": m.get("tiles")}


def online_info():
    """The page asks the WMS itself (no offline cache)."""
    return {"wms": WMS, "layer": LAYER, "attribution": ATTRIBUTION}


def fetch(map_root, bounds, zmin=16, zmax=20, rate_s=1.2, log=print, opener=None):
    """Fetch the missing tiles of bounds (already padded) for zooms zmin..zmax into the cache; one request (a block of
    tiles) at a time, at most one every rate_s seconds. Writes meta.json at the end. Returns the meta dict."""
    from PIL import Image
    d = cache_dir(map_root)
    os.makedirs(d, exist_ok=True)
    op = opener or urllib.request.build_opener()
    got = skipped = failed = 0
    t_last = 0.0
    t0 = time.time()
    for z in range(zmin, zmax + 1):
        blocks = {}
        for x, y in tiles_in(bounds, z):
            path = os.path.join(d, str(z), str(x), "%d.jpg" % y)
            if os.path.exists(path) and os.path.getsize(path) > 0:
                skipped += 1
            else:
                blocks.setdefault((x // BLOCK, y // BLOCK), []).append((x, y, path))
        for todo in blocks.values():
            x0, y0 = min(t[0] for t in todo), min(t[1] for t in todo)
            nx, ny = max(t[0] for t in todo) - x0 + 1, max(t[1] for t in todo) - y0 + 1
            wait = rate_s - (time.monotonic() - t_last)
            if wait > 0:
                time.sleep(wait)
            t_last = time.monotonic()
            req = urllib.request.Request(wms_url(z, x0, y0, nx=nx, ny=ny), headers={"User-Agent": USER_AGENT})
            try:
                with op.open(req, timeout=60) as r:
                    data = r.read()
                    ctype = r.headers.get("Content-Type", "")
                if not ctype.startswith("image/"):
                    raise ValueError("not an image (%s)" % ctype)
                im = Image.open(io.BytesIO(data)).convert("RGB")
                if im.size != (256 * nx, 256 * ny):
                    raise ValueError("image of %d x %d px" % im.size)
            except Exception as e:                       # noqa: BLE001 (network errors: counted, retried next run)
                failed += len(todo)
                log("%d tiles from %d/%d/%d failed: %s" % (len(todo), z, x0, y0, e))
                continue
            for x, y, path in todo:
                os.makedirs(os.path.dirname(path), exist_ok=True)
                u, v = 256 * (x - x0), 256 * (y - y0)
                im.crop((u, v, u + 256, v + 256)).save(path + ".tmp", "JPEG", quality=90)
                os.replace(path + ".tmp", path)
                got += 1
        log("z%d done (%d fetched, %d already there, %d failed so far)" % (z, got, skipped, failed))
    n = nbytes = 0
    for root, _, files in os.walk(d):
        for fn in files:
            if fn.endswith(".jpg"):
                n += 1
                nbytes += os.path.getsize(os.path.join(root, fn))
    meta = {"format": "nav_gui_pnoa_cache/1", "source": WMS, "layer": LAYER, "attribution": ATTRIBUTION,
            "license": LICENSE, "bounds": [[round(v, 7) for v in p] for p in bounds], "zmin": zmin, "zmax": zmax,
            "tiles": n, "bytes": nbytes, "fetched_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            "last_run": {"fetched": got, "skipped": skipped, "failed": failed, "seconds": round(time.time() - t0)}}
    tmp = os.path.join(d, "meta.json.tmp")
    with open(tmp, "w") as f:
        json.dump(meta, f, indent=1, ensure_ascii=False)
    os.replace(tmp, os.path.join(d, "meta.json"))
    return meta


def version_bounds(map_root, version):
    """Bounds of everything the page draws of a map version: what is mapped, its layers and the limits of the campus."""
    if version in (None, "", "LATEST"):
        with open(os.path.join(map_root, "LATEST")) as f:
            version = f.read().strip()
    web = os.path.join(map_root, version, "products", "web")
    with open(os.path.join(web, "meta.json")) as f:
        meta = json.load(f)
    boxes = [meta["bounds"]] + [v["bounds"] for v in meta.get("layers", {}).values() if v.get("bounds")]
    if meta.get("perimeter"):
        with open(os.path.join(web, meta["perimeter"])) as f:
            pts = _points([g["geometry"]["coordinates"] for g in json.load(f)["features"]])
        boxes.append([[min(p[1] for p in pts), min(p[0] for p in pts)], [max(p[1] for p in pts), max(p[0] for p in pts)]])
    return [[min(b[0][k] for b in boxes) for k in (0, 1)], [max(b[1][k] for b in boxes) for k in (0, 1)]], version


def _points(c):
    """The [lon, lat] points of nested GeoJSON coordinates."""
    return [c] if c and isinstance(c[0], (int, float)) else [p for q in c for p in _points(q)]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd")
    f = sub.add_parser("fetch", help="fetch the campus tiles once into <map_root>/cache/pnoa")
    f.add_argument("--map-root", required=True)
    f.add_argument("--version", default="LATEST", help="map version whose bounds (and campus limits) are fetched")
    f.add_argument("--bounds", default="", help="south,west,north,east instead of the version's bounds")
    f.add_argument("--zmin", type=int, default=16)
    f.add_argument("--zmax", type=int, default=20)
    f.add_argument("--pad-m", type=float, default=60.0)
    f.add_argument("--rate-s", type=float, default=1.2, help="at most one request every this many seconds")
    a = ap.parse_args(argv)
    if a.cmd != "fetch":
        ap.print_help()
        return 2
    if a.bounds:
        s, w, n, e = (float(v) for v in a.bounds.split(","))
        b, what = [[s, w], [n, e]], "given bounds"
    else:
        b, what = version_bounds(a.map_root, a.version)
    b = padded(b, a.pad_m)
    total = sum(len(tiles_in(b, z)) for z in range(a.zmin, a.zmax + 1))
    print("PNOA cache: %s (+%.0f m), z%d-%d, %d tiles -> %s" % (what, a.pad_m, a.zmin, a.zmax, total,
                                                               cache_dir(a.map_root)), flush=True)
    m = fetch(a.map_root, b, a.zmin, a.zmax, a.rate_s, log=lambda s: print(s, flush=True))
    print(json.dumps(m, indent=1, ensure_ascii=False), flush=True)
    return 0 if not m["last_run"]["failed"] else 1


if __name__ == "__main__":
    sys.exit(main())
