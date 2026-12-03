#!/usr/bin/env python3
"""Fetch the OpenStreetMap ways (and building entrance nodes) around a map version (one public Overpass API query for
the map's bounding box) and cache them as JSON; later calls read the cache. Only the bounding box is sent. Used by
the web map products (webmap.py: the GUI's offline OSM layer, building goals, entrances) and for visual sanity checks
of the path graph and the surface layer (tools/eval_products.py); never by the routes.

  osm_overpass.py --map-root <maps/umh> [--version vNNNN] --out <cache.json> [--margin-m 100] [--refresh]
"""
import argparse
import json
import os
import sys
import urllib.parse
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src"))

import numpy as np  # noqa: E402
import yaml  # noqa: E402

from umh_map_builder.geodesy import EnuFrame  # noqa: E402

URL = "https://overpass-api.de/api/interpreter"
QUERY = """[out:json][timeout:60];
(
  way["highway"]({s},{w},{n},{e});
  way["footway"]({s},{w},{n},{e});
  way["landuse"]({s},{w},{n},{e});
  way["leisure"]({s},{w},{n},{e});
  way["natural"]({s},{w},{n},{e});
  way["surface"]({s},{w},{n},{e});
  way["building"]({s},{w},{n},{e});
  way["amenity"="parking"]({s},{w},{n},{e});
  way["barrier"]({s},{w},{n},{e});
  way["area:highway"]({s},{w},{n},{e});
  relation["landuse"]({s},{w},{n},{e});
  relation["leisure"]({s},{w},{n},{e});
  node["entrance"]({s},{w},{n},{e});
);
out geom tags;
"""


def map_bbox(vdir, margin_m):
    with open(os.path.join(vdir, "georef.yaml")) as f:
        geo = yaml.safe_load(f)
    enu = EnuFrame.from_dict(geo["enu_origin"])
    with open(os.path.join(vdir, "tiles", "index.yaml")) as f:
        idx = yaml.safe_load(f)
    tm = float(idx["tile_m"])
    t = np.array([[v["ix"], v["iy"]] for v in idx["tiles"].values()]) if isinstance(idx["tiles"], dict) else \
        np.array([[v["ix"], v["iy"]] for v in idx["tiles"]])
    lo = t.min(0) * tm - margin_m
    hi = (t.max(0) + 1) * tm + margin_m
    corners = np.array([[lo[0], lo[1], 0], [hi[0], lo[1], 0], [hi[0], hi[1], 0], [lo[0], hi[1], 0]], float)
    lat, lon, _ = enu.to_geodetic(corners)
    return float(lat.min()), float(lon.min()), float(lat.max()), float(lon.max())


def fetch(bbox, timeout=90):
    s, w, n, e = ["%.6f" % v for v in bbox]
    q = QUERY.format(s=s, w=w, n=n, e=e)
    data = urllib.parse.urlencode({"data": q}).encode()
    req = urllib.request.Request(URL, data=data, headers={"User-Agent": "umh_map_builder-osm-check/0.1"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map-root", required=True)
    ap.add_argument("--version")
    ap.add_argument("--out", required=True)
    ap.add_argument("--margin-m", type=float, default=100.0)
    ap.add_argument("--refresh", action="store_true")
    a = ap.parse_args()
    if os.path.exists(a.out) and not a.refresh:
        with open(a.out) as f:
            d = json.load(f)
        print("cached: %s (%d elements, bbox %s)" % (a.out, len(d.get("elements", [])), d.get("bbox")))
        return 0
    v = a.version or open(os.path.join(a.map_root, "LATEST")).read().strip()
    bbox = map_bbox(os.path.join(a.map_root, v), a.margin_m)
    print("querying Overpass for bbox (S, W, N, E) = %s" % (bbox,))
    d = fetch(bbox)
    d["bbox"] = bbox
    d["source"] = URL
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    tmp = a.out + ".tmp"
    with open(tmp, "w") as f:
        json.dump(d, f)
    os.replace(tmp, a.out)
    print("wrote %s: %d elements" % (a.out, len(d.get("elements", []))))
    return 0


if __name__ == "__main__":
    sys.exit(main())
