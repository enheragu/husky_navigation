#!/usr/bin/env python3
"""Global route on the path graph of a UMH map version (plain Python 3.8, no ROS).

  umh_route.py --map-root <maps/umh> [--version vNNNN] --from=X,Y | --from-latlon=LAT,LON
               --to=X,Y | --to-latlon=LAT,LON [--via=X,Y ...] [--driven-only] [--config route.yaml]
               [--out route.json] [--geojson route.geojson] [--render route.png]
Prints a summary; --out writes a nav_msgs/Path-like JSON (frame map, poses every 0.25 m, corridor width per pose,
graph segments used). --graph <path_graph.yaml> uses a graph file directly (lat/lon via its georef).
Use the = form for negative coordinates (--from=-215,0).
"""
import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "map_session_logger", "src"))

import numpy as np  # noqa: E402
import yaml  # noqa: E402

from umh_map_builder import pathgraph as PG  # noqa: E402
from umh_map_builder import routing as R  # noqa: E402
from umh_map_builder.geodesy import EnuFrame  # noqa: E402


def parse_pt(s):
    return [float(v) for v in s.split(",")]


def to_map(enu, xy=None, latlon=None):
    if latlon is not None:
        e = enu.to_enu(latlon[0], latlon[1], enu.h0)
        return np.array([float(e[0]), float(e[1])])
    return np.asarray(xy, float)


def render(path, vdir, G, routes, margin=15.0):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from umh_map_builder import products as PRD
    allx = np.concatenate([r["x"] for r in routes])
    ally = np.concatenate([r["y"] for r in routes])
    lo, hi = [allx.min() - margin, ally.min() - margin], [allx.max() + margin, ally.max() + margin]
    fig, ax = plt.subplots(figsize=(14, 14 * (hi[1] - lo[1]) / max(hi[0] - lo[0], 1) + 1))
    try:
        grid, L = PRD.read_layers(vdir, "traversability", ["cls", "reasons", "surface"], lo, hi)
        ax.imshow(PRD.class_rgb(L["cls"], L["reasons"], L["surface"]), origin="lower", extent=grid.extent,
                  interpolation="nearest")
    except (IOError, OSError):
        pass
    PG.plot_graph(ax, G, lw=1.2)
    for k, r in enumerate(routes):
        ax.plot(r["x"], r["y"], "-", color="tab:blue", lw=3, alpha=0.8)
        w = r["corridor_width_m"] / 2
        nx, ny = -np.sin(r["yaw"]), np.cos(r["yaw"])
        ax.plot(r["x"] + nx * w, r["y"] + ny * w, ":", color="tab:blue", lw=0.8)
        ax.plot(r["x"] - nx * w, r["y"] - ny * w, ":", color="tab:blue", lw=0.8)
        ax.plot(r["x"][0], r["y"][0], "o", color="lime", ms=10, mec="k")
        ax.plot(r["x"][-1], r["y"][-1], "*", color="red", ms=14, mec="k")
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    ax.set_aspect("equal")
    ax.set_title("route %.1f m (driven %.1f m, inferred %.1f m); dotted: corridor width" % (
        sum(r["length_m"] for r in routes), sum(r["driven_length_m"] for r in routes),
        sum(r["inferred_length_m"] for r in routes)))
    fig.tight_layout()
    fig.savefig(path, dpi=90)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map-root")
    ap.add_argument("--version")
    ap.add_argument("--graph", help="path_graph.yaml (default <map-root>/<version>/products/path_graph/)")
    ap.add_argument("--from", dest="frm")
    ap.add_argument("--from-latlon")
    ap.add_argument("--to")
    ap.add_argument("--to-latlon")
    ap.add_argument("--via", action="append", default=[], help="intermediate point X,Y (repeatable)")
    ap.add_argument("--driven-only", action="store_true")
    ap.add_argument("--config", help="yaml with routing parameters (see routing.ROUTE_DEFAULTS)")
    ap.add_argument("--out")
    ap.add_argument("--geojson")
    ap.add_argument("--render")
    a = ap.parse_args()
    vdir = None
    if a.graph is None:
        if not a.map_root:
            ap.error("--map-root or --graph needed")
        v = a.version or open(os.path.join(a.map_root, "LATEST")).read().strip()
        vdir = os.path.join(a.map_root, v)
        a.graph = os.path.join(vdir, "products", "path_graph", "path_graph.yaml")
    G = PG.load_yaml(a.graph)
    enu = EnuFrame.from_dict(G["georef"])
    params = {}
    if a.config:
        with open(a.config) as f:
            params = yaml.safe_load(f) or {}
    if a.driven_only:
        params["driven_only"] = True
    if not (a.frm or a.from_latlon) or not (a.to or a.to_latlon):
        ap.error("start and goal needed")
    pts = [to_map(enu, parse_pt(a.frm) if a.frm else None, parse_pt(a.from_latlon) if a.from_latlon else None)]
    pts += [np.asarray(parse_pt(v), float) for v in a.via]
    pts.append(to_map(enu, parse_pt(a.to) if a.to else None, parse_pt(a.to_latlon) if a.to_latlon else None))
    rp = R.RoutePlanner(G, params)
    routes = []
    try:
        for s, g in zip(pts[:-1], pts[1:]):
            routes.append(rp.route(s, g))
    except ValueError as e:
        print("no route: %s" % e)
        return 2
    if len(routes) > 1:   # concatenate legs
        r = {k: np.concatenate([q[k] for q in routes]) for k in ("x", "y", "z", "yaw", "corridor_width_m")}
        r.update({"frame_id": "map", "length_m": sum(q["length_m"] for q in routes),
                  "cost": sum(q["cost"] for q in routes),
                  "driven_length_m": sum(q["driven_length_m"] for q in routes),
                  "inferred_length_m": sum(q["inferred_length_m"] for q in routes),
                  "segments": [s for q in routes for s in q["segments"]]})
    else:
        r = routes[0]
    print("route %.1f m (driven %.1f m, inferred %.1f m), cost %.1f, %d poses, corridor width min %.2f m, edges %s" % (
        r["length_m"], r["driven_length_m"], r["inferred_length_m"], r["cost"], len(r["x"]),
        float(np.min(r["corridor_width_m"])), [s["edge"] for s in r["segments"] if s["kind"] == "edge"]))
    if a.out:
        with open(a.out, "w") as f:
            json.dump(R.path_to_dict(r), f, indent=1)
    if a.geojson:
        with open(a.geojson, "w") as f:
            json.dump(R.path_to_geojson(r, enu), f)
    if a.render:
        render(a.render, vdir or os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(a.graph)))), G, routes)
    return 0


if __name__ == "__main__":
    sys.exit(main())
