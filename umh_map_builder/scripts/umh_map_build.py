#!/usr/bin/env python3
"""UMH map builder CLI (plain Python 3.8, no ROS).

  umh_map_build.py build --map-root <maps/umh> <session dir> [<session dir> ...]   full build -> new version vNNNN
  umh_map_build.py add   --map-root <maps/umh> [--parent vNNNN] <session dir> [--force]   incremental: parent + session
  umh_map_build.py info  --map-root <maps/umh>                                       versions and their summaries
  umh_map_build.py anchor --map-root <maps/umh> [vNNNN] [--out t.json]   absolute anchoring (T_etrs89_map) of an
                   existing version against the reference data (<map_root>/cache/reference); read-only
  umh_map_build.py products --map-root <maps/umh> [vNNNN]   planner products of a version (default LATEST) into
                   <version>/products/: elevation + traversability tiles, global costmap, path graph (see
                   docs/traversability_and_paths.md); --config products.yaml (overrides, see config/products.yaml);
                   --graph-only rebuilds only the path graph from the existing product tiles (and the web map);
                   --navgrid-only rebuilds only the navigation grid from them (and the web map);
                   --web-only rebuilds only products/web (GUI map tiles, small graph + OSM GeoJSON, webmap.py)
Options: --config builder.yaml (overrides of the defaults, see config/builder.yaml),
         --compare <session name>=<label>:<tum|odom_bag>:<path>[:<time offset s>]  extra trajectories for the report,
         --no-overlap-metrics (skip the slow overlap consistency ICPs),
         --products (build / add: also build the products of the new version; --products-config <yaml>),
         --reuse-loops vNNNN (build: verified loops of that version among its identical sessions are re-used).
Run heavy builds as: chrt -i 0 nice -n 19 ionice -c3 python umh_map_build.py ...  (OMP_NUM_THREADS=2, UMH_ICP_THREADS<=4).
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "map_session_logger", "src"))
os.environ.setdefault("OMP_NUM_THREADS", "2")

import yaml  # noqa: E402

from umh_map_builder import pipeline  # noqa: E402


def load_compare(specs):
    out = {}
    if not specs:
        return out
    from map_session_logger.offline import TrajectorySource
    from map_session_logger.extrinsics import T_IMU_SENSOR
    for spec in specs:
        name, rest = spec.split("=", 1)
        parts = rest.split(":")
        label, kind, path = parts[0], parts[1], parts[2]
        off = float(parts[3]) if len(parts) > 3 else 0.0
        T_body = T_IMU_SENSOR if kind == "odom_bag" else None
        src = TrajectorySource(label, kind, path, off, T_body_scan=T_body)
        out.setdefault(name, []).append((label, src.traj.stamps, src.traj.T))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("command", choices=["build", "add", "info", "products", "anchor"])
    ap.add_argument("sessions", nargs="*")
    ap.add_argument("--map-root", required=True)
    ap.add_argument("--parent", help="version to extend (add; default: LATEST)")
    ap.add_argument("--config")
    ap.add_argument("--compare", action="append")
    ap.add_argument("--no-overlap-metrics", action="store_true")
    ap.add_argument("--force", action="store_true", help="add: write the version even if the acceptance check fails")
    ap.add_argument("--products", action="store_true", help="build / add: also build the products of the new version")
    ap.add_argument("--products-config")
    ap.add_argument("--graph-only", action="store_true", help="products: only rebuild the path graph from existing tiles")
    ap.add_argument("--navgrid-only", action="store_true", help="products: only rebuild the navigation grid from existing "
                    "tiles")
    ap.add_argument("--web-only", action="store_true", help="products: only rebuild products/web (GUI map)")
    ap.add_argument("--out", help="anchor: write the estimate (JSON) to this file")
    ap.add_argument("--reuse-loops", metavar="VNNNN", help="build: re-use the verified loops of this version among "
                    "its identical sessions (rebuild with other graph parameters without re-verifying candidates)")
    a = ap.parse_intermixed_args()
    params = None
    if a.config:
        with open(a.config) as f:
            params = yaml.safe_load(f) or {}
    if a.reuse_loops:
        params = dict(params or {}, reuse_loops_from=a.reuse_loops)
    if a.command == "products":
        from umh_map_builder import products
        v = a.sessions[0] if a.sessions else pipeline.latest_version(a.map_root)
        if v is None:
            ap.error("no version in %s" % a.map_root)
        if a.web_only:
            from umh_map_builder import webmap
            webmap.build_web(os.path.join(a.map_root, v), (params or {}).get("web"), log=lambda m: print(m, flush=True))
        elif a.navgrid_only:
            products.rebuild_navgrid(os.path.join(a.map_root, v), params, log=lambda m: print(m, flush=True))
        elif a.graph_only:
            products.rebuild_graph(os.path.join(a.map_root, v), params, log=lambda m: print(m, flush=True))
        else:
            products.build_products(os.path.join(a.map_root, v), params, log=lambda m: print(m, flush=True))
        return 0
    if a.command == "anchor":
        import json
        from map_session_logger.session_format import to_plain
        v = a.sessions[0] if a.sessions else pipeline.latest_version(a.map_root)
        t = pipeline.anchor_version(os.path.join(a.map_root, v), a.map_root, params, log=lambda m: print(m, flush=True))
        txt = json.dumps(to_plain(t), indent=1)
        if a.out:
            with open(a.out, "w") as f:
                f.write(txt + "\n")
        else:
            print(txt)
        return 0 if t and t.get("accepted") else 3
    if a.command == "info":
        latest = pipeline.latest_version(a.map_root)
        for v in sorted(d for d in os.listdir(a.map_root) if d.startswith("v") and d[1:].isdigit()):
            with open(os.path.join(a.map_root, v, "manifest.yaml")) as f:
                m = yaml.safe_load(f)
            print("%s%s parent=%s sessions=%s summary=%s" % (v, " (LATEST)" if v == latest else "", m.get("parent"),
                                                             [s["name"] for s in m["sessions"]], m.get("summary")))
        return 0
    if not a.sessions:
        ap.error("no session given")
    parent = None
    if a.command == "add":
        parent = a.parent or pipeline.latest_version(a.map_root)
        if parent is None:
            ap.error("no parent version in %s (run build first)" % a.map_root)
    vdir, rep = pipeline.run([os.path.abspath(s) for s in a.sessions], a.map_root, params, parent=parent,
                             compare=load_compare(a.compare), skip_overlap_metrics=a.no_overlap_metrics, force=a.force,
                             log=lambda m: print(m, flush=True))
    if vdir and a.products:
        from umh_map_builder import products
        pp = None
        if a.products_config:
            with open(a.products_config) as f:
                pp = yaml.safe_load(f) or {}
        products.build_products(vdir, pp, log=lambda m: print(m, flush=True))
    return 0 if vdir else 2


if __name__ == "__main__":
    sys.exit(main())
