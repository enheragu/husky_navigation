#!/usr/bin/env python3
"""Map consistency checks of a map version for navigation (read-only on the map; Python 3.8+, no ROS).

  python nav_bringup/tools/map_check.py --map-root "$NAV_MAP_ROOT" --version v0002 \\
      [--out DIR] [--strict] [--max-blocked-edges N]

Checks (each finding is OK / WARN / ERROR):
  files        products the robot needs: path graph (yaml + geojson), global costmap, traversability tiles, georef,
               web products
  graph        nodes / edges, driven / inferred, connected components of the usable graph (driven only, and with
               inferred edges), edges outside the main component, bridges of the driven graph (edges with no
               alternative: a blockage there cannot be re-routed)
  footprint    every DRIVEN edge swept by the robot body along its centreline against the lethal cells of the static
               costmap (umh_map_builder.products.driven_conflicts: centreline +- 0.335 m; costmap lethal = traversability
               class LETHAL): lethal cells, their reasons (geometric: obstacle / step / slope / rough; surface:
               non-paved), how many lie on cells the robot drove (map artefacts or tight passages), the blocked stretches
               along the edge, and whether the robot can pass ANYWHERE inside the route corridor (half width
               p10 / 2 + 0.3, clipped [0.75, 4] m like route_core; geometric obstacles grown by detour_inflate_m 0.45 m
               like the route manager's detour planner):
               "centreline blocked, corridor passable" = a detour or TEB can pass, "corridor impassable" = the edge is
               not traversable for autonomy in this map (WARN; ERROR with --max-blocked-edges)
  pois         points of interest (<map_root>/annotations/pois.json) re-projected onto this version (anchors to the
               version's keyframes, else lat/lon) and snapped to the usable driven graph: distance <= max_snap_m and in
               the main driven component (ERROR otherwise: the GUI could not drive there)
  refroutes    reference routes (<map_root>/annotations/reference_routes/*.geojson): points outside the map extent (no
               observed cell within 3 m) marked (WARN, with the share), distance to the graph, and the route the route
               manager would plan (driven only, else with inferred edges; ERROR when not plannable at all)
Writes DIR/map_check_<version>.json and .md (default DIR: ./map_check_<version>). Exit code: number of ERRORs (WARNs
count too with --strict).
"""
import argparse
import glob
import json
import math
import os
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.join(HERE, "..", "..")
for _p in ("nav_bringup/src", "umh_map_builder/src", "map_session_logger/src"):
    _q = os.path.join(REPO, _p)
    if os.path.isdir(_q) and _q not in sys.path:
        sys.path.append(_q)            # after a catkin devel space (its nav_bringup has the generated messages)

from nav_bringup import route_core as RC  # noqa: E402
from umh_map_builder import annotations as AN  # noqa: E402
from umh_map_builder import pathgraph as PG  # noqa: E402
from umh_map_builder import products as PRD  # noqa: E402
from umh_map_builder import traversability as T  # noqa: E402
from umh_map_builder.elevation import GridSpec  # noqa: E402
from umh_map_builder.geodesy import EnuFrame  # noqa: E402

ROBOT_HALF_W = 0.335
REQUIRED = ("georef.yaml", "products/path_graph/path_graph.yaml", "products/path_graph/path_graph.geojson",
            "products/costmap/global_costmap.yaml", "products/costmap/global_costmap.png",
            "products/traversability/index.yaml", "products/elevation/index.yaml", "products/web/meta.json")


class Report(object):
    def __init__(self):
        self.items = []

    def add(self, level, section, msg, **data):
        self.items.append(dict(level=level, section=section, msg=msg, **data))
        print("%-5s %-10s %s" % (level, section, msg), flush=True)

    def count(self, level):
        return sum(1 for i in self.items if i["level"] == level)


def route_params():
    import yaml
    p = os.path.join(REPO, "nav_bringup", "config", "route_manager.yaml")
    with open(p) as f:
        d = yaml.safe_load(f) or {}
    return d.get("route") or {}, d.get("routing") or {}


# ------------------------------------------------------------------------------------------------ graph
def components(graph, usable):
    """Connected components of the edges `usable(e)`: {node id: label}, {label: total length m}."""
    adj = {}
    for e in graph["edges"]:
        if usable(e):
            adj.setdefault(e["u"], []).append(e["v"])
            adj.setdefault(e["v"], []).append(e["u"])
    lab, k = {}, 0
    for n in adj:
        if n in lab:
            continue
        stack = [n]
        lab[n] = k
        while stack:
            a = stack.pop()
            for b in adj[a]:
                if b not in lab:
                    lab[b] = k
                    stack.append(b)
        k += 1
    length = {}
    for e in graph["edges"]:
        if usable(e) and e["u"] in lab:
            length[lab[e["u"]]] = length.get(lab[e["u"]], 0.0) + float(e["length_m"])
    return lab, length


def bridges(graph, usable):
    """Edge ids whose removal disconnects the graph of usable edges (iterative Tarjan; parallel edges are not bridges)."""
    adj = {}
    for e in graph["edges"]:
        if usable(e) and e["u"] != e["v"]:
            adj.setdefault(e["u"], []).append((e["v"], int(e["id"])))
            adj.setdefault(e["v"], []).append((e["u"], int(e["id"])))
    disc, low, out, timer = {}, {}, [], [0]
    for root in adj:
        if root in disc:
            continue
        disc[root] = low[root] = timer[0]
        timer[0] += 1
        stack = [(root, None, iter(adj[root]))]
        while stack:
            v, pe, it = stack[-1]
            nxt = next(it, None)
            if nxt is None:
                stack.pop()
                if stack:
                    u = stack[-1][0]
                    low[u] = min(low[u], low[v])
                    if low[v] > disc[u]:
                        out.append(pe)
                continue
            w, eid = nxt
            if eid == pe:
                continue
            if w in disc:
                low[v] = min(low[v], disc[w])
            else:
                disc[w] = low[w] = timer[0]
                timer[0] += 1
                stack.append((w, eid, iter(adj[w])))
    return out


# ------------------------------------------------------------------------------------------------ footprint
def edge_stretches(P, xy, gap=0.6):
    """Arc-length stretches [s0, s1] of the edge polyline P (K, 2) covered by the projections of the points xy."""
    s = RC.arclen(P[:, 0], P[:, 1])
    A, B = P[:-1], P[1:]
    d = B - A
    L2 = np.maximum(np.sum(d * d, 1), 1e-12)
    ss = []
    for q in xy:
        t = np.clip(np.sum((q - A) * d, 1) / L2, 0, 1)
        X = A + t[:, None] * d
        k = int(np.argmin(np.hypot(X[:, 0] - q[0], X[:, 1] - q[1])))
        ss.append(float(s[k] + t[k] * math.sqrt(L2[k])))
    ss.sort()
    out = []
    for v in ss:
        if out and v - out[-1][1] <= gap:
            out[-1][1] = v
        else:
            out.append([v, v])
    return [[round(a, 1), round(b, 1)] for a, b in out]


def corridor_passable(e, grid, lethal_geo, rp):
    """Can the robot pass from the edge's start to its end anywhere inside the corridor? Geometric lethal cells grown
    by the detour planner's inflation (route detour_inflate_m: robot half width + 0.115 m); corridor half width as
    route_core (p10 / 2 + margin, clipped). Returns
    (passable, free fraction of the corridor's centreline cells)."""
    from scipy import ndimage
    from umh_map_builder.elevation import disk
    P = np.asarray(e["points"], float)[:, :2]
    w = float(e.get("width_p10_m") or 0.0)
    hw = float(np.clip(w / 2 + rp["corridor_margin_m"], rp["corridor_min_half_m"], rp["corridor_max_half_m"]))
    lo, hi = P.min(0) - hw - 1.0, P.max(0) + hw + 1.0
    sub = GridSpec.covering(lo, hi, grid.res)
    di, dj = sub.offset_of(grid)
    L = np.zeros(sub.shape, bool)
    i0, j0, i1, j1 = max(di, 0), max(dj, 0), min(di + sub.nx, grid.nx), min(dj + sub.ny, grid.ny)
    if i1 > i0 and j1 > j0:
        L[j0 - dj:j1 - dj, i0 - di:i1 - di] = lethal_geo[j0:j1, i0:i1]
    s = RC.arclen(P[:, 0], P[:, 1])
    n = max(2, int(math.ceil(s[-1] / 0.25)) + 1)
    si = np.linspace(0, s[-1], n)
    Q = np.c_[np.interp(si, s, P[:, 0]), np.interp(si, s, P[:, 1])]
    corr = RC.corridor_mask(sub, Q, np.full(len(Q), hw))
    r = float(rp["detour_inflate_m"]) / grid.res          # as the route manager's detour planner (0.45 m)
    blocked = ndimage.binary_dilation(L, structure=disk(r)) if L.any() else L
    free = corr & ~blocked
    lab, _ = ndimage.label(free, structure=np.ones((3, 3)))

    def label_near(q):
        i, j, ok = sub.index(np.asarray(q, float)[None])
        if not ok[0]:
            return set()
        k = int(math.ceil(1.0 / grid.res))
        w_ = lab[max(j[0] - k, 0):j[0] + k + 1, max(i[0] - k, 0):i[0] + k + 1]
        return set(int(v) for v in np.unique(w_) if v > 0)
    a, b = label_near(Q[0]), label_near(Q[-1])
    ii, jj, ok = sub.index(Q)
    cfree = float(np.mean(free[jj[ok], ii[ok]])) if ok.any() else 0.0
    return bool(a & b), cfree, hw


def check_footprint(rep, graph, vdir, rp, out_dir, grid, L, driven):
    lethal_geo = (L["cls"] == T.LETHAL) & ((L["reasons"] & T.R_GEOMETRIC) > 0)
    with tempfile.TemporaryDirectory() as tmp:
        dst = out_dir or tmp
        os.makedirs(dst, exist_ok=True)
        summ = PRD.driven_conflicts(grid, L, graph, None, dst)
        rows = []
        p = os.path.join(dst, "driven_conflicts.json")
        if os.path.exists(p):
            with open(p) as f:
                rows = json.load(f)["edges"]
    edges = {int(e["id"]): e for e in graph["edges"]}
    out = []
    for r in rows:
        e = edges[r["edge"]]
        xy = np.asarray(r["cells_xy"], float)
        i, j, ok = grid.index(xy)
        on_driven = int(np.sum(driven[j[ok], i[ok]])) if driven is not None else None
        geo = sum(r["reasons"].get(k, 0) for k in ("obstacle", "step", "slope", "rough"))
        passable, cfree, hw = corridor_passable(e, grid, lethal_geo, rp)
        row = {"edge": r["edge"], "length_m": r["length_m"], "width_p10_m": e.get("width_p10_m"),
               "width_min_m": e.get("width_min_m"), "lethal_cells": r["lethal_cells"], "reasons": r["reasons"],
               "geometric_cells": geo, "surface_only": geo == 0, "cells_on_driven": on_driven,
               "where": r["where"], "stretches_m": edge_stretches(np.asarray(e["points"], float)[:, :2], xy),
               "corridor_half_m": round(hw, 2), "corridor_passable": passable,
               "centreline_free_frac": round(cfree, 2)}
        out.append(row)
    n_imp = sum(1 for q in out if not q["corridor_passable"])
    rep.add("OK" if not out else "WARN", "footprint",
            "%d of %d driven edges have lethal costmap cells under the robot body along the centreline (%d cells); "
            "%d of them are not passable anywhere inside the corridor" % (
                len(out), summ["driven_edges"], summ["lethal_cells"], n_imp), summary=summ)
    for q in sorted(out, key=lambda q: (q["corridor_passable"], -q["geometric_cells"])):
        lvl = "WARN"
        why = ", ".join("%s %d" % (k, v) for k, v in q["reasons"].items() if v)
        rep.add(lvl, "footprint", "edge %d (%.0f m, p10 %.2f m): %d lethal cells (%s; %s on driven cells) at %s, "
                "stretches %s m; corridor %s" % (
                    q["edge"], q["length_m"], q["width_p10_m"] or -1, q["lethal_cells"], why,
                    q["cells_on_driven"], q["where"], q["stretches_m"][:4],
                    "passable" if q["corridor_passable"] else "IMPASSABLE (half %.2f m)" % q["corridor_half_m"]),
                edge=q["edge"], data=q)
    return out


# ------------------------------------------------------------------------------------------------ POIs, routes
def check_pois(rep, map_root, vdir, router, enu, main_lab, lab):
    path = os.path.join(map_root, "annotations", "pois.json")
    try:
        doc = AN.load(path)
    except ValueError as e:
        rep.add("ERROR", "pois", "%s: %s" % (path, e))
        return []
    pois = [p for p in doc["pois"] if not p.get("deleted")]
    if not pois:
        rep.add("OK", "pois", "no points of interest in %s" % path)
        return []
    kfs = AN.keyframes(vdir)
    out = []
    for p in pois:
        q = AN.reproject(p, kfs, enu)
        name = "%s (%s)" % (p.get("name") or p.get("id"), p.get("kind"))
        if q["x"] is None:
            rep.add("ERROR", "pois", "%s: cannot be placed on this version" % name)
            continue
        xy = np.array([q["x"], q["y"]])
        sd = router.snap(xy, False)
        sa = router.snap(xy, True)
        e = router.edges[sd["edge"]]
        in_main = lab.get(e["u"]) == main_lab
        row = {"id": p.get("id"), "name": p.get("name"), "kind": p.get("kind"), "x": round(q["x"], 2),
               "y": round(q["y"], 2), "how": q["how"], "snap_driven_m": round(sd["dist_m"], 1),
               "snap_any_m": round(sa["dist_m"], 1), "edge": sd["edge"], "main_component": in_main}
        out.append(row)
        ok = sd["dist_m"] <= router.max_snap_m and in_main
        rep.add("OK" if ok else "ERROR", "pois", "%s at (%.1f, %.1f) [%s]: %.1f m from the driven graph (edge %d%s)%s"
                % (name, q["x"], q["y"], q["how"], sd["dist_m"], sd["edge"], "" if in_main else ", NOT in the main "
                   "driven component", "" if sd["dist_m"] <= router.max_snap_m else
                   " > max_snap %.0f m (any edge: %.1f m)" % (router.max_snap_m, sa["dist_m"])), data=row)
    return out


def check_refroutes(rep, map_root, router, enu, grid, L):
    files = sorted(glob.glob(os.path.join(map_root, "annotations", "reference_routes", "*.geojson")))
    if not files:
        rep.add("OK", "refroutes", "no reference routes")
        return []
    out = []
    known = L["cls"] != T.UNKNOWN
    for f in files:
        name = os.path.basename(f)
        try:
            with open(f) as fh:
                mode, P, props = RC.parse_geojson(fh.read(), enu)
        except (ValueError, KeyError) as e:
            rep.add("ERROR", "refroutes", "%s: unreadable (%s)" % (name, e))
            continue
        i, j, ok = grid.index(P)
        inside = ok.copy()
        inside[ok] = known[j[ok], i[ok]]
        # also accept points within 3 m of known cells (the map edge)
        if not inside.all():
            from scipy import ndimage
            near = ndimage.binary_dilation(known, iterations=15)
            inside[ok] = near[j[ok], i[ok]]
        snaps = np.array([router.snap(q, True)["dist_m"] for q in P])
        row = {"file": name, "mode": mode, "points": int(len(P)), "outside_extent": int((~inside).sum()),
               "outside_xy": [[round(float(a), 1), round(float(b), 1)] for a, b in P[~inside][:10]],
               "max_snap_m": round(float(snaps.max()), 1), "far_points": int((snaps > router.max_snap_m).sum())}
        try:
            r = router.plan_follow(P, allow_inferred=False) if mode == "follow" else router.plan_via(P, allow_inferred=False)
            row.update(planned=True, length_m=round(r.length, 1), inferred_m=round(r.inferred_length(), 1),
                       edges=len(r.edges()))
            plan = "planned driven-only: %.0f m, %d edges" % (r.length, len(r.edges()))
        except (ValueError, KeyError) as e:
            try:
                r = router.plan_follow(P, allow_inferred=True) if mode == "follow" else \
                    router.plan_via(P, allow_inferred=True)
                row.update(planned=True, length_m=round(r.length, 1), inferred_m=round(r.inferred_length(), 1),
                           edges=len(r.edges()), driven_only_error=str(e))
                plan = "needs inferred edges: %.0f m of %.0f m (driven only: %s)" % (r.inferred_length(), r.length, e)
            except (ValueError, KeyError) as e2:
                row.update(planned=False, error=str(e2))
                plan = "NOT plannable: %s" % e2
        out.append(row)
        lvl = "ERROR" if not row.get("planned") and not row["outside_extent"] else (
            "WARN" if row["outside_extent"] or row["far_points"] or row.get("inferred_m") else "OK")
        rep.add(lvl, "refroutes", "%s (%s, %d points): %s; farthest point %.1f m from the graph; %s" % (
            name, mode, len(P), "all inside the map extent" if not row["outside_extent"] else
            "%d points (%.0f %%) OUTSIDE the map extent, e.g. %s" % (row["outside_extent"],
                                                                    100.0 * row["outside_extent"] / len(P),
                                                                    row["outside_xy"][:2]),
            row["max_snap_m"], plan), data=row)
    return out


# ------------------------------------------------------------------------------------------------ main
def run(map_root, version, out_dir=None):
    rep = Report()
    if version in ("", "LATEST"):
        with open(os.path.join(map_root, "LATEST")) as f:
            version = f.read().strip()
    vdir = os.path.join(map_root, version)
    missing = [f for f in REQUIRED if not os.path.exists(os.path.join(vdir, f))]
    rep.add("ERROR" if missing else "OK", "files", "missing: %s" % missing if missing else
            "all %d navigation products present in %s" % (len(REQUIRED), vdir))
    gpath = os.path.join(vdir, "products", "path_graph", "path_graph.yaml")
    if not os.path.exists(gpath):
        return rep, version
    rp_route, rp_routing = route_params()
    rp = RC.merged(rp_route)
    graph = PG.load_yaml(gpath)
    router = RC.GraphRouter(graph, rp_route, rp_routing)
    router.version = version
    enu = router.enu
    E = graph["edges"]
    drv = [e for e in E if e.get("driven")]
    bad_pts = [int(e["id"]) for e in E if len(e["points"]) < 2 or not np.isfinite(np.asarray(e["points"])[:, :2]).all()]
    rep.add("ERROR" if bad_pts else "OK", "graph", "%d nodes, %d edges (%d driven %.0f m, %d inferred %.0f m)%s" % (
        len(graph["nodes"]), len(E), len(drv), sum(e["length_m"] for e in drv), len(E) - len(drv),
        sum(e["length_m"] for e in E if not e.get("driven")),
        "; edges with < 2 points or non-finite xy: %s" % bad_pts if bad_pts else ""))
    pl = router.planner(allow_inferred=False)
    lab, length = components(graph, lambda e: e.get("driven") and pl.usable(e))
    main = max(length, key=length.get) if length else None
    tot = sum(length.values()) or 1.0
    outside = [int(e["id"]) for e in drv if lab.get(e["u"]) != main]
    rep.add("OK" if len(length) <= 1 else "WARN", "graph",
            "driven graph: %d components, the main one %.0f m (%.0f %%); %d driven edges outside it%s" % (
                len(length), length.get(main, 0.0), 100.0 * length.get(main, 0.0) / tot, len(outside),
                (": %s" % outside[:20]) if outside else ""), components=len(length), outside=outside)
    plA = router.planner(allow_inferred=True)
    labA, lengthA = components(graph, plA.usable)
    rep.add("OK", "graph", "with inferred edges: %d components (main %.0f m of %.0f m)" % (
        len(lengthA), max(lengthA.values()) if lengthA else 0.0, sum(lengthA.values())))
    br = bridges(graph, lambda e: e.get("driven") and pl.usable(e) and lab.get(e["u"]) == main)
    lbr = sum(router.edges[b]["length_m"] for b in br)
    rep.add("OK", "graph", "%d bridges in the main driven component (%.0f m): a blockage on them cannot be re-routed "
            "(the route waits / fails there)" % (len(br), lbr), bridges=sorted(br))
    grid, L = PRD.read_layers(vdir, "traversability", ["cls", "reasons", "surface"])
    try:
        ge, Ev = PRD.read_layers(vdir, "elevation", ["driven"], (grid.x0, grid.y0),
                                 (grid.x0 + grid.nx * grid.res, grid.y0 + grid.ny * grid.res))
        driven = Ev["driven"] > 0 if ge == grid else None
    except (OSError, KeyError):
        driven = None
    fp = check_footprint(rep, graph, vdir, rp, out_dir, grid, L, driven)
    pois = check_pois(rep, map_root, vdir, router, enu, main, lab)
    refs = check_refroutes(rep, map_root, router, enu, grid, L)
    rep.extra = {"version": version, "footprint": fp, "pois": pois, "refroutes": refs, "bridges": sorted(br),
                 "driven_outside_main": outside}
    return rep, version


def write(rep, version, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    js = os.path.join(out_dir, "map_check_%s.json" % version)
    with open(js, "w") as f:
        json.dump({"version": version, "errors": rep.count("ERROR"), "warnings": rep.count("WARN"),
                   "items": rep.items, "detail": getattr(rep, "extra", {})}, f, indent=1, default=str)
    md = os.path.join(out_dir, "map_check_%s.md" % version)
    with open(md, "w") as f:
        f.write("# Map check %s\n\n%d errors, %d warnings\n\n| level | check | finding |\n|---|---|---|\n" % (
            version, rep.count("ERROR"), rep.count("WARN")))
        for i in rep.items:
            f.write("| %s | %s | %s |\n" % (i["level"], i["section"], i["msg"].replace("|", "/")))
    return js, md


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--map-root", default="/media/administrator/data/maps/umh")
    ap.add_argument("--version", default="LATEST")
    ap.add_argument("--out", help="report folder (default ./map_check_<version>)")
    ap.add_argument("--strict", action="store_true", help="WARNs count in the exit code too")
    ap.add_argument("--max-blocked-edges", type=int, default=-1,
                    help="ERROR when more driven edges than this are impassable inside their corridor (-1: off)")
    a = ap.parse_args(argv)
    rep, version = run(a.map_root, a.version, a.out)
    imp = [q for q in getattr(rep, "extra", {}).get("footprint", []) if not q["corridor_passable"]]
    if 0 <= a.max_blocked_edges < len(imp):
        rep.add("ERROR", "footprint", "%d driven edges impassable inside their corridor (max %d): %s" % (
            len(imp), a.max_blocked_edges, [q["edge"] for q in imp]))
    js, md = write(rep, version, a.out or "map_check_%s" % version)
    n = rep.count("ERROR") + (rep.count("WARN") if a.strict else 0)
    print("map %s: %d errors, %d warnings -> %s, %s" % (version, rep.count("ERROR"), rep.count("WARN"), md, js))
    return min(n, 100)


if __name__ == "__main__":
    sys.exit(main())
