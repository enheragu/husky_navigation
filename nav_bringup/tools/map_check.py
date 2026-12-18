#!/usr/bin/env python3
"""Map consistency checks of a map version for navigation (read-only on the map; Python 3.8+, no ROS).

  python nav_bringup/tools/map_check.py --map-root "$NAV_MAP_ROOT" --version v0002 [--out DIR] [--strict]

Checks (each finding is OK / INFO / WARN / ERROR):
  files        products the robot needs: navigation grid, path graph (the baseline planner), global costmap, traversability
               tiles, georef, web products
  navgrid      the grid is the one of this version and of these tiles; m2 by kind; limits of the campus: driven ground they
               leave out (INFO)
  driven       the ground the robot drove is ONE piece over ground that needs no permission; else the pieces, where each
               comes closest to the main one and what lies between them. Ground outside the perimeter does not count; two
               places inside that only a stretch outside joined are reported (WARN)
  narrow       driven ground the autonomy does not reach because every way to it has less free width than the route
               manager's min_free_width_m: the piece and the place where it is cut off
  conflicts    cells under the robot's path that the costmap blocks for their geometry (a threshold, a ghost of the map):
               the local planner sees them in the static layer
  pois         points of interest (<map_root>/annotations/pois.json) re-projected onto this version (anchors to the
               version's keyframes, else lat/lon): distance to the ground the robot reaches without permission <= max_snap_m
               (ERROR otherwise: the GUI could not drive there)
  refroutes    reference routes (<map_root>/annotations/reference_routes/*.geojson): points outside the map extent (no
               observed cell within 3 m) or the perimeter, distance to the reachable ground, and whether the route can be
               planned (all its points within max_snap_m of one piece): without permission, else with it
Writes DIR/map_check_<version>.json and .md (default DIR: ./map_check_<version>). Exit code: number of ERRORs (WARNs
count too with --strict).
"""
import argparse
import glob
import json
import os
import sys

import numpy as np
import yaml
from scipy import ndimage
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.join(HERE, "..", "..")
for _p in ("nav_bringup/src", "umh_map_builder/src", "map_session_logger/src"):
    _q = os.path.join(REPO, _p)
    if os.path.isdir(_q) and _q not in sys.path:
        sys.path.append(_q)            # after a catkin devel space (its nav_bringup has the generated messages)

from nav_bringup import route_core as RC  # noqa: E402
from umh_map_builder import annotations as AN  # noqa: E402
from umh_map_builder import navgrid as NG  # noqa: E402
from umh_map_builder import products as PRD  # noqa: E402
from umh_map_builder import traversability as T  # noqa: E402
from umh_map_builder.geodesy import EnuFrame  # noqa: E402

REQUIRED = ("georef.yaml", "products/navgrid/navgrid.npz", "products/navgrid/navgrid.yaml",
            "products/path_graph/path_graph.yaml", "products/path_graph/path_graph.geojson",
            "products/costmap/global_costmap.yaml", "products/costmap/global_costmap.png",
            "products/traversability/index.yaml", "products/elevation/index.yaml", "products/web/meta.json")
EIGHT = np.ones((3, 3), bool)
MIN_PIECE_M2 = 1.0          # driven pieces smaller than this are the corners of a footprint, not a place


class Report(object):
    def __init__(self):
        self.items = []

    def add(self, level, section, msg, **data):
        self.items.append(dict(level=level, section=section, msg=msg, **data))
        print("%-5s %-10s %s" % (level, section, msg), flush=True)

    def count(self, level):
        return sum(1 for i in self.items if i["level"] == level)


def route_params():
    p = os.path.join(REPO, "nav_bringup", "config", "route_manager.yaml")
    with open(p) as f:
        d = yaml.safe_load(f) or {}
    out = {}
    for sec in ("mission", "route", "routing"):
        out.update(d.get(sec) or {})
    out.update({k: v for k, v in d.items() if not isinstance(v, dict)})
    return {"min_free_width_m": float(out.get("min_free_width_m", 0.95)), "max_snap_m": float(out.get("max_snap_m", 15.0))}


# ------------------------------------------------------------------------------------------------ driven ground
def xy_of(grid, cells):
    return np.c_[grid.x0 + (cells[:, 1] + 0.5) * grid.res, grid.y0 + (cells[:, 0] + 0.5) * grid.res]


def pieces(ground, driven):
    """Connected pieces (8-neighbours) of `ground` that hold driven cells: (label array, [(label, driven cells)], the one
    with most driven cells first)."""
    lab, n = ndimage.label(ground, structure=EIGHT)
    c = np.bincount(lab[driven], minlength=n + 1)
    c[0] = 0
    order = np.argsort(-c, kind="stable")
    return lab, [(int(k), int(c[k])) for k in order if c[k] > 0]


def rim(mask):
    return np.argwhere(mask & ~ndimage.binary_erosion(mask, structure=EIGHT))


def why_between(a, b, grid, nav, cls, reasons, known_min, inside=None):
    """What lies on the straight line between two cells (row, column) of different pieces: {reason: cells}."""
    n = int(max(abs(a[0] - b[0]), abs(a[1] - b[1]))) + 1
    j = np.round(np.linspace(a[0], b[0], n)).astype(int)
    i = np.round(np.linspace(a[1], b[1], n)).astype(int)
    out = {}
    for y, x in zip(j, i):
        if inside is not None and not inside[y, x]:
            k = "outside the perimeter"
        elif cls[y, x] == T.LETHAL:
            k = "+".join(sorted(nm for b_, nm in T.REASON_NAMES.items() if reasons[y, x] & b_ & T.LETHAL_REASONS)) or "lethal"
        elif cls[y, x] == T.UNKNOWN:
            k = "unknown ground"
        elif nav["conf"][y, x] == 0:
            k = "the robot does not fit"
        elif nav["conf"][y, x] < known_min:
            k = "confidence below known_min"
        else:
            continue
        out[k] = out.get(k, 0) + 1
    return out


def cut_off(grid, ground, driven, nav, cls, reasons, known_min, inside=None, min_m2=MIN_PIECE_M2):
    """Driven pieces of `ground` apart from the main one: [{m2, gap_m, at, main_at, between}], largest first; and the
    main piece (bool)."""
    lab, P = pieces(ground, driven)
    if not P:
        return [], np.zeros(ground.shape, bool)
    main = lab == P[0][0]
    R = rim(main)
    tree = cKDTree(R)
    out = []
    for k, c in P[1:]:
        m2 = c * grid.res ** 2
        if m2 < min_m2:
            continue
        Q = rim(lab == k)
        d, q = tree.query(Q)
        w = int(np.argmin(d))
        out.append({"m2": round(m2, 1), "gap_m": round(float(d[w]) * grid.res, 1),
                    "at": [round(float(v), 1) for v in xy_of(grid, Q[w:w + 1])[0]],
                    "main_at": [round(float(v), 1) for v in xy_of(grid, R[q[w]:q[w] + 1])[0]],
                    "between": why_between(Q[w], R[q[w]], grid, nav, cls, reasons, known_min, inside)})
    return out, main


def straits(grid, ground, wide, driven, clear_dm, min_m2=5.0):
    """Driven pieces of `wide` (the cells of `ground` with room for the autonomy) that narrow places separate from the
    main one: [{m2, at, length_m, width_m}] with the narrow stretch of the way to each that crosses the least narrow
    ground, largest first; and the main piece (bool)."""
    lab, P = pieces(wide, driven & wide)
    if not P:
        return [], np.zeros(ground.shape, bool)
    main = lab == P[0][0]
    apart = [(k, c * grid.res ** 2) for k, c in P[1:] if c * grid.res ** 2 >= min_m2]
    if not apart:
        return [], main
    G, ids = NG.cell_graph(np.where(wide, 0.02, 1.0), ground, grid.res)
    d, prev, _ = dijkstra(G, directed=False, indices=ids[main], min_only=True, return_predecessors=True)
    cells = np.argwhere(ground)
    out = []
    for k, m2 in apart:
        n = ids[lab == k]
        way = [int(n[np.argmin(d[n])])]
        while prev[way[-1]] >= 0:
            way.append(int(prev[way[-1]]))
        c = cells[way]
        c = c[~wide[c[:, 0], c[:, 1]]]
        if len(c):
            out.append({"m2": round(m2, 1), "at": [round(float(v), 1) for v in xy_of(grid, c[len(c) // 2:len(c) // 2 + 1])[0]],
                        "length_m": round(float(len(c) * grid.res), 1),
                        "width_m": round(2 * float(clear_dm[c[:, 0], c[:, 1]].min()) / 10.0 - grid.res, 1)})
    return out, main


def clusters(grid, mask, min_cells=3, join=2):
    """Groups of cells (those less than join cells apart together): [(cells, xy of the centre, mask indices)]."""
    if not mask.any():
        return []
    lab, n = ndimage.label(ndimage.binary_dilation(mask, structure=EIGHT, iterations=join), structure=EIGHT)
    rc = np.argwhere(mask)
    k = lab[rc[:, 0], rc[:, 1]]
    out = []
    for q in range(1, n + 1):
        c = rc[k == q]
        if len(c) >= min_cells:
            out.append((len(c), [round(float(v), 1) for v in xy_of(grid, c).mean(0)], c))
    return sorted(out, key=lambda q: -q[0])


def check_driven(rep, grid, nav, meta, L, limit_m):
    """The checks navgrid (limits), driven, narrow and conflicts. Returns (main piece of the ground that needs no
    permission, details)."""
    conf, kind = nav["conf"], nav["kind"]
    known, res2 = int(meta["known_min"]), grid.res ** 2
    driven = conf == 100
    left_out = (kind == NG.KIND_DRIVEN) & (conf == 0)
    per = meta.get("perimeter") or {}
    inside = None
    if per.get("limit"):
        inside = ~left_out
        rep.add("INFO" if left_out.any() else "OK", "navgrid", "limits of the campus (margin %.1f m, %s): %.0f m2 of driven "
                "ground outside, not used%s" % (per.get("margin_m") or 0, per.get("source"), left_out.sum() * res2, "".join(
                    ", %.0f m2 at (%.0f, %.0f)" % (n * res2, xy[0], xy[1]) for n, xy, _ in clusters(grid, left_out)[:4])))
    else:
        rep.add("INFO", "navgrid", "no limits of the campus (perimeter: %s)" % (per or "not in navgrid.yaml"))
    apart, main = cut_off(grid, conf >= known, driven, nav, L["cls"], L["reasons"], known, inside)
    total = driven.sum() * res2
    rep.add("WARN" if apart else "OK", "driven", "the driven ground (%.0f m2) is %s over ground that needs no permission" % (
        total, "ONE piece" if not apart else "in %d pieces (main %.0f m2)" % (len(apart) + 1, (driven & main).sum() * res2)))
    joined = {}
    if left_out.any():
        lab, _ = pieces((conf >= known) | left_out, driven)
        main_lab = lab[main][0]
    for q in apart:
        msg = "%.0f m2 of driven ground apart: at (%.1f, %.1f), %.1f m from the main piece at (%.1f, %.1f); between: %s" % (
            q["m2"], q["at"][0], q["at"][1], q["gap_m"], q["main_at"][0], q["main_at"][1],
            ", ".join("%s %d" % v for v in q["between"].items()) or "nothing (diagonal)")
        if left_out.any():
            i, j, _ = grid.index(np.array([q["at"]]))
            if lab[j[0], i[0]] == main_lab:
                q["joined_outside"] = True
                joined[tuple(q["at"])] = q
                msg += "; the only link is a driven stretch OUTSIDE the perimeter"
        rep.add("WARN", "driven", msg, data=q)
    # where the autonomy passes: half the free width it needs on each side
    wide = (conf >= known) & (nav["clear"] / 10.0 >= limit_m / 2.0 - 1e-6)
    strait, reach = straits(grid, main, wide & main, driven, nav["clear"])
    rep.add("INFO" if strait else "OK", "narrow", "with >= %.2f m of free width the autonomy reaches %.0f %% of the driven "
            "ground that has that width%s" % (limit_m, 100.0 * (driven & reach).sum() / max((driven & wide).sum(), 1),
                                              "; cut off by narrow places:" if strait else ""))
    for q in strait:
        rep.add("INFO", "narrow", "%.0f m2 of driven ground behind a narrow place at (%.1f, %.1f), %.1f m long, %.1f m of free "
                "cells at the narrowest" % (q["m2"], q["at"][0], q["at"][1], q["length_m"], q["width_m"]), data=q)
    geo = driven & (L["cls"] == T.LETHAL) & ((L["reasons"] & T.R_GEOMETRIC) > 0)
    C = clusters(grid, geo)
    rep.add("INFO" if C else "OK", "conflicts", "%d driven cells (%.2f %%) blocked in the costmap for their geometry, %d places" % (
        geo.sum(), 100.0 * geo.sum() / max(driven.sum(), 1), len(C)))
    rows = []
    for n, xy, c in C:
        r = L["reasons"][c[:, 0], c[:, 1]]
        rows.append({"cells": n, "at": xy, "reasons": {T.REASON_NAMES[b]: int(((r & b) > 0).sum()) for b in (
            T.R_OBSTACLE, T.R_STEP, T.R_SLOPE, T.R_ROUGH) if ((r & b) > 0).any()}})
    for q in rows[:10]:
        rep.add("INFO", "conflicts", "%d cells at (%.1f, %.1f): %s" % (q["cells"], q["at"][0], q["at"][1], ", ".join(
            "%s %d" % v for v in q["reasons"].items())), data=q)
    return main, {"apart": apart, "narrow": strait, "conflicts": rows}


# ------------------------------------------------------------------------------------------------ POIs, routes
class Reach(object):
    """Distance from points (N, 2) to the ground of a piece."""

    def __init__(self, grid, mask):
        self.grid = grid
        c = np.argwhere(mask)
        self.tree = cKDTree(xy_of(grid, c)) if len(c) else None

    def __call__(self, xy):
        xy = np.atleast_2d(np.asarray(xy, float))
        return np.maximum(self.tree.query(xy)[0] - 0.71 * self.grid.res, 0.0) if self.tree else np.full(len(xy), np.inf)


def check_pois(rep, map_root, vdir, enu, known, usable, max_snap):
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
        dk, du = float(known([q["x"], q["y"]])[0]), float(usable([q["x"], q["y"]])[0])
        row = {"id": p.get("id"), "name": p.get("name"), "kind": p.get("kind"), "x": round(q["x"], 2),
               "y": round(q["y"], 2), "how": q["how"], "known_m": round(dk, 1), "usable_m": round(du, 1)}
        out.append(row)
        ok = dk <= max_snap
        rep.add("OK" if ok else "ERROR", "pois", "%s at (%.1f, %.1f) [%s]: %s" % (
            name, q["x"], q["y"], q["how"], "on ground that needs no permission" if dk < 0.1 else
            "%.1f m from ground that needs no permission%s" % (dk, "" if ok else " > max_snap %.0f m (with permission: "
                                                                             "%.1f m)" % (max_snap, du))), data=row)
    return out


def check_refroutes(rep, map_root, enu, grid, L, known, usable, max_snap, inside=None):
    files = sorted(glob.glob(os.path.join(map_root, "annotations", "reference_routes", "*.geojson")))
    if not files:
        rep.add("OK", "refroutes", "no reference routes")
        return []
    out = []
    seen = ndimage.binary_dilation(L["cls"] != T.UNKNOWN, iterations=int(round(3.0 / grid.res)))    # the map's edge
    for f in files:
        name = os.path.basename(f)
        try:
            with open(f) as fh:
                mode, P, props = RC.parse_geojson(fh.read(), enu)
        except (ValueError, KeyError) as e:
            rep.add("ERROR", "refroutes", "%s: unreadable (%s)" % (name, e))
            continue
        i, j, ok = grid.index(P)
        ext = ok.copy()
        ext[ok] = seen[j[ok], i[ok]]
        dk, du = known(P), usable(P)
        row = {"file": name, "mode": mode, "points": int(len(P)), "outside_extent": int((~ext).sum()),
               "outside_xy": [[round(float(a), 1), round(float(b), 1)] for a, b in P[~ext][:10]],
               "far_points": int((dk > max_snap).sum()), "far_points_allow_inferred": int((du > max_snap).sum()),
               "max_snap_m": round(float(dk.max()), 1), "far_xy": [[round(float(a), 1), round(float(b), 1)]
                                                                   for a, b in P[du > max_snap][:10]]}
        out.append(row)
        if not row["far_points"]:
            level, plan = "OK", "can be planned without permission"
        elif not row["far_points_allow_inferred"]:
            level, plan = "WARN", "needs «seen, not driven» ground: %d points > %.0f m from the rest" % (row["far_points"], max_snap)
        else:
            level = "WARN" if row["outside_extent"] else "ERROR"
            plan = "can NOT be planned: %d points > %.0f m from any usable ground, e.g. %s" % (
                row["far_points_allow_inferred"], max_snap, row["far_xy"][:2])
        rep.add(level, "refroutes", "%s (%s, %d points): %s; farthest point %.1f m from the ground that needs no permission; %s" % (
            name, mode, len(P), "all inside the map extent" if not row["outside_extent"] else
            "%d points (%.0f %%) OUTSIDE the map extent, e.g. %s" % (row["outside_extent"], 100.0 * (~ext).mean(),
                                                                    row["outside_xy"][:2]), row["max_snap_m"], plan), data=row)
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
    if any("navgrid" in m or "traversability" in m or "georef" in m for m in missing):
        return rep, version
    rp = route_params()
    grid, nav, meta = NG.read(os.path.join(vdir, "products", "navgrid"))
    with open(os.path.join(vdir, "georef.yaml")) as f:
        origin = yaml.safe_load(f)["enu_origin"]
    g, L = PRD.read_layers(vdir, "traversability", ["cls", "reasons"])
    bad = [m for m, ok in (("map version %s" % meta.get("map_version"), meta.get("map_version") == version),
                           ("georef", meta.get("georef") == origin), ("grid %s against the tiles' %s" % (grid, g), grid == g))
           if not ok]
    rep.add("ERROR" if bad else "OK", "navgrid", "not the one of this version: %s" % "; ".join(bad) if bad else
            "known_min %d, use_min %d; m2: %s" % (meta["known_min"], meta["use_min"], ", ".join(
                "%s %.0f" % (NG.KIND_NAMES[k], (nav["kind"] == k).sum() * grid.res ** 2) for k in (1, 2, 3, 4))))
    if grid != g:
        return rep, version
    main, detail = check_driven(rep, grid, nav, meta, L, rp["min_free_width_m"])
    known, usable = Reach(grid, main), Reach(grid, NG.connected(nav["conf"], meta["use_min"]))
    enu = EnuFrame.from_dict(origin)
    detail["pois"] = check_pois(rep, map_root, vdir, enu, known, usable, rp["max_snap_m"])
    detail["refroutes"] = check_refroutes(rep, map_root, enu, grid, L, known, usable, rp["max_snap_m"])
    rep.extra = dict(detail, version=version)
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
    ap.add_argument("--map-root", default="/home/administrator/maps/umh")
    ap.add_argument("--version", default="LATEST")
    ap.add_argument("--out", help="report folder (default ./map_check_<version>)")
    ap.add_argument("--strict", action="store_true", help="WARNs count in the exit code too")
    a = ap.parse_args(argv)
    rep, version = run(a.map_root, a.version, a.out)
    js, md = write(rep, version, a.out or "map_check_%s" % version)
    n = rep.count("ERROR") + (rep.count("WARN") if a.strict else 0)
    print("map %s: %d errors, %d warnings -> %s, %s" % (version, rep.count("ERROR"), rep.count("WARN"), md, js))
    return min(n, 100)


if __name__ == "__main__":
    sys.exit(main())
