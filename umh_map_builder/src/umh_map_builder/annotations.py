"""Map annotations (ROS-free; Python 3.8+): points of interest marked by people on the map (building entrances, doors,
the lab parking spot ...), stored WITH the map and shared by all its versions: <map_root>/annotations/pois.json.

Map coordinates are not stable across versions (v0001 -> v0002 moved points up to 3.4 m locally; an RTK re-anchoring
moves the georef), so lat/lon alone is not a safe anchor. Each point keeps:
  lat, lon                 as marked (WGS84 through the georef of map_version)
  map_version, x, y        the map frame of the version it was marked on; yaw_deg / heading_deg optional (ENU degrees)
  anchors                  the nearest keyframes of that version's trajectories (<version>/trajectories/<session>.tum,
                           one per session, up to 3, within ANCHOR_MAX_M): {session, stamp, dx, dy, kf_yaw_deg,
                           dist_m} = the point in that keyframe's frame (and the keyframe's yaw there)
Re-projection onto another version (reproject): the same keyframes (same session file, same stamp) in that version's
trajectories carry the point along with the local map deformation (weighted by 1 / (1 + dist)); if none of the
sessions is in that version, the lat/lon through its georef (how = "latlon").

Document: {"format": "umh_annotations/1", "pois": [...]}; ids are stable ("lab_arvc", "p_<time>_<hex>"); every
point has created / created_by / edited / edited_by (UTC ISO times, host (client address)); a deleted point stays as a
tombstone (deleted: true) so that a merge (robot <-> PC copies, merge(): newest "edited" wins per id; needs clocks
within minutes) does not bring it back. Writes are atomic (temporary file + rename).

Every new map version re-projects them at build time (follow_version, called by pipeline.run): <version>/annotations/
pois.json (the points placed on that version: x, y, map-frame lat/lon, heading, fresh anchors on its keyframes, how they
were placed and how far they moved) and <version>/annotations/reference_routes/*.geojson (every vertex carried from
the source version: the route file's "map_version", else the parent / previous LATEST). The shared files in
<map_root>/annotations/ are never modified by a build; a version's copy is the chain link when a later version no
longer contains the sessions a point was anchored on.

  python3 -m umh_map_builder.annotations merge <a.json> <b.json> --out <merged.json>     (deploy/push_to_robot.sh)
"""
import argparse
import glob
import json
import math
import os
import sys
import time

import numpy as np

FORMAT = "umh_annotations/1"
ANCHOR_MAX_M = 60.0
ANCHOR_SESSIONS = 3


def empty():
    return {"format": FORMAT, "pois": []}


def load(path):
    """The annotations document at path (an empty one if the file does not exist)."""
    if not os.path.exists(path):
        return empty()
    with open(path) as f:
        d = json.load(f)
    if d.get("format") != FORMAT or not isinstance(d.get("pois"), list):
        raise ValueError("%s: not a %s document" % (path, FORMAT))
    return d


def save(path, doc):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    tmp = "%s.tmp%d" % (path, os.getpid())
    with open(tmp, "w") as f:
        json.dump(doc, f, indent=1, ensure_ascii=False)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def _yaw_from_quat(qx, qy, qz, qw):
    return np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def keyframes(vdir):
    """{session: (stamps (N,), xy (N, 2), yaw (N,) rad)} of a map version's trajectories/<session>.tum (map-frame poses
    of the scan frame at the keyframes: stamp x y z qx qy qz qw)."""
    out = {}
    for p in sorted(glob.glob(os.path.join(vdir, "trajectories", "*.tum"))):
        try:
            A = np.loadtxt(p, comments="#", ndmin=2)
        except (OSError, ValueError):
            continue
        if A.size == 0 or A.shape[1] < 8:
            continue
        out[os.path.basename(p)[:-4]] = (A[:, 0], A[:, 1:3].copy(), _yaw_from_quat(A[:, 4], A[:, 5], A[:, 6], A[:, 7]))
    return out


def anchor(xy, kfs, max_m=ANCHOR_MAX_M, sessions=ANCHOR_SESSIONS):
    """Anchors of a map-frame point: the nearest keyframe of each session (the nearest sessions first, up to
    `sessions`, within max_m), with the point in that keyframe's frame."""
    q = np.asarray(xy, float)[:2]
    cand = []
    for name, (st, P, Y) in kfs.items():
        d = np.hypot(P[:, 0] - q[0], P[:, 1] - q[1])
        k = int(np.argmin(d))
        if d[k] <= max_m:
            cand.append((float(d[k]), name, k))
    cand.sort()
    out = []
    for d, name, k in cand[:sessions]:
        st, P, Y = kfs[name]
        c, s = math.cos(Y[k]), math.sin(Y[k])
        v = q - P[k]
        out.append({"session": name, "stamp": float(st[k]), "dx": round(c * v[0] + s * v[1], 3),
                    "dy": round(-s * v[0] + c * v[1], 3), "kf_yaw_deg": round(math.degrees(Y[k]), 2),
                    "dist_m": round(d, 2)})
    return out


def _match(kfs, a, stamp_tol):
    """(xy (2,), yaw rad) of an anchor's keyframe in kfs, or None (session absent / no keyframe at that stamp)."""
    kf = kfs.get(a.get("session"))
    if kf is None:
        return None
    st, P, Y = kf
    k = int(np.argmin(np.abs(st - float(a["stamp"]))))
    if abs(st[k] - float(a["stamp"])) > stamp_tol:
        return None
    return P[k], float(Y[k])


def reproject(poi, kfs, enu=None, stamp_tol=0.01):
    """Position of a point on another map version: {x, y, dyaw_deg (rotation to add to its yaw / heading), how
    'keyframes' | 'latlon' | None, n (anchors used)}. kfs: keyframes() of the target version; enu: its EnuFrame
    (fallback through lat/lon)."""
    xs, ys, ws, dy = [], [], [], []
    for a in poi.get("anchors") or []:
        m = _match(kfs, a, stamp_tol)
        if m is None:
            continue
        P, Y = m
        c, s = math.cos(Y), math.sin(Y)
        xs.append(P[0] + c * a["dx"] - s * a["dy"])
        ys.append(P[1] + s * a["dx"] + c * a["dy"])
        ws.append(1.0 / (1.0 + float(a.get("dist_m") or 0.0)))
        if a.get("kf_yaw_deg") is not None:
            dy.append((math.degrees(Y) - float(a["kf_yaw_deg"]) + 180.0) % 360.0 - 180.0)
    if ws:
        W = np.asarray(ws) / np.sum(ws)
        return {"x": float(np.dot(W, xs)), "y": float(np.dot(W, ys)), "how": "keyframes", "n": len(ws),
                "dyaw_deg": float(np.mean(dy)) if dy else 0.0}
    if enu is not None and poi.get("lat") is not None:
        e = np.atleast_2d(enu.to_enu(np.array([float(poi["lat"])]), np.array([float(poi["lon"])]), np.array([enu.h0])))
        return {"x": float(e[0, 0]), "y": float(e[0, 1]), "how": "latlon", "n": 0, "dyaw_deg": 0.0}
    return {"x": None, "y": None, "how": None, "n": 0, "dyaw_deg": 0.0}


def common_rigid(kfs_a, kfs_b, stamp_tol=0.01, min_common=10):
    """2D rigid transform (2x3: [R | t]) taking version a's map frame to version b's, fitted on their common keyframes
    (same session, same stamp), or None (fewer than min_common)."""
    P, Q = [], []
    for name, (st, Pa, _) in kfs_a.items():
        kb = kfs_b.get(name)
        if kb is None:
            continue
        stb, Pb, _ = kb
        j = np.clip(np.searchsorted(stb, st), 0, len(stb) - 1)
        jm = np.clip(j - 1, 0, len(stb) - 1)
        j = np.where(np.abs(stb[jm] - st) < np.abs(stb[j] - st), jm, j)
        ok = np.abs(stb[j] - st) <= stamp_tol
        P.append(Pa[ok])
        Q.append(Pb[j[ok]])
    if not P or sum(len(v) for v in P) < min_common:
        return None
    P, Q = np.concatenate(P), np.concatenate(Q)
    mp, mq = P.mean(0), Q.mean(0)
    H = (P - mp).T @ (Q - mq)
    a = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
    R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    return np.c_[R, mq - R @ mp]


def _enu_of(vdir):
    import yaml
    from .geodesy import EnuFrame
    with open(os.path.join(vdir, "georef.yaml")) as f:
        return EnuFrame.from_dict(yaml.safe_load(f)["enu_origin"])


def _place(xy_src, kfs_src, kfs_dst, rigid):
    """A map-frame point of the source version on the destination version: (x, y, dyaw_deg, how)."""
    if kfs_src:
        a = anchor(xy_src, kfs_src)
        r = reproject({"anchors": a}, kfs_dst)
        if r["how"] == "keyframes":
            return r["x"], r["y"], r["dyaw_deg"], "keyframes"
    if rigid is not None:
        q = rigid[:, :2] @ np.asarray(xy_src[:2], float) + rigid[:, 2]
        return float(q[0]), float(q[1]), math.degrees(math.atan2(rigid[1, 0], rigid[0, 0])), "rigid"
    return float(xy_src[0]), float(xy_src[1]), 0.0, "unchanged"


def follow_version(map_root, vdir, src_version=None, log=print):
    """Re-project <map_root>/annotations (pois.json, reference_routes/*.geojson) onto the version folder vdir and write
    them into vdir/annotations/. src_version: the version the routes' coordinates refer to when a file does not say
    (and the chain link for points whose own anchors are not in vdir). Returns a summary (report.json)."""
    ann = os.path.join(map_root, "annotations")
    if not os.path.isdir(ann):
        return None
    vname = os.path.basename(os.path.normpath(vdir))
    enu = _enu_of(vdir)
    kfs = keyframes(vdir)
    out_dir = os.path.join(vdir, "annotations")
    src_dir = os.path.join(map_root, src_version) if src_version else None
    if src_dir and not os.path.isdir(src_dir):
        src_dir = None
    kfs_src = keyframes(src_dir) if src_dir else {}
    enu_src = _enu_of(src_dir) if src_dir else enu
    rigid = common_rigid(kfs_src, kfs) if kfs_src else None
    summary = {"source_version": src_version if src_dir else None,
               "frame_change_from_source": None if rigid is None else {
                   "yaw_deg": round(math.degrees(math.atan2(rigid[1, 0], rigid[0, 0])), 3),
                   "t_m": [round(float(v), 3) for v in rigid[:, 2]]},
               "pois": [], "routes": []}
    snap = {}
    if src_dir and os.path.exists(os.path.join(src_dir, "annotations", "pois.json")):
        snap = {q.get("id"): q for q in load(os.path.join(src_dir, "annotations", "pois.json")).get("pois", [])}
    pp = os.path.join(ann, "pois.json")
    if os.path.exists(pp):
        doc = load(pp)
        new = empty()
        new["map_version"] = vname
        new["note"] = "derived: <map_root>/annotations/pois.json re-projected onto %s at build time" % vname
        for p in doc.get("pois", []):
            if p.get("deleted"):
                new["pois"].append(p)
                continue
            r = reproject(p, kfs, enu)
            how = r["how"]
            if how != "keyframes" and p.get("id") in snap and snap[p["id"]].get("edited") == p.get("edited"):
                r2 = reproject(snap[p["id"]], kfs, enu)       # chain through the source version's copy
                if r2["how"] == "keyframes":
                    r, how = r2, "keyframes via %s" % src_version
            if how not in ("keyframes",) and not how.startswith("keyframes via") and src_dir:
                rs = reproject(p, kfs_src, enu_src)
                if rs["x"] is not None:
                    x, y, dyaw, h2 = _place((rs["x"], rs["y"]), {}, kfs, rigid)
                    if h2 == "rigid":
                        r, how = {"x": x, "y": y, "dyaw_deg": dyaw + rs["dyaw_deg"]}, "rigid from %s" % src_version
            if r.get("x") is None:
                new["pois"].append(dict(p, placed={"how": None}))
                continue
            q = dict(p)
            lat, lon, _ = enu.to_geodetic(np.array([[r["x"], r["y"], 0.0]]))
            q.update({"x": round(r["x"], 3), "y": round(r["y"], 3), "lat": round(float(lat[0]), 7),
                      "lon": round(float(lon[0]), 7), "map_version": vname, "anchors": anchor((r["x"], r["y"]), kfs)})
            for k in ("heading_deg", "yaw_deg"):
                if p.get(k) is not None:
                    q[k] = round((float(p[k]) + r.get("dyaw_deg", 0.0) + 180.0) % 360.0 - 180.0, 2)
            shift = None
            if p.get("map_version") and p.get("x") is not None:
                e = enu.to_enu(np.array([float(p["lat"])]), np.array([float(p["lon"])]), np.array([enu.h0]))
                shift = round(float(np.hypot(r["x"] - e[0, 0], r["y"] - e[0, 1])), 2)
            q["placed"] = {"how": how, "from_version": p.get("map_version"), "shift_vs_latlon_m": shift}
            new["pois"].append(q)
            summary["pois"].append({"id": p.get("id"), "how": how, "x": q["x"], "y": q["y"], "shift_vs_latlon_m": shift})
        save(os.path.join(out_dir, "pois.json"), new)
    for f in sorted(glob.glob(os.path.join(ann, "reference_routes", "*.geojson"))):
        try:
            with open(f) as fh:
                gj = json.load(fh)
        except (OSError, ValueError) as e:
            summary["routes"].append({"file": os.path.basename(f), "error": str(e)})
            continue
        rv = gj.get("map_version") if isinstance(gj, dict) else None
        rdir = os.path.join(map_root, rv) if rv and os.path.isdir(os.path.join(map_root, rv)) else src_dir
        kr = (kfs_src if rdir == src_dir else keyframes(rdir)) if rdir else {}
        er = (enu_src if rdir == src_dir else _enu_of(rdir)) if rdir else enu
        rg = (rigid if rdir == src_dir else common_rigid(kr, kfs)) if rdir else None
        cnt, shifts = {}, []

        def conv(c):
            e = er.to_enu(np.array([float(c[1])]), np.array([float(c[0])]), np.array([er.h0]))[0]
            x, y, _, how = _place(e, kr, kfs, rg)
            cnt[how] = cnt.get(how, 0) + 1
            shifts.append(math.hypot(x - e[0], y - e[1]))
            la, lo, _ = enu.to_geodetic(np.array([[x, y, 0.0]]))
            return [round(float(lo[0]), 7), round(float(la[0]), 7)] + list(c[2:])

        def walk(g):
            t = g.get("type")
            if t == "Point":
                g["coordinates"] = conv(g["coordinates"])
            elif t in ("LineString", "MultiPoint"):
                g["coordinates"] = [conv(c) for c in g["coordinates"]]
            elif t in ("MultiLineString", "Polygon"):
                g["coordinates"] = [[conv(c) for c in part] for part in g["coordinates"]]
        feats = gj.get("features") if gj.get("type") == "FeatureCollection" else [gj] if gj.get("type") == "Feature" \
            else [{"geometry": gj}]
        for ft in feats:
            if ft.get("geometry"):
                walk(ft["geometry"])
        gj["map_version"] = vname
        gj["reprojection"] = {"from_version": os.path.basename(rdir) if rdir else None, "vertices_by": cnt,
                              "shift_m_median": round(float(np.median(shifts)), 3) if shifts else None,
                              "shift_m_max": round(float(np.max(shifts)), 3) if shifts else None}
        os.makedirs(os.path.join(out_dir, "reference_routes"), exist_ok=True)
        tmp = os.path.join(out_dir, "reference_routes", os.path.basename(f) + ".tmp")
        with open(tmp, "w") as fh:
            json.dump(gj, fh, ensure_ascii=False)
        os.replace(tmp, os.path.join(out_dir, "reference_routes", os.path.basename(f)))
        summary["routes"].append(dict(file=os.path.basename(f), **gj["reprojection"]))
    log("  annotations: %d points, %d reference routes re-projected onto %s (from %s)" % (
        len(summary["pois"]), len(summary["routes"]), vname, summary["source_version"]))
    return summary


def merge(a, b):
    """Merge two annotation documents by id: the newer "edited" (ISO time) wins; tombstones count as edits."""
    by = {}
    for doc in (a, b):
        for p in doc.get("pois", []):
            pid = p.get("id")
            if not pid:
                continue
            cur = by.get(pid)
            if cur is None or str(p.get("edited") or "") > str(cur.get("edited") or ""):
                by[pid] = p
    out = empty()
    out["pois"] = sorted(by.values(), key=lambda p: (str(p.get("created") or ""), p["id"]))
    return out


def now_iso():
    """UTC (robot and PC compare edit times in a merge)."""
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())


def main(argv=None):
    ap = argparse.ArgumentParser(description="map annotations: merge two copies (robot <-> PC) by id")
    sub = ap.add_subparsers(dest="cmd")
    m = sub.add_parser("merge")
    m.add_argument("a")
    m.add_argument("b")
    m.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    if a.cmd != "merge":
        ap.print_help()
        return 2
    da, db = load(a.a), load(a.b)
    out = merge(da, db)
    save(a.out, out)
    live = [p for p in out["pois"] if not p.get("deleted")]
    print("annotations merged: %d + %d -> %d points (%d deleted) -> %s" % (
        len(da["pois"]), len(db["pois"]), len(live), len(out["pois"]) - len(live), a.out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
