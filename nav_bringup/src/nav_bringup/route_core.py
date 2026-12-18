"""Route manager core (ROS-free; Python 3.8+): route specifications, the route object, progress along it, its corridor,
blockage checks and corridor-restricted detours; and GraphRouter, the planner on the path graph of the map version
(umh_map_builder.routing), the baseline of the one on the navigation grid (grid_router.GridRouter, same interface).

Map coordinates are stable only to a few metres between map versions, so every stored route is re-snapped:
- `via` waypoints (lat/lon or map xy, e.g. clicks on the OSM frontend): leg by leg through the waypoints, each snapped
  to the nearest usable edge (<= max_snap_m);
- `follow` a polyline (a GeoJSON LineString drawn on the map, or the geometry of a graph edge sequence recorded with
  another map version): map matching = cheapest route whose edges stay close to the line (edge factor x
  (1 + (mean distance / follow_dev_scale_m)^2), edges farther than follow_max_dev_m on average excluded);
- `edges`: a node-connected edge id sequence of the current version is used as is.
Not-yet-driven (inferred) edges are refused unless allowed (routing driven_only).

Closed zones: what the mission keeps a route out of (a blockage, a narrow place). A router makes the zone (blockage,
narrow), says whether it is closed already (adds) and returns itself with zones closed (close). A zone is a dict with kind
(obstacle | stuck | narrow), x, y and what its router needs: here the edge, on the grid points and the distance kept from
them."""
import copy
import heapq
import json
import math

import numpy as np

from umh_map_builder import pathgraph as PG
from umh_map_builder import routing as R
from umh_map_builder import traversability as T
from umh_map_builder.elevation import GridSpec
from umh_map_builder.geodesy import EnuFrame

ROUTE_MGR_DEFAULTS = {
    "allow_inferred": False,
    "follow_dev_scale_m": 3.0,
    "follow_max_dev_m": 20.0,
    "follow_sample_m": 2.0,
    "corridor_margin_m": 0.3,       # added to half the edge's p10 width
    "corridor_min_half_m": 0.75,    # never narrower than this (robot half width 0.335 + margin)
    "corridor_max_half_m": 4.0,
    "corridor_band_m": 0.4,         # thickness of the keep-out wall drawn outside the corridor
    "block_check_m": 6.0,           # look-ahead for blockages along the route
    "block_margin_m": 0.05,         # footprint shrink for the blockage check
    "robot_length_m": 0.99,
    "robot_width_m": 0.67,
    "detour_inflate_m": 0.45,       # obstacles inflated by this for the detour search (half width 0.335 + 0.115)
    "detour_rejoin_m": 2.0,         # rejoin the route this far after the blocked part
    "detour_max_extra_m": 20.0,
    "detour_unknown_cost": 1.0,     # extra cost per metre through unobserved cells
    "track_back_m": 3.0,            # progress search window around the last progress
    "track_ahead_m": 12.0,
    "track_tie_m": 0.3,             # stretches of the route within this of the nearest one (out and back along the same
                                    # path): the one nearest the progress wins, forward preferred
    "fold_angle_deg": 120.0,        # fold: the route turns back on itself by more than this (direction over +-
    "fold_window_m": 1.0,           #   fold_window_m), e.g. out to a waypoint and back; it is driven leg by leg
    "fold_anchor_angle_deg": 100.0, # ... at a waypoint (route anchor), a turn by more than this is a fold too: a hook at
                                    # a waypoint is driven to its tip, never cut by a detour (fuzz v3 seed 107: 119 deg)
    "fold_reach_m": 0.5,            # ... the next leg starts with the robot within this of the fold
    "static_cell_tol_m": 0.1,       # narrow passages: a live cell within this of an obstacle cell of the static map is
                                    # that obstacle (an isolated cell is missed by the side extents' rays)
}


def merged(params):
    p = dict(ROUTE_MGR_DEFAULTS)
    p.update(params or {})
    return p


def fold_tips(P, s, p, anchors=()):
    """Indices of the folds of the polyline P (N, 2) with arc lengths s (N,): poses where it turns back on itself
    (fold_angle_deg over +-fold_window_m), one per fold, at its tip (both neighbours at +-fold_window_m farthest).
    anchors: pose indices of the waypoints, folds already from a turn by more than fold_anchor_angle_deg."""
    w, n = p["fold_window_m"], len(s)
    if n < 3:
        return []
    P, s = np.asarray(P, float)[:, :2], np.asarray(s, float)
    k = np.arange(n)
    a = P - P[np.minimum(np.searchsorted(s, s - w), k)]
    b = P[np.maximum(np.searchsorted(s, s + w, side="right") - 1, k)] - P
    la, lb = np.hypot(a[:, 0], a[:, 1]), np.hypot(b[:, 0], b[:, 1])
    cos = np.sum(a * b, 1) / np.maximum(la * lb, 1e-9)
    hit = cos < math.cos(math.radians(p["fold_angle_deg"]))
    ia = np.asarray([j for j in anchors if 0 <= j < n], int)
    hit[ia] |= cos[ia] < math.cos(math.radians(p["fold_anchor_angle_deg"]))
    hit &= (np.minimum(la, lb) > 0.1) & (s >= w / 2) & (s <= s[-1] - w / 2)
    out, idx = [], np.flatnonzero(hit)
    if len(idx) == 0:
        return out
    for run in np.split(idx, np.flatnonzero(np.diff(s[idx]) > w / 2) + 1):
        j = int(run[np.argmax(np.minimum(la, lb)[run])])
        if not out or s[j] - s[out[-1]] > w / 2:
            out.append(j)
    return out


def arclen(x, y):
    return np.r_[0.0, np.cumsum(np.hypot(np.diff(x), np.diff(y)))]


def project_s(P, q):
    """Arc length of the point of the polyline P (N, >= 2) nearest to q."""
    P = np.asarray(P, float)[:, :2]
    A, d = P[:-1], np.diff(P, axis=0)
    L2 = np.maximum(np.sum(d * d, 1), 1e-12)
    t = np.clip(np.sum((np.asarray(q, float)[:2] - A) * d, 1) / L2, 0, 1)
    X = A + t[:, None] * d
    k = int(np.argmin(np.hypot(X[:, 0] - q[0], X[:, 1] - q[1])))
    return float(arclen(P[:, 0], P[:, 1])[k] + t[k] * np.sqrt(L2[k]))


# ------------------------------------------------------------------------------------------------ route object
class Route(object):
    """Route polyline in the map frame (poses every ~0.25 m) with per-pose corridor width and segments: graph edges (kind
    "edge"), stretches by kind of ground (kind "ground", on the grid) and approaches off the planner's ground. Shaped
    routes (path_shape.shape_route) also carry per pose: clear (m to non-walkable ground), gclear (m to geometric
    obstacles), narrow (narrow-passage mode), free (free width between obstacles), and the doors on the route (dicts with
    their arc length s); anchors = pose indices that shaping keeps (the waypoints between legs). The mission adds
    narrow_runs / narrow_places (path_shape.narrow_places, every one / joined: the autonomy stops before them) and
    goes_round (the warning of a route that goes round such places)."""

    def __init__(self, x, y, z, yaw, width, segments, map_version="", mode="", seg_s0=None, anchors=None):
        self.x, self.y = np.asarray(x, float), np.asarray(y, float)
        self.z = np.asarray(z, float)
        self.yaw = np.asarray(yaw, float)
        self.width = np.asarray(width, float)
        self.segments = list(segments)
        self.s = arclen(self.x, self.y)
        self.map_version = map_version
        self.mode = mode
        # arc length where each segment starts (segments carry their own length)
        if seg_s0 is not None and len(seg_s0) == len(self.segments):
            self.seg_s0 = np.asarray(seg_s0, float)
        else:
            L = np.array([float(sg.get("length_m") or 0.0) for sg in self.segments])
            scale = self.length / L.sum() if L.sum() > 0 else 1.0
            self.seg_s0 = np.r_[0.0, np.cumsum(L * scale)][:-1] if len(L) else np.zeros(0)
        n = len(self.x)
        self.anchors = [int(a) for a in (anchors or []) if 0 < int(a) < n - 1]
        self.clear = np.full(n, np.nan)
        self.gclear = np.full(n, np.nan)
        self.side_l = np.full(n, np.nan)          # free space left / right of the pose to geometric obstacles
        self.side_r = np.full(n, np.nan)
        self.free_l = np.full(n, np.nan)          # ... to the static map's obstacles alone (unknown ground: free)
        self.free_r = np.full(n, np.nan)
        self.narrow = np.zeros(n, bool)
        self.narrow_core = np.zeros(n, bool)
        self.doors = []
        self.narrow_runs, self.narrow_places = [], []
        self.goes_round = None
        self.shape_info = None

    def copy(self):
        r = Route(self.x, self.y, self.z, self.yaw, self.width, self.segments, self.map_version, self.mode,
                  self.seg_s0, self.anchors)
        r.clear, r.gclear, r.narrow, r.narrow_core = (self.clear.copy(), self.gclear.copy(), self.narrow.copy(),
                                                      self.narrow_core.copy())
        r.side_l, r.side_r, r.free_l, r.free_r = (self.side_l.copy(), self.side_r.copy(), self.free_l.copy(),
                                                  self.free_r.copy())
        r.doors = [dict(d) for d in self.doors]
        r.narrow_runs, r.narrow_places = [dict(q) for q in self.narrow_runs], [dict(q) for q in self.narrow_places]
        r.goes_round = self.goes_round
        r.shape_info = self.shape_info
        return r

    @classmethod
    def from_legs(cls, legs, map_version="", mode=""):
        keys = ("x", "y", "z", "yaw", "corridor_width_m")
        cat = {k: np.concatenate([np.asarray(r[k], float) for r in legs]) for k in keys}
        keep = np.r_[True, np.hypot(np.diff(cat["x"]), np.diff(cat["y"])) > 1e-6]
        segs = [s for r in legs for s in r["segments"]]
        # the junctions between legs (the waypoints) are anchors for shaping
        mark = np.zeros(len(cat["x"]), bool)
        ends = np.cumsum([len(r["x"]) for r in legs])[:-1] - 1
        mark[ends] = True
        anchors = list(np.flatnonzero(mark[keep]))
        return cls(cat["x"][keep], cat["y"][keep], cat["z"][keep], cat["yaw"][keep], cat["corridor_width_m"][keep],
                   segs, map_version, mode, anchors=anchors)

    @property
    def free(self):
        """Free width across each pose between the static map's obstacles."""
        return self.free_l + self.free_r

    def narrow_at(self, s0, s1=None):
        """Narrow-passage mode anywhere in [s0, s1] (s1 = s0: at s0)."""
        s1 = s0 if s1 is None else s1
        m = (self.s >= s0 - 0.13) & (self.s <= s1 + 0.13)
        return bool(self.narrow[m].any()) if m.any() else False

    def free_width(self, i, j):
        """Smallest free width across the path (static side extents, capped at 2 m a side) over poses i..j, or None."""
        sl, sr = getattr(self, "side_l", None), getattr(self, "side_r", None)
        if sl is None or sr is None or len(sl) != len(self.s):
            return None
        w = (np.asarray(sl, float) + np.asarray(sr, float))[i:j + 1]
        w = w[np.isfinite(w)]
        return round(float(w.min()), 2) if len(w) else None

    def mark_doors(self, need_m):
        """Marks each door on the route with need_m (the robot's width + margins) and too_narrow (its stored width_m is
        smaller); returns warnings()."""
        for d in self.doors:
            w = d.get("width_m")
            d["need_m"] = round(float(need_m), 2)
            d["too_narrow"] = bool(w is not None and float(w) < need_m)
        return self.warnings()

    def warnings(self):
        """Plan-time warnings (route GeoJSON "warnings", mission feedback "warnings"): the doors marked too narrow by
        mark_doors, {"kind": "door_narrow", "name", "id", "width_m", "need_m", "s_m"}; the narrow places the route goes
        round, {"kind": "narrow_round", "width_m", "need_m", "length_m", "direct_m"}; those on the route, {"kind":
        "narrow_place", "width_m", "need_m", "s_m", "s1_m" (its ends), "at"}. In words: warning_text."""
        out = [{"kind": "door_narrow", "name": d.get("name"), "id": d.get("id"), "width_m": round(float(d["width_m"]), 2),
                "need_m": d["need_m"], "s_m": round(float(d["s"]), 1)} for d in self.doors if d.get("too_narrow")]
        return out + ([self.goes_round] if self.goes_round else []) + [narrow_warning(q) for q in self.narrow_places]

    def narrow_intervals(self):
        """[(s0, s1)] stretches in narrow-passage mode."""
        m = np.r_[False, self.narrow, False].astype(int)
        d = np.diff(m)
        return [(float(self.s[a]), float(self.s[b - 1])) for a, b in zip(np.flatnonzero(d == 1),
                                                                         np.flatnonzero(d == -1))]

    @property
    def length(self):
        return float(self.s[-1]) if len(self.s) else 0.0

    def edges(self):
        return [sg["edge"] for sg in self.segments if sg.get("kind") == "edge"]

    def _seg_lengths(self):
        """Length of each segment along THIS route (seg_s0 boundaries; a shaped route is shorter than its graph
        edges: before 2026-12-03 "route 355 m (driven 391)"); the segments' own length_m without boundaries."""
        n = len(self.segments)
        if n and len(self.seg_s0) == n:
            ends = np.r_[np.asarray(self.seg_s0[1:], float), self.length]
            return np.maximum(ends - np.asarray(self.seg_s0, float), 0.0)
        return np.array([float(sg.get("length_m") or 0.0) for sg in self.segments])

    def driven_length(self):
        """Metres that need no permission: driven edges, or ground driven or known."""
        return float(sum(L for L, sg in zip(self._seg_lengths(), self.segments)
                         if sg.get("kind") != "approach" and sg.get("driven")))

    def inferred_length(self):
        return float(sum(L for L, sg in zip(self._seg_lengths(), self.segments)
                         if sg.get("kind") != "approach" and not sg.get("driven")))

    def ground_lengths(self):
        """Metres by kind of ground (driven / known / seen / doubtful) of a route planned on the grid; {} on the graph."""
        out = {}
        for L, sg in zip(self._seg_lengths(), self.segments):
            if sg.get("kind") == "ground":
                out[sg["ground"]] = round(out.get(sg["ground"], 0.0) + float(L), 1)
        return out

    def segment_at(self, s):
        if len(self.seg_s0) == 0:
            return None
        k = int(np.clip(np.searchsorted(self.seg_s0, s, side="right") - 1, 0, len(self.segments) - 1))
        return self.segments[k]

    def cut(self, s0):
        """The route from arc length s0 to its end as a leg (dict for Route.from_legs); the segment containing s0 keeps
        only its remaining length."""
        k = self.index_at(s0)
        segs = []
        if len(self.seg_s0):
            j = int(np.clip(np.searchsorted(self.seg_s0, s0, side="right") - 1, 0, len(self.segments) - 1))
            segs = [dict(sg) for sg in self.segments[j:]]
            scale = self.length / max(sum(float(sg.get("length_m") or 0.0) for sg in self.segments), 1e-9)
            done = (s0 - self.seg_s0[j]) / scale
            segs[0]["length_m"] = max(float(segs[0].get("length_m") or 0.0) - done, 0.0)
        return {"x": self.x[k:], "y": self.y[k:], "z": self.z[k:], "yaw": self.yaw[k:],
                "corridor_width_m": self.width[k:], "segments": segs}

    def folds(self, p):
        """Arc lengths of the folds (poses where the path turns back on itself: fold_angle_deg, fold_window_m; at a
        waypoint, fold_anchor_angle_deg)."""
        return [float(self.s[j]) for j in fold_tips(np.c_[self.x, self.y], self.s, p, self.anchors)]

    def index_at(self, s):
        return int(np.clip(np.searchsorted(self.s, s), 0, len(self.s) - 1))

    def poses(self, s0=0.0, s1=None):
        """(K, 3) x, y, yaw of the poses with s0 <= s <= s1."""
        s1 = self.length if s1 is None else s1
        m = (self.s >= s0 - 1e-9) & (self.s <= s1 + 1e-9)
        return np.c_[self.x[m], self.y[m], self.yaw[m]]

    def halfwidth(self, p):
        w = np.where(np.isfinite(self.width), self.width, 0.0) / 2 + p["corridor_margin_m"]
        return np.clip(w, p["corridor_min_half_m"], p["corridor_max_half_m"])

    def to_dict(self):
        return {"frame_id": "map", "map_version": self.map_version, "mode": self.mode,
                "length_m": round(self.length, 2), "driven_length_m": round(self.driven_length(), 2),
                "inferred_length_m": round(self.inferred_length(), 2), "edges": self.edges(),
                "x": [round(float(v), 3) for v in self.x], "y": [round(float(v), 3) for v in self.y],
                "yaw": [round(float(v), 4) for v in self.yaw],
                "corridor_width_m": [round(float(v), 2) for v in self.width], "segments": self.segments}

    def geojson(self, enu, props=None, step=1):
        z = np.where(np.isfinite(self.z), self.z, 0.0)
        lat, lon, _ = enu.to_geodetic(np.c_[self.x[::step], self.y[::step], z[::step]])
        if (len(self.x) - 1) % step:
            la2, lo2, _ = enu.to_geodetic(np.c_[self.x[-1:], self.y[-1:], z[-1:]])
            lat, lon = np.r_[lat, la2], np.r_[lon, lo2]
        def ll(x, y):
            a, b, _ = enu.to_geodetic(np.array([[float(x), float(y), 0.0]]))
            return [round(float(a[0]), 7), round(float(b[0]), 7)]
        nar = []
        for a, b in self.narrow_intervals():
            i, j = self.index_at(a), self.index_at(b)
            fw = self.free_width(i, j)
            nar.append({"s0_m": round(a, 1), "s1_m": round(b, 1), "free_width_min_m": fw,
                        "latlon0": ll(self.x[i], self.y[i]), "latlon1": ll(self.x[j], self.y[j])})
        pr = {"kind": "route", "map_version": self.map_version, "mode": self.mode, "length_m": round(self.length, 2),
              "driven_length_m": round(self.driven_length(), 2), "inferred_length_m": round(self.inferred_length(), 2),
              "edges": self.edges(), "ground_m": self.ground_lengths(),
              "narrow_m": [[round(a, 1), round(b, 1)] for a, b in self.narrow_intervals()],
              "narrow_stretches": nar,
              "doors": [{"name": d.get("name"), "id": d.get("id"), "s": round(float(d["s"]), 1),
                         "glass": bool(d.get("glass")), "door": d.get("door"),
                         "width_m": None if d.get("width_m") is None else round(float(d["width_m"]), 2),
                         "need_m": d.get("need_m"), "too_narrow": d.get("too_narrow"),
                         "latlon": ll(d["x"], d["y"]) if d.get("x") is not None else None} for d in self.doors],
              "warnings": self.warnings(),
              "shaped": bool((self.shape_info or {}).get("shaped"))}
        pr.update(props or {})
        return {"type": "FeatureCollection", "features": [
            {"type": "Feature", "geometry": {"type": "LineString",
                                             "coordinates": [[round(float(a), 8), round(float(b), 8)]
                                                             for a, b in zip(lon, lat)]},
             "properties": pr}]}


def narrow_warning(q):
    """The warning of a narrow place of the route (path_shape.narrow_places); measure_m: the width the fine near zone
    must measure for the robot to cross it (None: it never does), fine_map_m: its width on the version's fine map."""
    return {"kind": "narrow_place", "width_m": q["width_m"], "need_m": q["need_m"], "s_m": round(q["s"], 1),
            "s1_m": round(q["s1"], 1), "at": q["at"], "measure_m": q.get("measure_m"), "fine_map_m": q.get("fine_map_m")}


def warning_text(w):
    """A plan-time warning in words (mission messages, log)."""
    if w["kind"] == "door_narrow":
        return "door «%s» is %.2f m wide (the robot needs %.2f m)" % (w["name"], w["width_m"], w["need_m"])
    if w["kind"] == "narrow_round":
        return "goes round a narrow place %.2f m wide: %.0f m instead of %.0f m" % (
            w["width_m"], w["length_m"], w["direct_m"])
    if w["at"] == "start":
        return "starts inside a narrow place %.2f m wide: the robot drives out of it slowly" % w["width_m"]
    long_ = w["s1_m"] - w["s_m"]
    how = "cross it with the joystick"
    if w.get("measure_m"):
        how = "the robot measures it before entering (it needs %.2f m%s), else cross it with the joystick" % (
            w["measure_m"], "; the fine map says %.2f m" % w["fine_map_m"] if w.get("fine_map_m") is not None else "")
    return "narrow place %.2f m wide at %.0f m%s%s: %s" % (
        w["width_m"], w["s_m"], " (%.0f m long)" % long_ if long_ >= 2.0 else "",
        ", at the destination" if w["at"] == "goal" else "", how)


def simplify(P, tol):
    """Douglas-Peucker simplification of a polyline (N, 2) with tolerance tol (m); keeps both ends."""
    P = np.asarray(P, float)
    n = len(P)
    if n < 3:
        return P.copy()
    keep = np.zeros(n, bool)
    keep[[0, -1]] = True
    stack = [(0, n - 1)]
    while stack:
        a, b = stack.pop()
        if b - a < 2:
            continue
        A, B = P[a], P[b]
        d = B - A
        L = math.hypot(d[0], d[1])
        Q = P[a + 1:b] - A
        dist = np.abs(Q[:, 0] * d[1] - Q[:, 1] * d[0]) / L if L > 1e-9 else np.hypot(Q[:, 0], Q[:, 1])
        k = int(np.argmax(dist))
        if dist[k] > tol:
            m = a + 1 + k
            keep[m] = True
            stack += [(a, m), (m, b)]
    return P[keep]


# ------------------------------------------------------------------------------------------------ specs
def parse_geojson(obj, enu):
    """GeoJSON (str or dict: FeatureCollection / Feature / geometry) -> (mode, points (N, 2) map xy, properties).
    LineString / MultiLineString -> 'follow' the line; Point features / MultiPoint -> 'via' waypoints (in order of
    the property 'order' or 'seq' if present, else document order). Coordinates are [lon, lat] (RFC 7946)."""
    if isinstance(obj, (str, bytes)):
        obj = json.loads(obj)
    feats = []
    if obj.get("type") == "FeatureCollection":
        feats = obj.get("features", [])
    elif obj.get("type") == "Feature":
        feats = [obj]
    else:
        feats = [{"type": "Feature", "geometry": obj, "properties": {}}]
    lines, points, props = [], [], {}
    for k, f in enumerate(feats):
        g = f.get("geometry") or {}
        pr = f.get("properties") or {}
        t = g.get("type")
        if t == "LineString":
            lines.append(g["coordinates"])
            props.update(pr)
        elif t == "MultiLineString":
            lines.extend(g["coordinates"])
            props.update(pr)
        elif t == "Point":
            points.append((pr.get("order", pr.get("seq", k)), g["coordinates"]))
        elif t == "MultiPoint":
            for q, c in enumerate(g["coordinates"]):
                points.append((k + q * 1e-3, c))
            props.update(pr)
    for key in ("allow_inferred", "max_speed", "map_version", "edge_ids", "final_yaw_deg", "park"):
        if key in obj and key not in props:
            props[key] = obj[key]

    def to_xy(coords):
        C = np.asarray(coords, float)
        if C.ndim != 2 or C.shape[1] < 2 or len(C) == 0:
            raise ValueError("bad coordinates")
        return latlon_to_xy(enu, C[:, 1], C[:, 0])
    if lines:
        return "follow", np.vstack([to_xy(c) for c in lines]), props
    if points:
        points.sort(key=lambda q: q[0])
        return "via", to_xy([c for _, c in points]), props
    raise ValueError("GeoJSON without LineString or Point geometry")


def latlon_to_xy(enu, lat, lon):
    lat, lon = np.atleast_1d(np.asarray(lat, float)), np.atleast_1d(np.asarray(lon, float))
    e = np.atleast_2d(enu.to_enu(lat, lon, np.full(len(lat), enu.h0)))
    return e[:, :2].copy()


def polyline_distance(P, A, B):
    """Distance of points P (N, 2) to the polyline with segments A[k] -> B[k] (M, 2)."""
    d = B - A
    L2 = np.maximum(np.sum(d * d, 1), 1e-12)
    out = np.full(len(P), np.inf)
    for s in range(0, len(P), 512):
        Q = P[s:s + 512]
        t = np.clip(np.einsum("nmk,mk->nm", Q[:, None, :] - A[None], d) / L2[None], 0, 1)
        X = A[None] + t[..., None] * d[None]
        out[s:s + 512] = np.sqrt(np.min(np.sum((X - Q[:, None, :]) ** 2, -1), 1))
    return out


# ------------------------------------------------------------------------------------------------ planner
class _Planner(R.RoutePlanner):
    """RoutePlanner with excluded edges and per-edge extra factors (map matching); the pieces of a cut edge
    (GraphRouter.cut) are excluded and reported under its id."""

    def __init__(self, graph, params, excluded=(), extra=None):
        self._excluded = set(int(e) for e in excluded)
        self._extra = extra or {}
        R.RoutePlanner.__init__(self, graph, params)

    def usable(self, e):
        if int(e.get("of", e["id"])) in self._excluded or self._extra.get(int(e["id"]), 1.0) == float("inf"):
            return False
        return R.RoutePlanner.usable(self, e)

    def to_path(self, *args):
        r = R.RoutePlanner.to_path(self, *args)
        for sg in r["segments"]:
            if sg["edge"] is not None:
                sg["edge"] = self.edges[sg["edge"]].get("of", sg["edge"])
        return r

    def edge_factor(self, e):
        return R.RoutePlanner.edge_factor(self, e) * self._extra.get(int(e["id"]), 1.0)


def approach_length(route):
    """Length of the route off the planner's ground (from the robot to it; on the graph, also from the last edge to the
    destination)."""
    return sum(float(sg.get("length_m") or 0.0) for sg in route.segments if sg.get("kind") == "approach")


def zone_name(z):
    """Where a closed zone is, in words."""
    return "edge %s" % z["edge"] if z.get("edge") is not None else "(%.1f, %.1f)" % (z["x"], z["y"])


def route_leg(planner, a, b, names, k):
    """planner.route(a, b) for the leg names[k] -> names[k + 1] of a request; a routing.RouteError is re-raised naming
    the offending point (.point = its index, .name, .dist_m)."""
    try:
        return planner.route(a, b)
    except R.RouteError as e:
        if e.code == "snap":
            j = k if e.start_m > e.max_m else k + 1
            d = e.start_m if j == k else e.goal_m
            raise R.RouteError("%s is %.1f m from the graph (max %.1f)" % (names[j], d, e.max_m), "snap", e.start_m,
                               e.goal_m, e.max_m, point=j, name=names[j], dist_m=d)
        raise R.RouteError("%s and %s are in different parts of the graph" % (names[k], names[k + 1]), e.code,
                           point=k + 1, name=names[k + 1])


class GraphRouter(object):
    def __init__(self, graph, params=None, route_params=None):
        """graph: pathgraph.load_yaml dict (map frame) with its georef."""
        self.g = graph
        self.p = merged(params)
        self.rp = dict(route_params or {})
        self.enu = EnuFrame.from_dict(graph["georef"]) if graph.get("georef") else None
        self.version = str(graph.get("version", ""))
        self.edges = {int(e["id"]): e for e in graph["edges"]}
        self.max_snap_m = float(R.merged(self.rp)["max_snap_m"])
        self._snap_planners = {}
        self.excluded = frozenset()                         # edges closed whole (close)
        self._open, self._zones = None, []

    @classmethod
    def from_file(cls, path, params=None, route_params=None):
        return cls(PG.load_yaml(path), params, route_params)

    def planner(self, excluded=(), allow_inferred=None, extra=None):
        rp = dict(self.rp)
        ai = self.p["allow_inferred"] if allow_inferred is None else allow_inferred
        rp["driven_only"] = not ai
        return _Planner(self.g, rp, self.excluded | set(excluded), extra)

    def plan_via(self, points, excluded=(), allow_inferred=None, mode="via", names=None, robot=True):
        """Leg by leg through the points (N, 2). names: one per point for the errors (default 'point <k>'): a
        routing.RouteError names the offending point (its index in .point). robot: of GridRouter; here the first point is
        like the others."""
        pl = self.planner(excluded, allow_inferred)
        P = np.asarray(points, float)[:, :2]
        if len(P) < 2:
            raise ValueError("a route needs at least two points")
        names = list(names) if names is not None else ["point %d" % k for k in range(len(P))]
        legs = [route_leg(pl, P[k], P[k + 1], names, k) for k in range(len(P) - 1)]
        return Route.from_legs(legs, self.version, mode)

    def plan_follow(self, polyline, excluded=(), allow_inferred=None, start=None, start_name="start"):
        """Map matching of a polyline (N, 2): cheapest route from its first to its last point (or from `start`, named
        start_name in the errors) whose edges stay close to the line."""
        L = np.asarray(polyline, float)[:, :2]
        if len(L) < 2:
            raise ValueError("a line needs at least two points")
        A, B = L[:-1], L[1:]
        extra = {}
        for eid, e in self.edges.items():
            P = np.asarray(e["points"], float)[:, :2]
            s = arclen(P[:, 0], P[:, 1])
            n = max(2, int(math.ceil(s[-1] / self.p["follow_sample_m"])) + 1)
            si = np.linspace(0, s[-1], n)
            Q = np.c_[np.interp(si, s, P[:, 0]), np.interp(si, s, P[:, 1])]
            dm = float(np.mean(polyline_distance(Q, A, B)))
            extra[eid] = float("inf") if dm > self.p["follow_max_dev_m"] else 1.0 + (dm / self.p["follow_dev_scale_m"]) ** 2
        pl = self.planner(excluded, allow_inferred, extra)
        s0 = L[0] if start is None else np.asarray(start, float)[:2]
        names = [start_name if start is not None else "line start", "line start", "line end"]
        try:
            r = pl.route(s0, L[-1])
        except ValueError:
            # the start (robot) may be off the matched edges: plain route to the line's start, then follow
            r0 = route_leg(self.planner(excluded, allow_inferred), s0, L[0], names, 0)
            return Route.from_legs([r0, route_leg(pl, L[0], L[-1], names, 1)], self.version, "follow")
        return Route.from_legs([r], self.version, "follow")

    def edges_polyline(self, edge_ids):
        """Geometry of a node-connected edge sequence (this version) as one polyline (orientation fixed by the
        shared nodes)."""
        pts = []
        prev = None
        ids = [int(e) for e in edge_ids]
        for k, eid in enumerate(ids):
            e = self.edges[eid]
            P = np.asarray(e["points"], float)[:, :2]
            if prev is None:
                if k + 1 < len(ids):
                    nxt = self.edges[ids[k + 1]]
                    fwd = e["v"] in (nxt["u"], nxt["v"])
                else:
                    fwd = True
            else:
                if e["u"] == prev:
                    fwd = True
                elif e["v"] == prev:
                    fwd = False
                else:
                    raise ValueError("edges %d and %d are not connected" % (ids[k - 1], eid))
            if not fwd:
                P = P[::-1]
            prev = e["v"] if fwd else e["u"]
            pts.append(P if not pts else P[1:])
        return np.vstack(pts)

    def plan_edges(self, edge_ids, start=None, excluded=(), allow_inferred=None, start_name="start"):
        """Edge sequence of THIS version -> follow its geometry (also re-checks usability / inferred edges)."""
        missing = [e for e in edge_ids if int(e) not in self.edges]
        if missing:
            raise ValueError("unknown edge ids %s (another map version? send the geometry instead)" % missing)
        return self.plan_follow(self.edges_polyline(edge_ids), excluded, allow_inferred, start=start,
                                start_name=start_name)

    def cut(self, cuts):
        """This router with its graph cut at cuts = [(edge id, xy)]: no route passes there, and each side of the edge is
        still reached from its own side (excluding the edge would take a start or a destination on it to another path).
        Routes keep the edge ids of the version."""
        at = {}
        for eid, xy in cuts:
            at.setdefault(int(eid), []).append(project_s(self.edges[int(eid)]["points"], xy))
        nodes, edges = list(self.g["nodes"]), []
        nid, new = max(n["id"] for n in nodes), max(self.edges)
        for e in self.g["edges"]:
            if int(e["id"]) not in at:
                edges.append(e)
                continue
            P = np.asarray(e["points"], float)
            b = [0.0] + sorted(at[int(e["id"])]) + [float(arclen(P[:, 0], P[:, 1])[-1])]
            for j, (s0, s1) in enumerate(zip(b[:-1], b[1:])):
                if s1 - s0 < 1e-3:
                    continue
                Q = R.cut(P, s0, s1)
                new += 1
                piece = dict(e, id=new, of=int(e["id"]), points=Q, length_m=float(s1 - s0))
                for end, q, free in (("u", Q[0], j > 0), ("v", Q[-1], j < len(b) - 2)):
                    if free:                              # a dead end of its own at the cut
                        nid += 1
                        piece[end] = nid
                        nodes.append({"id": nid, "x": float(q[0]), "y": float(q[1]), "z": float(q[2]), "degree": 1,
                                      "kind": "end"})
                edges.append(piece)
        r = GraphRouter(dict(self.g, nodes=nodes, edges=edges), self.p, self.rp)
        r.version = self.version
        r.edges.update(self.edges)                        # a sequence of the version's edges still has its geometry
        return r

    def close(self, zones):
        """This router with the zones closed: the edge of a narrow place is cut there (cut), that of a blockage is not
        used at all."""
        if not zones:
            return self
        base, zones = self._open or self, self._zones + list(zones)
        cuts = [(z["edge"], (z["x"], z["y"])) for z in zones if z["kind"] == "narrow"]
        r = base.cut(cuts) if cuts else copy.copy(base)
        r._snap_planners, r._open, r._zones = {}, base, zones
        r.excluded = frozenset(z["edge"] for z in zones if z["kind"] != "narrow")
        return r

    def adds(self, zone):
        """Whether closing the zone changes anything."""
        return zone["edge"] not in self.excluded

    def blockage(self, route, s, cells=None, stuck_at=None):
        """The zone to close for a blockage of the route at arc length s (see GridRouter.blockage), or None: the edge of the
        route segment there; on a segment without an edge (the approach from an off-graph robot, a connector's ends, the
        goal approach) the nearest segment with one (ahead first)."""
        segs, s0 = route.segments, route.seg_s0
        if not segs or not len(s0):
            return None
        k = int(np.clip(np.searchsorted(s0, s, side="right") - 1, 0, len(segs) - 1))
        for j in sorted(range(len(segs)), key=lambda j: (abs(j - k), j < k)):
            if segs[j].get("edge") is not None:
                i = route.index_at(s)
                return {"kind": "obstacle", "x": float(route.x[i]), "y": float(route.y[i]), "edge": int(segs[j]["edge"])}
        return None

    def narrow(self, route, q):
        """The zone to close for a narrow place of the route (path_shape.narrow_places)."""
        return {"kind": "narrow", "x": q["x"], "y": q["y"], "edge": q["edge"]}

    def way_out(self, zone, robot_xy):
        """How the robot leaves a blockage: the leg back along the blocked edge to the node behind it and that node's
        xy, from where the rest is planned."""
        return self.back_to_node(zone["edge"], robot_xy, (zone["x"], zone["y"]))

    def direct(self, a, b):
        """Whether the robot may drive straight from a to b (GridRouter.direct): the graph does not know."""
        return True

    def ground(self):
        """The grid router's ground for the route shaping (GridRouter.ground); the graph has none."""
        return None

    def back_to_node(self, eid, robot_xy, block_xy):
        """The robot is on edge eid and the edge is blocked at block_xy: the leg back along the edge to the node behind
        the robot (a routing.to_path-like dict) and that node's xy."""
        e = self.edges[int(eid)]
        P = np.asarray(e["points"], float)
        s = arclen(P[:, 0], P[:, 1])
        sr, sb = project_s(P, robot_xy), project_s(P, block_xy)
        to_u = sb >= sr
        Q = R.cut(P, sr, 0.0 if to_u else s[-1])
        node = self.g["nodes"][[n["id"] for n in self.g["nodes"]].index(e["u"] if to_u else e["v"])]
        Q = np.vstack([np.r_[np.asarray(robot_xy, float)[:2], np.nan][None], Q])
        ss = arclen(Q[:, 0], Q[:, 1])
        n = max(2, int(math.ceil(ss[-1] / 0.25)) + 1)
        si = np.linspace(0, ss[-1], n)
        X, Y = np.interp(si, ss, Q[:, 0]), np.interp(si, ss, Q[:, 1])
        zok = np.isfinite(Q[:, 2])
        Z = np.interp(si, ss[zok], Q[zok, 2]) if zok.any() else np.zeros(n)
        yaw = np.arctan2(np.gradient(Y), np.gradient(X)) if n > 1 else np.zeros(n)
        leg = {"x": X, "y": Y, "z": Z, "yaw": yaw, "corridor_width_m": np.full(n, e.get("width_p10_m") or 0.0),
               "segments": [{"kind": "edge", "edge": int(eid), "u": e["u"], "v": e["v"], "driven": bool(e.get("driven")),
                             "length_m": round(float(ss[-1]), 2), "back": True}]}
        return leg, np.array([node["x"], node["y"]], float)

    def snap(self, xy, allow_inferred=None):
        """Nearest point of the usable graph to xy (map frame): the routing planner's own snap (routing.RoutePlanner:
        usable edges of the main component; driven edges only unless allow_inferred), i.e. where a route to / from xy
        starts. The one snapping rule for the route manager and the GUI. -> dict(edge, s, dist_m, xy (2,), driven)."""
        ai = bool(self.p["allow_inferred"] if allow_inferred is None else allow_inferred)
        pl = self._snap_planners.get(ai)
        if pl is None:
            pl = self._snap_planners[ai] = self.planner(allow_inferred=ai)
        eid, s, d, q = pl.snap(xy)
        return {"edge": int(eid), "s": float(s), "dist_m": float(d), "xy": np.asarray(q, float),
                "driven": bool(self.edges[int(eid)].get("driven"))}

    def snap_distance(self, xy):
        return self.snap(xy, True)["dist_m"]


# ------------------------------------------------------------------------------------------------ progress
class RouteTracker(object):
    """Progress of the robot along a route: windowed projection (a route that passes the same place twice does
    not make the progress jump), inside the current leg. Legs = the stretches between folds (Route.folds); the way out to
    a waypoint and the way back overlap, so the next leg starts only at the fold (fold_reach_m), or with advance() /
    seek()."""

    def __init__(self, route, params=None):
        self.r = route
        self.p = merged(params)
        self.s = 0.0
        A = np.c_[route.x, route.y]
        self.A, self.B = A[:-1], A[1:]
        self.started = False
        self.legs = [0.0] + route.folds(self.p) + [route.length]
        self.leg = 0
        self.s_min = 0.0                # the progress does not go back past this (seek)

    @property
    def leg_start(self):
        return self.legs[self.leg]

    @property
    def leg_end(self):
        return self.legs[self.leg + 1]

    @property
    def last_leg(self):
        return self.leg >= len(self.legs) - 2

    def fold_distance(self, xy):
        """Distance of the robot to the fold that ends the leg: the larger of along the route and straight; inf on the
        last leg."""
        if self.last_leg:
            return float("inf")
        k = self.r.index_at(self.leg_end)
        return max(self.leg_end - self.s, float(np.hypot(xy[0] - self.r.x[k], xy[1] - self.r.y[k])))

    def advance(self):
        """The fold was reached: the next leg."""
        if not self.last_leg:
            self.leg += 1
            self.s = self.leg_start

    def seek(self, s, keep=False):
        """Set the progress (and its leg); keep: it does not go back from there, also when an earlier stretch of the route
        is nearer (the end of a detour)."""
        self.s = float(s)
        self.s_min = self.s if keep else 0.0
        self.leg = int(np.clip(np.searchsorted(self.legs, self.s, side="right") - 1, 0, len(self.legs) - 2))

    def update(self, xy):
        """Returns (s, cross-track distance)."""
        q = np.asarray(xy, float)[:2]
        r = self.r
        if not self.started:
            lo, hi = 0.0, r.length
            self.started = True
        else:
            lo, hi = max(self.s - self.p["track_back_m"], self.s_min), self.s + self.p["track_ahead_m"]
        k0 = max(int(np.searchsorted(r.s, lo)) - 1, 0)
        k1 = min(int(np.searchsorted(r.s, hi)) + 1, len(self.A))
        k0, k1 = max(k0, r.index_at(self.leg_start)), min(k1, r.index_at(self.leg_end))
        A, B = self.A[k0:k1], self.B[k0:k1]
        if len(A) == 0:
            return self.s, float(np.hypot(q[0] - r.x[-1], q[1] - r.y[-1]))
        d = B - A
        L2 = np.maximum(np.sum(d * d, 1), 1e-12)
        t = np.clip(np.sum((q - A) * d, 1) / L2, 0, 1)
        X = A + t[:, None] * d
        dist = np.hypot(X[:, 0] - q[0], X[:, 1] - q[1])
        k = int(np.argmin(dist))
        sk = r.s[k0:k0 + len(A)] + t * np.sqrt(L2)
        near = np.flatnonzero(dist <= dist[k] + self.p["track_tie_m"])
        if len(near) > 1 and np.ptp(sk[near]) > 2.0:
            # two stretches about as close (a route out and back along the same path): the one nearest the progress,
            # forward preferred (before 2026-12-03 the nearest by a few cm won: the progress jumped 10 m to the way back
            # after a detour, fuzz v2 seed 217)
            order = near[np.argsort(sk[near])]
            best = None
            for grp in np.split(order, np.flatnonzero(np.diff(sk[order]) > 2.0) + 1):
                j = int(grp[np.argmin(dist[grp])])
                ds = float(sk[j]) - self.s
                cost = ds if ds >= 0 else -3.0 * ds
                if best is None or cost < best[0]:
                    best = (cost, j)
            k = best[1]
        self.s = max(float(sk[k]), self.s_min)
        if self.fold_distance(q) <= self.p["fold_reach_m"]:
            self.advance()
        return self.s, float(dist[k])

    @property
    def remaining(self):
        return max(self.r.length - self.s, 0.0)


# ------------------------------------------------------------------------------------------------ grids
def transform_xy(T, xy):
    """Apply a 2D-relevant part of a 4x4 transform to (N, 2) points."""
    xy = np.asarray(xy, float)
    return xy @ T[:2, :2].T + T[:2, 3]


def sweep(poses_xyyaw, grid, p, margin=None):
    """Robot footprint swept along poses (K, 3) on grid (bool mask)."""
    P = np.asarray(poses_xyyaw, float)
    if len(P) == 0:
        return np.zeros(grid.shape, bool)
    if len(P) > 1:
        P = T.densify_poses(P[:, 0], P[:, 1], P[:, 2], step=0.1, max_gap=1.0)
    m = p["block_margin_m"] if margin is None else margin
    return T.sweep_footprint(P, grid, p["robot_length_m"], p["robot_width_m"], margin=m)


def first_blocked(route, s0, grid, lethal, T_grid_map, p, robot_pose=None, s_max=None):
    """Arc length of the first route pose in [s0, s0 + block_check_m] (up to s_max) whose footprint overlaps a lethal cell of
    `grid` (whose frame is T_grid_map * map), or None. Returns (s_block, n_cells). robot_pose (x, y, yaw in map): cells
    inside the robot's current footprint are not obstacles (the robot occupies them: map / localization artefacts, e.g.
    leaving the lab's parking spot within centimetres of its columns)."""
    s1 = s0 + p["block_check_m"] if s_max is None else min(s0 + p["block_check_m"], s_max)
    P = route.poses(s0, s1)
    if len(P) == 0:
        return None, 0
    xy = transform_xy(T_grid_map, P[:, :2])
    rot = math.atan2(T_grid_map[1, 0], T_grid_map[0, 0])
    yaw = P[:, 2] + rot
    Q = np.c_[xy, yaw]
    sw = sweep(Q, grid, p)
    hit = sw & lethal
    if robot_pose is not None and hit.any():
        q = transform_xy(T_grid_map, np.asarray(robot_pose[:2], float)[None])[0]
        hit &= ~sweep(np.array([[q[0], q[1], float(robot_pose[2]) + rot]]), grid, p)
    if not hit.any():
        return None, 0
    # first pose whose own footprint hits
    jj, ii = np.nonzero(hit)
    X = grid.x0 + (ii + 0.5) * grid.res
    Y = grid.y0 + (jj + 0.5) * grid.res
    d = np.hypot(X[:, None] - xy[None, :, 0], Y[:, None] - xy[None, :, 1])
    k = int(np.min(np.argmin(d, axis=1)))
    s_pts = route.s[(route.s >= s0 - 1e-9) & (route.s <= s1 + 1e-9)]
    return float(s_pts[min(k, len(s_pts) - 1)]), int(hit.sum())


def live_points(live, xy, radius):
    """Centres of the live lethal cells within radius of xy, in the map frame ((K, 2))."""
    grid, lethal, T = live["grid"], live["lethal"], live["T_grid_map"]
    jj, ii = np.nonzero(lethal)
    if not len(ii):
        return np.zeros((0, 2))
    P = transform_xy(np.linalg.inv(T), np.c_[grid.x0 + (ii + 0.5) * grid.res, grid.y0 + (jj + 0.5) * grid.res])
    return P[np.hypot(P[:, 0] - xy[0], P[:, 1] - xy[1]) <= radius]


def front_clearance(pose, live, p, lateral_m=0.6, ahead_m=3.0, static=None, margin_m=0.08):
    """Distance (m) from the robot footprint to the nearest lethal live cell in front of it (x > 0 in the robot
    frame, |y| <= half width + lateral_m, up to ahead_m beyond the bumper); inf if none. pose: (x, y, yaw) in map.
    static ((GridSpec, mask) in the map frame): what it explains (the wall or the hedge beside the path) counts only
    where the robot would run into it: beyond the bumper, |y| <= half width + margin_m."""
    grid, lethal, T = live["grid"], live["lethal"], live["T_grid_map"]
    if not lethal.any():
        return float("inf")
    q = transform_xy(T, np.asarray(pose[:2], float)[None])[0]
    yaw = pose[2] + math.atan2(T[1, 0], T[0, 0])
    hl, hw = p["robot_length_m"] / 2, p["robot_width_m"] / 2
    jj, ii = np.nonzero(lethal)
    X = grid.x0 + (ii + 0.5) * grid.res - q[0]
    Y = grid.y0 + (jj + 0.5) * grid.res - q[1]
    c, s = math.cos(yaw), math.sin(yaw)
    u, v = c * X + s * Y, -s * X + c * Y
    m = (u > 0) & (u <= hl + ahead_m) & (np.abs(v) <= hw + lateral_m)
    if static is not None:
        k = np.nonzero(m & ((u <= hl) | (np.abs(v) > hw + margin_m)))[0]
        if len(k):
            P = transform_xy(np.linalg.inv(T), np.c_[X[k] + q[0], Y[k] + q[1]])       # live grid frame -> map
            m[k[explained_by_static(P, static)]] = False
    if not m.any():
        return float("inf")
    du = np.maximum(u[m] - hl, 0.0)
    dv = np.maximum(np.abs(v[m]) - hw, 0.0)
    return float(np.min(np.hypot(du, dv)))


def side_clearance(pose, live, p, ahead_m=1.0, lateral_m=0.6):
    """Distance (m) from the robot footprint to the nearest lethal live cell beside or just ahead of it (robot frame
    -hl <= x <= hl + ahead_m, |y| <= half width + lateral_m); inf if none (narrow-passage speed)."""
    grid, lethal, Tg = live["grid"], live["lethal"], live["T_grid_map"]
    if not lethal.any():
        return float("inf")
    q = transform_xy(Tg, np.asarray(pose[:2], float)[None])[0]
    yaw = pose[2] + math.atan2(Tg[1, 0], Tg[0, 0])
    hl, hw = p["robot_length_m"] / 2, p["robot_width_m"] / 2
    jj, ii = np.nonzero(lethal)
    X = grid.x0 + (ii + 0.5) * grid.res - q[0]
    Y = grid.y0 + (jj + 0.5) * grid.res - q[1]
    c, sn = math.cos(yaw), math.sin(yaw)
    u, v = c * X + sn * Y, -sn * X + c * Y
    m = (u >= -hl) & (u <= hl + ahead_m) & (np.abs(v) <= hw + lateral_m)
    if not m.any():
        return float("inf")
    return float(np.min(np.hypot(np.maximum(np.abs(u[m]) - hl, 0.0), np.maximum(np.abs(v[m]) - hw, 0.0))))


def unexpected_in_sweep(route, s0, s1, live, static, p, margin):
    """Live lethal cells NOT explained by the static map (static: (GridSpec, mask) in the map frame, or None = every
    cell counts) inside the footprint grown by -margin (margin < 0 grows it) swept along the route poses in [s0, s1].
    Returns (arc length of the first pose that touches one or None, number of such cells, fraction of the swept cells
    observed (not unknown))."""
    P = route.poses(s0, s1)
    if len(P) == 0:
        return None, 0, 1.0
    Tg, grid = live["T_grid_map"], live["grid"]
    xy = transform_xy(Tg, P[:, :2])
    Q = np.c_[xy, P[:, 2] + math.atan2(Tg[1, 0], Tg[0, 0])]
    sw = sweep(Q, grid, p, margin)
    n_sw = int(sw.sum())
    seen = 1.0 if n_sw == 0 else float(np.mean(~live["unknown"][sw]))
    hit = sw & live["lethal"]
    if hit.any() and static is not None:
        jj, ii = np.nonzero(hit)
        C = np.c_[grid.x0 + (ii + 0.5) * grid.res, grid.y0 + (jj + 0.5) * grid.res]
        exp = explained_by_static(transform_xy(np.linalg.inv(Tg), C), static)
        hit[jj[exp], ii[exp]] = False
    if not hit.any():
        return None, 0, seen
    jj, ii = np.nonzero(hit)
    X = grid.x0 + (ii + 0.5) * grid.res
    Y = grid.y0 + (jj + 0.5) * grid.res
    d = np.hypot(X[:, None] - xy[None, :, 0], Y[:, None] - xy[None, :, 1])
    k = int(np.min(np.argmin(d, axis=1)))
    s_pts = route.s[(route.s >= s0 - 1e-9) & (route.s <= s1 + 1e-9)]
    return float(s_pts[min(k, len(s_pts) - 1)]), int(hit.sum()), seen


def intrusions_in_sweep(route, s0, s1, live, p, margin, intrude_m, robot_pose=None, static=None):
    """Live lethal cells reaching the footprint grown by -margin (margin < 0 grows it) swept along the route poses in
    [s0, s1] that stand INSIDE the free space the static map gives beside the path: closer to the path than the route's
    static side extent there (route.side_l / side_r, the free space to the first geometric obstacle) by more than
    intrude_m (the localization / cell tolerance). A box against the passage's wall protrudes into it and counts; the
    wall itself does not. Cells inside the robot's current footprint (robot_pose) are ignored, and so are the static
    map's own obstacles (static: (GridSpec, undilated mask); within static_cell_tol_m). Poses without side
    extents (no static c-space) count every cell. Returns (arc length where the footprint first reaches one or None,
    number of such cells)."""
    m = (route.s >= s0 - 1e-9) & (route.s <= s1 + 1e-9)
    idx = np.flatnonzero(m)
    if len(idx) == 0:
        return None, 0
    Tg, grid = live["T_grid_map"], live["grid"]
    P = np.c_[route.x[idx], route.y[idx], route.yaw[idx]]
    rot = math.atan2(Tg[1, 0], Tg[0, 0])
    xy = transform_xy(Tg, P[:, :2])
    # cells whose surface (half a cell from the centre) reaches the grown footprint
    hit = sweep(np.c_[xy, P[:, 2] + rot], grid, p, margin - grid.res / 2.0) & live["lethal"]
    if robot_pose is not None and hit.any():
        q = transform_xy(Tg, np.asarray(robot_pose[:2], float)[None])[0]
        hit &= ~sweep(np.array([[q[0], q[1], float(robot_pose[2]) + rot]]), grid, p)
    if not hit.any():
        return None, 0
    jj, ii = np.nonzero(hit)
    C = transform_xy(np.linalg.inv(Tg), np.c_[grid.x0 + (ii + 0.5) * grid.res, grid.y0 + (jj + 0.5) * grid.res])
    k = np.argmin((C[:, None, 0] - P[None, :, 0]) ** 2 + (C[:, None, 1] - P[None, :, 1]) ** 2, axis=1)
    u = -np.sin(P[k, 2]) * (C[:, 0] - P[k, 0]) + np.cos(P[k, 2]) * (C[:, 1] - P[k, 1])
    # the static free space beside the path: the smallest side extent within +-side_window_m (a single perpendicular
    # ray passes through niches / doorways while the jambs next to them are walls)
    w = max(int(round(p.get("side_window_m", 1.0) / max(np.median(np.diff(route.s)) if len(route.s) > 1 else 0.25,
                                                         1e-3))), 0)
    sl_, sr_ = route.side_l, route.side_r
    if w > 0:
        from scipy import ndimage
        sl_ = ndimage.minimum_filter1d(np.where(np.isfinite(sl_), sl_, np.inf), 2 * w + 1, mode="nearest")
        sr_ = ndimage.minimum_filter1d(np.where(np.isfinite(sr_), sr_, np.inf), 2 * w + 1, mode="nearest")
        sl_, sr_ = np.where(np.isfinite(sl_), sl_, np.nan), np.where(np.isfinite(sr_), sr_, np.nan)
    side = np.where(u > 0, sl_[idx][k], sr_[idx][k])
    surf = np.abs(u) - grid.res / 2.0
    bad = ~np.isfinite(side) | (surf < side - intrude_m)
    if static is not None and bad.any():
        t = p["static_cell_tol_m"]
        for dx, dy in ((0.0, 0.0), (t, 0.0), (-t, 0.0), (0.0, t), (0.0, -t)):
            bad &= ~explained_by_static(C + [dx, dy], static)
    if not bad.any():
        return None, 0
    s_cell = route.s[idx][k[bad]]
    return float(max(np.min(s_cell) - p["robot_length_m"] / 2.0, s0)), int(bad.sum())


def blocking_cells(route, s, live, p, static=None, join_m=1.2, reach_m=1.5):
    """Map xy (K, 2) of the live obstacle that blocks the route at arc length s: the lethal cells the footprint (grown by
    0.2 m) meets over the next reach_m, and those joined to them by gaps narrower than join_m that are not the static
    map's own obstacles (static: (GridSpec, mask), see explained_by_static)."""
    from scipy import ndimage
    from umh_map_builder.elevation import disk
    grid, Tg = live["grid"], live["T_grid_map"]
    P = route.poses(max(s - 0.5, 0.0), s + reach_m)
    if len(P) == 0 or not live["lethal"].any():
        return np.zeros((0, 2))
    Q = np.c_[transform_xy(Tg, P[:, :2]), P[:, 2] + math.atan2(Tg[1, 0], Tg[0, 0])]
    hit = sweep(Q, grid, p, -0.2) & live["lethal"]
    if not hit.any():
        return np.zeros((0, 2))
    jj, ii = np.nonzero(live["lethal"])
    C = transform_xy(np.linalg.inv(Tg), np.c_[grid.x0 + (ii + 0.5) * grid.res, grid.y0 + (jj + 0.5) * grid.res])
    keep = hit[jj, ii]
    if static is not None:
        keep |= ~explained_by_static(C, static)
    else:
        keep[:] = True
    jj, ii, C = jj[keep], ii[keep], C[keep]
    m = np.zeros(grid.shape, bool)
    m[jj, ii] = True
    lab, _ = ndimage.label(ndimage.binary_dilation(m, structure=disk(join_m / 2.0 / grid.res)), np.ones((3, 3), bool))
    return C[np.isin(lab[jj, ii], np.unique(lab[hit]))]


def static_obstacle_mask(cls, reasons, res, tolerance_m=0.5):
    """Map-frame mask of the cells within tolerance_m of an obstacle the static map knows: traversability class LETHAL
    for its geometry (obstacle / step / slope / roughness; cells lethal only for their surface, e.g. grass, are not
    obstacles). The tolerance absorbs the localization error and the live / static cell alignment."""
    from scipy import ndimage
    from umh_map_builder.elevation import disk
    geo = (cls == T.LETHAL) & ((reasons & T.R_GEOMETRIC) > 0)
    r = tolerance_m / res
    return ndimage.binary_dilation(geo, structure=disk(r)) if r >= 0.5 else geo


def load_static_mask(vdir, tolerance_m=0.5, with_raw=False):
    """(GridSpec, mask) of static_obstacle_mask over the whole map version (its traversability product tiles);
    with_raw: (GridSpec, mask, undilated mask) (the room check of a turn in place, turn_room)."""
    from umh_map_builder import products as PRD
    g, L = PRD.read_layers(vdir, "traversability", ["cls", "reasons"])
    m = static_obstacle_mask(L["cls"], L["reasons"], g.res, tolerance_m)
    if with_raw:
        return g, m, static_obstacle_mask(L["cls"], L["reasons"], g.res, 0.0)
    return g, m


def wrap_angle(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def turn_room(pose, yaw_to, p, live=None, static=None, margin_m=0.1, step_deg=5.0):
    """Room to turn in place from pose (x, y, yaw) to yaw_to (the shorter way): the robot footprint grown by margin_m,
    swept over the intermediate yaws, must not reach a lethal cell of the live grid (live: dict as for first_blocked)
    nor of the static obstacle mask (static: (GridSpec, undilated mask) in the map frame) OUTSIDE the footprint it
    already covers (map noise under the robot does not count). Returns (ok, reason in English)."""
    d = wrap_angle(float(yaw_to) - float(pose[2]))
    n = max(2, int(math.ceil(abs(math.degrees(d)) / step_deg)) + 1)
    yaws = float(pose[2]) + np.linspace(0.0, d, n)
    P = np.c_[np.full(n, float(pose[0])), np.full(n, float(pose[1])), yaws]
    L_, W_ = p["robot_length_m"], p["robot_width_m"]
    if static is not None:
        sg, smask = static
        sw = T.sweep_footprint(P, sg, L_, W_, margin=-margin_m)
        now = T.sweep_footprint(P[:1], sg, L_, W_, margin=-margin_m)
        hit = sw & ~now & smask
        if hit.any():
            return False, "static obstacle within the turn (%d cells)" % int(hit.sum())
    if live is not None:
        Tg = live["T_grid_map"]
        xy = transform_xy(Tg, P[:, :2])
        Q = np.c_[xy, P[:, 2] + math.atan2(Tg[1, 0], Tg[0, 0])]
        g = live["grid"]
        sw = T.sweep_footprint(Q, g, L_, W_, margin=-margin_m)
        now = T.sweep_footprint(Q[:1], g, L_, W_, margin=-margin_m)
        hit = sw & ~now & live["lethal"]
        if hit.any():
            return False, "live obstacle within the turn (%d cells)" % int(hit.sum())
    return True, ""


def explained_by_static(xy, static):
    """Bool per map-frame point (N, 2): inside the static map's obstacle mask ((GridSpec, mask) of
    static_obstacle_mask); points outside the mask's grid are not explained."""
    sg, smask = static
    i, j, ok = sg.index(np.asarray(xy, float))
    out = np.zeros(len(ok), bool)
    out[ok] = smask[j[ok], i[ok]]
    return out


def unexpected_obstacles(pose, live, static, p, near_m=3.0, behind_m=0.5):
    """Live lethal cells that the static map does not explain (people, parked things, moved furniture) near the robot:
    within near_m of its footprint, in front of a line behind_m behind the rear bumper (ahead and to the sides).
    static: (GridSpec, mask) in the map frame from static_obstacle_mask, or None (every live obstacle is unexpected).
    Returns (distance from the footprint to the nearest such cell or inf, number of such cells)."""
    grid, lethal, Tg = live["grid"], live["lethal"], live["T_grid_map"]
    jj, ii = np.nonzero(lethal)
    if len(jj) == 0:
        return float("inf"), 0
    X = grid.x0 + (ii + 0.5) * grid.res
    Y = grid.y0 + (jj + 0.5) * grid.res
    q = transform_xy(Tg, np.asarray(pose[:2], float)[None])[0]
    yaw = pose[2] + math.atan2(Tg[1, 0], Tg[0, 0])
    hl, hw = p["robot_length_m"] / 2, p["robot_width_m"] / 2
    c, s = math.cos(yaw), math.sin(yaw)
    u, v = c * (X - q[0]) + s * (Y - q[1]), -s * (X - q[0]) + c * (Y - q[1])
    d = np.hypot(np.maximum(np.abs(u) - hl, 0.0), np.maximum(np.abs(v) - hw, 0.0))
    sel = np.nonzero((d <= near_m) & (u >= -hl - behind_m))[0]
    if len(sel) and static is not None:
        P = transform_xy(np.linalg.inv(Tg), np.c_[X[sel], Y[sel]])       # live grid frame -> map
        sel = sel[~explained_by_static(P, static)]
    if len(sel) == 0:
        return float("inf"), 0
    return float(d[sel].min()), int(len(sel))


def corridor_mask(grid, xy, halfw):
    """Cells of grid within halfw[k] of any route point xy[k] (route points in the grid frame, spaced <= 0.5 m)."""
    out = np.zeros(grid.shape, bool)
    if len(xy) == 0:
        return out
    Xc, Yc = grid.centers()
    res = grid.res
    for k in range(len(xy)):
        r = halfw[k]
        i0 = int(max(math.floor((xy[k, 0] - r - grid.x0) / res), 0))
        i1 = int(min(math.ceil((xy[k, 0] + r - grid.x0) / res) + 1, grid.nx))
        j0 = int(max(math.floor((xy[k, 1] - r - grid.y0) / res), 0))
        j1 = int(min(math.ceil((xy[k, 1] + r - grid.y0) / res) + 1, grid.ny))
        if i1 <= i0 or j1 <= j0:
            continue
        sub = (Xc[j0:j1, i0:i1] - xy[k, 0]) ** 2 + (Yc[j0:j1, i0:i1] - xy[k, 1]) ** 2 <= r * r
        out[j0:j1, i0:i1] |= sub
    return out


def corridor_wall_grid(route, center, size_m, res, p, s0=0.0, cs=None):
    """Keep-out wall around the corridor (map frame) for a costmap_2d StaticLayer: (GridSpec, int8 data) with 100 in
    a band of corridor_band_m just outside the corridor of the route from arc length s0 - 10 m on, 0 elsewhere
    (never -1: a rolling StaticLayer with use_maximum would copy unknown cells). With the static c-space (cs,
    path_shape.CSpace) the corridor is the real free space: walkable ground within corridor_max_half_m of the path and
    connected to it, plus corridor_min_half_m around the path (path_shape.corridor_interior_grid); without it, discs
    of the per-pose half width (the edge's p10 width / 2 + corridor_margin_m)."""
    c = np.asarray(center, float)
    grid = GridSpec.covering(c - size_m / 2, c + size_m / 2, res)
    if cs is not None:
        from scipy import ndimage
        from nav_bringup import path_shape as PS
        inner = PS.corridor_interior_grid(cs, route, grid, np.eye(4), s0 - 10.0, route.length,
                                          p["corridor_min_half_m"], p["corridor_max_half_m"])
        data = np.zeros(grid.shape, np.int8)
        if inner.any():
            nb = int(math.ceil(p["corridor_band_m"] / res))
            data[ndimage.binary_dilation(inner, iterations=nb) & ~inner] = 100
        return grid, data
    m = (route.s >= s0 - 10.0)
    xy = np.c_[route.x[m], route.y[m]]
    hw = route.halfwidth(p)[m]
    near = (np.abs(xy[:, 0] - c[0]) <= size_m / 2 + 5) & (np.abs(xy[:, 1] - c[1]) <= size_m / 2 + 5)
    data = np.zeros(grid.shape, np.int8)
    if not near.any():
        return grid, data
    inner = corridor_mask(grid, xy[near], hw[near])
    outer = corridor_mask(grid, xy[near], hw[near] + p["corridor_band_m"])
    wall = outer & ~inner
    # the route's two ends stay open (start behind the robot / the goal)
    data[wall] = 100
    return grid, data


# ------------------------------------------------------------------------------------------------ detour
def astar(cost, start, goals, max_expand=400000):
    """8-connected A* on a cost grid (ny, nx) of per-cell traversal costs (inf = blocked; step cost = length x mean
    cell cost). start (j, i); goals: bool mask. Returns a list of (j, i) or None."""
    ny, nx = cost.shape
    if not np.isfinite(cost[start]):
        return None
    gj, gi = np.nonzero(goals)
    if len(gj) == 0:
        return None
    G = np.c_[gj, gi].astype(float)

    def h(j, i):
        return float(np.min(np.hypot(G[:, 0] - j, G[:, 1] - i)))
    dist = {start: 0.0}
    prev = {}
    pq = [(h(*start), 0.0, start)]
    nb = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]
    n = 0
    while pq:
        f, g, cur = heapq.heappop(pq)
        if g > dist.get(cur, np.inf):
            continue
        if goals[cur]:
            path = [cur]
            while cur in prev:
                cur = prev[cur]
                path.append(cur)
            return path[::-1]
        n += 1
        if n > max_expand:
            return None
        j, i = cur
        for dj, di in nb:
            q = (j + dj, i + di)
            if not (0 <= q[0] < ny and 0 <= q[1] < nx):
                continue
            c = cost[q]
            if not np.isfinite(c):
                continue
            ng = g + math.hypot(dj, di) * 0.5 * (c + cost[cur])
            if ng < dist.get(q, np.inf):
                dist[q] = ng
                prev[q] = cur
                heapq.heappush(pq, (ng + h(*q), ng, q))
    return None


def plan_detour(route, s_robot, robot_xy, s_block, grid, lethal, unknown, T_grid_map, p, cs=None, max_half=None,
                s_min=0.0, s_max=None):
    """Detour around a blockage inside the corridor, on a live grid (frame T_grid_map * map): from the robot to the
    first route pose at least detour_rejoin_m past the blocked part whose surroundings are free. The corridor is the
    static c-space corridor (cs: path_shape.CSpace, see corridor_wall_grid) or, without it, discs of the per-pose half
    width; max_half: never farther than this from the path (narrow passages: the detour stays inside the passage);
    s_min, s_max: the stretch of the route it may use (the current leg: a detour never skips a fold).
    Returns (polyline (K, 2) in the MAP frame, s_rejoin) or (None, reason)."""
    from scipy import ndimage
    res = grid.res
    s_end = min(s_block + p["block_check_m"] + 6.0, route.length if s_max is None else s_max)
    m = (route.s >= max(s_robot - 2.0, s_min)) & (route.s <= s_end)
    if m.sum() < 2:
        return None, "route too short"
    xy_map = np.c_[route.x[m], route.y[m]]
    xy = transform_xy(T_grid_map, xy_map)
    if cs is not None:
        from nav_bringup import path_shape as PS
        mh = p["corridor_max_half_m"] if max_half is None else max_half
        corr = PS.corridor_interior_grid(cs, route, grid, T_grid_map, s_robot - 2.0, s_end,
                                         min(p["corridor_min_half_m"], mh), mh)
    else:
        hw = route.halfwidth(p)[m]
        if max_half is not None:
            hw = np.minimum(hw, max_half)
        corr = corridor_mask(grid, xy, hw)
    if getattr(cs, "centre", None) is not None and corr.any():
        # on the navigation grid the robot's centre stays on its usable cells (or on the route itself), also where the
        # corridor is wider: beyond them may be the limit of the campus
        jj, ii = np.nonzero(corr & ~corridor_mask(grid, xy, np.full(len(xy), grid.res)))
        C = transform_xy(np.linalg.inv(T_grid_map), np.c_[grid.x0 + (ii + 0.5) * res, grid.y0 + (jj + 0.5) * res])
        off = ~cs.centre_at(C)
        corr[jj[off], ii[off]] = False
    infl = int(math.ceil(p["detour_inflate_m"] / res))
    blocked = ndimage.binary_dilation(lethal, iterations=infl) if lethal.any() else np.zeros(grid.shape, bool)
    cost = np.ones(grid.shape)
    cost[unknown] += p["detour_unknown_cost"]
    # stay away from obstacles: soft cost within 2x inflation
    if lethal.any():
        d = ndimage.distance_transform_edt(~lethal) * res
        cost += 2.0 * np.clip(1.0 - (d - p["detour_inflate_m"]) / 0.6, 0, 1)
    cost[blocked | ~corr] = np.inf
    rxy = transform_xy(T_grid_map, np.asarray(robot_xy, float)[None, :2])[0]
    si, sj, ok = grid.index(rxy[None])
    if not ok[0]:
        return None, "robot outside the grid"
    start = (int(sj[0]), int(si[0]))
    if not np.isfinite(cost[start]):
        # the robot itself is inside the inflation: start from the nearest free corridor cell within 1 m
        fin = np.isfinite(cost)
        dd, (jj, ii) = ndimage.distance_transform_edt(~fin, return_indices=True)
        if dd[start] * res > 1.0:
            return None, "robot enclosed"
        start = (int(jj[start]), int(ii[start]))
    # goal: route poses past the block + rejoin distance, free
    sg = route.s[m]
    goal_k = np.flatnonzero(sg >= s_block + p["detour_rejoin_m"])
    goals = np.zeros(grid.shape, bool)
    for k in goal_k:
        gi, gj, okg = grid.index(xy[k][None])
        if okg[0] and np.isfinite(cost[gj[0], gi[0]]):
            goals[gj[0], gi[0]] = True
            break
    if not goals.any():
        return None, "no free rejoin point within the corridor"
    path = astar(cost, start, goals)
    if path is None:
        return None, "no detour inside the corridor"
    P = np.array([[grid.x0 + (i + 0.5) * res, grid.y0 + (j + 0.5) * res] for j, i in path])
    Ti = np.linalg.inv(T_grid_map)
    Pm = transform_xy(Ti, P)
    # rejoin arc length
    gk = goal_k[0]
    s_rejoin = float(sg[gk])
    extra = float(np.sum(np.hypot(*np.diff(Pm, axis=0).T))) - (s_rejoin - s_robot)
    if extra > p["detour_max_extra_m"]:
        return None, "detour too long (+%.1f m)" % extra
    return smooth_polyline(Pm), s_rejoin


def smooth_polyline(P, iters=3):
    """Light smoothing of a cell path (ends fixed) and resampling every 0.25 m."""
    P = np.asarray(P, float).copy()
    for _ in range(iters):
        if len(P) > 2:
            P[1:-1] = 0.25 * P[:-2] + 0.5 * P[1:-1] + 0.25 * P[2:]
    s = arclen(P[:, 0], P[:, 1])
    if s[-1] < 1e-6:
        return P
    n = max(2, int(math.ceil(s[-1] / 0.25)) + 1)
    si = np.linspace(0, s[-1], n)
    return np.c_[np.interp(si, s, P[:, 0]), np.interp(si, s, P[:, 1])]


def path_with_yaw(P):
    """(K, 2) -> (K, 3) with the heading of each segment (last = previous)."""
    P = np.asarray(P, float)
    if len(P) < 2:
        return np.c_[P, np.zeros(len(P))]
    d = np.diff(P, axis=0)
    yaw = np.arctan2(d[:, 1], d[:, 0])
    return np.c_[P, np.r_[yaw, yaw[-1]]]


def splice(route, s_from, detour_xy, s_rejoin, s_max=None):
    """Path to send to the controller: the detour polyline then the route from s_rejoin to s_max (default the end; map
    frame)."""
    tail = route.poses(s_rejoin, s_max)
    D = path_with_yaw(detour_xy)
    return np.vstack([D, tail]) if len(tail) else D
