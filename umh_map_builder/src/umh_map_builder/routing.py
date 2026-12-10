"""Global route planner on the path graph (pure Python, no ROS): cheapest route between two points (map frame or
WGS84) along the graph's centrelines -> a nav_msgs/Path-like polyline in the map frame with a corridor width per
pose, plus the list of graph segments used. The future ROS wrapper (nav_bringup) only converts the result.

Edge cost = length x (1 + w_inferred [edge not driven yet] + w_slope * slope_p95 / 15 deg + w_narrow [p10 width <
narrow_m] + w_tight [p10 width < min_width_m] + w_conflict * conflict_frac + w_indoor *
indoor_frac). Inferred edges whose minimum width is < min_width_any_m (centreline across a filled obstacle) are never
used; driven_only=True uses driven edges only. Start / goal are snapped to the nearest edge (<= max_snap_m)."""
import heapq
import math

import numpy as np

ROUTE_DEFAULTS = {
    "max_snap_m": 15.0,
    "w_inferred": 1.0,       # an inferred (not yet driven) edge costs 2x its length
    "w_slope": 0.5,
    "w_narrow": 0.5,
    "narrow_m": 1.5,
    "w_conflict": 3.0,
    "w_indoor": 0.0,
    "min_width_m": 0.91,     # edges narrower than this (p10, robot width + 2 x 0.12 m) cost w_tight more: used only
    "w_tight": 4.0,          # when there is no reasonable way round (driven ones too: a pass the robot squeezed through)
    "min_width_any_m": 0.3,  # inferred edges with a narrower minimum cross an obstacle: never used
    "driven_only": False,
    "pose_step_m": 0.25,
    "main_component_only": True,
}


class RouteError(ValueError):
    """A route request the graph cannot serve. code 'snap': start and / or goal farther than max_snap_m from the usable
    graph (start_m, goal_m, max_m); 'disconnected': start and goal in different graph components. Callers that know
    which point is which (nav_bringup.route_core) re-raise it naming the point (point = index, name, dist_m)."""

    def __init__(self, message, code, start_m=None, goal_m=None, max_m=None, point=None, name=None, dist_m=None):
        ValueError.__init__(self, message)
        self.code, self.start_m, self.goal_m, self.max_m = code, start_m, goal_m, max_m
        self.point, self.name, self.dist_m = point, name, dist_m


def merged(params):
    p = dict(ROUTE_DEFAULTS)
    p.update(params or {})
    return p


def _arclen(P):
    d = np.hypot(np.diff(P[:, 0]), np.diff(P[:, 1]))
    return np.r_[0.0, np.cumsum(d)]


def cut(P, s0, s1):
    """Sub-polyline of P (K, >=2) between arc lengths s0 and s1 (reversed if s1 < s0)."""
    s = _arclen(P)
    a, b = min(s0, s1), max(s0, s1)
    inner = (s > a) & (s < b)
    pa = np.array([np.interp(a, s, P[:, k]) for k in range(P.shape[1])])
    pb = np.array([np.interp(b, s, P[:, k]) for k in range(P.shape[1])])
    Q = np.vstack([pa, P[inner], pb])
    return Q[::-1] if s1 < s0 else Q


class RoutePlanner(object):
    def __init__(self, graph, params=None):
        """graph: dict as loaded by pathgraph.load_yaml (nodes, edges with points (K, 3) in the map frame)."""
        self.p = merged(params)
        self.g = graph
        self.nodes = {n["id"]: n for n in graph["nodes"]}
        self.edges = {e["id"]: e for e in graph["edges"]}
        self.adj = {n: [] for n in self.nodes}
        self.factor = {}
        A, B, EI, S0 = [], [], [], []
        usable = [e for e in graph["edges"] if self.usable(e)]
        if self.p["main_component_only"] and usable:
            # snap and route only on the part of the network that holds most of the driven length (side branches
            # linked to it only across an obstacle would otherwise capture start / goal points)
            par = {n: n for n in self.nodes}

            def find(x):
                while par[x] != x:
                    par[x] = par[par[x]]
                    x = par[x]
                return x
            for e in usable:
                par[find(e["u"])] = find(e["v"])
            score = {}
            for e in usable:
                c = find(e["u"])
                score[c] = score.get(c, 0.0) + e["length_m"] * (10.0 if e.get("driven") else 1.0)
            main = max(score, key=score.get)
            usable = [e for e in usable if find(e["u"]) == main]
        for e in usable:
            f = self.edge_factor(e)
            self.factor[e["id"]] = f
            P = np.asarray(e["points"], float)
            e["_s"] = _arclen(P)
            e["_len"] = float(e["_s"][-1])
            c = e["_len"] * f
            self.adj[e["u"]].append((e["v"], e["id"], c))
            self.adj[e["v"]].append((e["u"], e["id"], c))
            A.append(P[:-1, :2])
            B.append(P[1:, :2])
            EI.append(np.full(len(P) - 1, e["id"]))
            S0.append(e["_s"][:-1])
        self.seg_a = np.concatenate(A) if A else np.zeros((0, 2))
        self.seg_b = np.concatenate(B) if B else np.zeros((0, 2))
        self.seg_e = np.concatenate(EI) if EI else np.zeros(0, int)
        self.seg_s0 = np.concatenate(S0) if S0 else np.zeros(0)

    def usable(self, e):
        p = self.p
        if p["driven_only"] and not e.get("driven"):
            return False
        wmin = e.get("width_min_m")
        if not e.get("driven") and wmin is not None and wmin < p["min_width_any_m"]:
            return False          # an inferred centreline across a (filled) obstacle
        return True

    def edge_factor(self, e):
        p = self.p
        f = 1.0
        if not e.get("driven"):
            f += p["w_inferred"]
        sl = e.get("slope_p95_deg")
        if sl is not None and math.isfinite(sl):
            f += p["w_slope"] * max(sl, 0.0) / 15.0
        w = e.get("width_p10_m")
        if w is not None and w < p["narrow_m"]:
            f += p["w_narrow"]
        if w is not None and w < p["min_width_m"]:
            # inferred: kept by the graph only as the link between two parts of the network; driven: the robot squeezed
            # through, e.g. 0.8-1.2 m of paving between a planter and parked cars (v0006 edges 258 / 438, nightly sim
            # 2026-12-09 seed 34206 stuck there)
            f += p["w_tight"]
        f += p["w_conflict"] * float(e.get("conflict_frac") or 0.0)
        f += p["w_indoor"] * float(e.get("indoor_frac") or 0.0)
        return f

    def snap(self, xy):
        """Nearest usable edge: (edge id, arc length s, distance, snapped xy)."""
        q = np.asarray(xy, float)[:2]
        d = self.seg_b - self.seg_a
        L2 = np.maximum(np.sum(d * d, 1), 1e-12)
        t = np.clip(np.sum((q - self.seg_a) * d, 1) / L2, 0, 1)
        proj = self.seg_a + t[:, None] * d
        dist = np.hypot(*(proj - q).T)
        k = int(np.argmin(dist))
        return int(self.seg_e[k]), float(self.seg_s0[k] + t[k] * math.sqrt(L2[k])), float(dist[k]), proj[k]

    def route(self, start, goal):
        """Cheapest route start -> goal (map xy). Returns a dict (see to_path) or raises ValueError."""
        if len(self.seg_e) == 0:
            raise ValueError("empty graph")
        es, ss, ds, ps = self.snap(start)
        eg, sg, dg, pg = self.snap(goal)
        if ds > self.p["max_snap_m"] or dg > self.p["max_snap_m"]:
            raise RouteError("start / goal %.1f / %.1f m from the graph (max %.1f)" % (ds, dg, self.p["max_snap_m"]),
                             "snap", ds, dg, self.p["max_snap_m"])
        legs = []
        best = None
        if es == eg:   # same edge: direct
            best = (abs(sg - ss) * self.factor[es], [(es, ss, sg)])
        # Dijkstra from the two ends of the start edge
        e0 = self.edges[es]
        f0 = self.factor[es]
        dist = {}
        prev = {}
        pq = []
        for n, c in ((e0["u"], ss * f0), (e0["v"], (e0["_len"] - ss) * f0)):
            if c < dist.get(n, float("inf")):
                dist[n] = c
                prev[n] = ("start", n)
                heapq.heappush(pq, (c, n))
        done = set()
        while pq:
            c, n = heapq.heappop(pq)
            if n in done:
                continue
            done.add(n)
            for m, eid, w in self.adj[n]:
                nc = c + w
                if nc < dist.get(m, float("inf")):
                    dist[m] = nc
                    prev[m] = (eid, n)
                    heapq.heappush(pq, (nc, m))
        e1 = self.edges[eg]
        f1 = self.factor[eg]
        for n, c in ((e1["u"], sg * f1), (e1["v"], (e1["_len"] - sg) * f1)):
            if n in dist and (best is None or dist[n] + c < best[0]):
                # rebuild
                seq = []
                cur = n
                while prev[cur][0] != "start":
                    eid, frm = prev[cur]
                    e = self.edges[eid]
                    seq.append((eid, 0.0, e["_len"]) if e["u"] == frm else (eid, e["_len"], 0.0))
                    cur = frm
                seq = seq[::-1]
                first = (es, ss, 0.0) if cur == e0["u"] else (es, ss, e0["_len"])
                last = (eg, 0.0, sg) if n == e1["u"] else (eg, e1["_len"], sg)
                legs = [first] + seq + [last]
                best = (dist[n] + c, legs)
        if best is None:
            raise RouteError("no route: start and goal are in different graph components", "disconnected")
        return self.to_path(best[1], best[0], np.asarray(start, float)[:2], ps, np.asarray(goal, float)[:2], pg)

    def to_path(self, legs, cost, start, ps, goal, pg):
        step = self.p["pose_step_m"]
        pts, widths, segs = [], [], []
        if np.hypot(*(ps - start)) > 0.05:
            pts.append(np.array([[start[0], start[1], np.nan], [ps[0], ps[1], np.nan]]))
            w0 = self.edges[legs[0][0]].get("width_p10_m") or 0.0
            widths.append(np.full(2, w0))
            segs.append({"kind": "approach", "edge": None, "length_m": round(float(np.hypot(*(ps - start))), 2)})
        for eid, a, b in legs:
            if abs(b - a) < 1e-6:
                continue
            e = self.edges[eid]
            Q = cut(np.asarray(e["points"], float), a, b)
            pts.append(Q)
            widths.append(np.full(len(Q), e.get("width_p10_m") or 0.0))
            segs.append({"kind": "edge", "edge": eid, "u": e["u"], "v": e["v"], "driven": bool(e.get("driven")),
                         "length_m": round(abs(b - a), 2), "width_min_m": e.get("width_min_m"),
                         "width_p10_m": e.get("width_p10_m"), "surface": e.get("surface"),
                         "sessions": e.get("sessions")})
        if np.hypot(*(pg - goal)) > 0.05:
            pts.append(np.array([[pg[0], pg[1], np.nan], [goal[0], goal[1], np.nan]]))
            widths.append(np.full(2, widths[-1][-1] if widths else 0.0))
            segs.append({"kind": "approach", "edge": None, "length_m": round(float(np.hypot(*(pg - goal))), 2)})
        P = np.vstack(pts)
        Wd = np.concatenate(widths)
        keep = np.r_[True, np.hypot(*np.diff(P[:, :2], axis=0).T) > 1e-6]
        P, Wd = P[keep], Wd[keep]
        # resample at step
        s = _arclen(P)
        n = max(2, int(np.ceil(s[-1] / step)) + 1)
        si = np.linspace(0, s[-1], n)
        X = np.interp(si, s, P[:, 0])
        Y = np.interp(si, s, P[:, 1])
        zok = np.isfinite(P[:, 2])
        Z = np.interp(si, s[zok], P[zok, 2]) if zok.any() else np.zeros(n)
        Wr = Wd[np.clip(np.searchsorted(s, si, side="right") - 1, 0, len(Wd) - 1)]
        k = 4                         # heading from a +-1 m window (the centrelines follow 0.2 m cells)
        Xp = np.r_[np.full(k, X[0]), X, np.full(k, X[-1])]
        Yp = np.r_[np.full(k, Y[0]), Y, np.full(k, Y[-1])]
        yaw = np.arctan2(Yp[2 * k:] - Yp[:-2 * k], Xp[2 * k:] - Xp[:-2 * k])
        drv = sum(sg["length_m"] for sg in segs if sg.get("driven"))
        inf = sum(sg["length_m"] for sg in segs if sg["kind"] == "edge" and not sg.get("driven"))
        return {"frame_id": "map", "x": X, "y": Y, "z": Z, "yaw": yaw, "corridor_width_m": Wr,
                "length_m": float(s[-1]), "cost": float(cost), "driven_length_m": round(drv, 2),
                "inferred_length_m": round(inf, 2), "segments": segs}


def path_to_dict(r):
    """nav_msgs/Path-like dict (JSON / YAML friendly)."""
    poses = []
    for x, y, z, a in zip(r["x"], r["y"], r["z"], r["yaw"]):
        poses.append({"position": {"x": round(float(x), 3), "y": round(float(y), 3), "z": round(float(z), 3)},
                      "orientation": {"x": 0.0, "y": 0.0, "z": round(math.sin(a / 2), 6), "w": round(math.cos(a / 2), 6)}})
    return {"header": {"frame_id": r["frame_id"]}, "poses": poses,
            "corridor_width_m": [round(float(w), 2) for w in r["corridor_width_m"]],
            "length_m": round(r["length_m"], 2), "cost": round(r["cost"], 2),
            "driven_length_m": r["driven_length_m"], "inferred_length_m": r["inferred_length_m"],
            "segments": r["segments"]}


def path_to_geojson(r, enu, props=None):
    lat, lon, _ = enu.to_geodetic(np.c_[r["x"], r["y"], r["z"]])
    return {"type": "FeatureCollection", "features": [{
        "type": "Feature", "geometry": {"type": "LineString",
                                        "coordinates": [[round(float(a), 8), round(float(b), 8)] for a, b in zip(lon, lat)]},
        "properties": dict({"kind": "route", "length_m": round(r["length_m"], 2), "cost": round(r["cost"], 2),
                            "driven_length_m": r["driven_length_m"], "inferred_length_m": r["inferred_length_m"]},
                           **(props or {}))}]}
