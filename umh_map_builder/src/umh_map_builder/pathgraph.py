"""Path graph: centrelines of the walkable paved network as a graph (nodes at junctions / ends, edges with length,
width, clearance, slope, surface, sessions that drove them, driven / inferred), exported as GeoJSON (WGS84 lon/lat,
for an OSM / Leaflet frontend) and YAML (map frame, for ROS).

Method (ROS-free, works on any grid):
1. walkable = known, non-lethal ground with a paved surface (grown from the driven cells), plus the cells the robot
   actually drove over (trusted even where the classifier disagrees; such edges carry `conflict_frac` > 0);
   morphological closing, small holes (posts, bollards, tree pits) filled so they do not split a centreline,
   components that do not touch a driven cell or are smaller than min_component_m2 dropped;
2. Zhang-Suen thinning -> one-cell skeleton; nodes = skeleton cells with crossing number != 2 (ends, junctions;
   adjacent junction cells merged), edges = cell chains between nodes;
3. spurs shorter than spur_min_m pruned (unless their end was driven), degree-2 nodes merged, inferred edges
   narrower than min_width_m dropped, components without a driven edge dropped;
4. centrelines led around the lethal cells inside filled holes (a bin, a tree pit), on the driven side if there is one;
5. attributes per edge from the layers under its cells; a session drove an edge if its trajectory passes within
   max(cover_min_m, half-width) of >= driven_fraction of the edge's cells, or if the edge is part of a short link
   between driven edges that the trajectory crossed off its centreline (bridge_crossed)."""
import json
import math

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree

from . import traversability as T

GRAPH_DEFAULTS = {
    "robot_width_m": 0.67,
    "walkable": "paved",          # "paved": paved surface or driven; "traversable": any non-lethal known ground
    "trust_driven": True,         # driven cells are walkable even where classified lethal (edges flagged)
    "close_cells": 1,
    "hole_fill_m2": 2.0,          # walkable mask: holes up to this are filled (posts, bollards)
    "center_margin_m": 0.05,      # configuration space: robot half width + this from non-walkable cells
    "center_hole_fill_m2": 8.0,   # configuration-space holes (inflated trees, planters) up to this are filled...
    "center_hole_keep_cells": 10, # ...unless a driven centre line passes within this many cells
    "detour_enable": True,        # centrelines go around the lethal cells of filled holes (needs L["cls"])
    "detour_clear_m": 1.0,        # distance to non-walkable / lethal cells that a detour looks for
    "detour_pad_m": 4.0, "detour_extra_m": 4.0,   # search window around the blocked stretch, max extra length
    "min_component_m2": 20.0,
    "spur_min_m": 8.0,
    "min_width_m": 0.91,          # robot width + 2 x 0.12 m
    "cover_min_m": 1.2,
    "driven_fraction": 0.6,
    "bridge_max_m": 20.0,         # not-driven links up to this long between driven edges are driven if a session's
    "bridge_offset_m": 6.0,       # track crossed from one to the other within this of the link (same open area); the
                                  # medial axis of a 10 m wide plaza runs a 12-15 m link through its middle, 2-4 m off
                                  # the track along its side (v0007 at (175, 103))
    "split_min_m": 3.0,           # partly driven edges are split at coverage transitions (runs >= this)
    "indoor_overhang_m": 4.5,     # an overhang lower than this above the ground: roof / arcade (not canopy-high)
    "force_track": "all",         # driven centre lines forced into the c-space: "all" (every driven cell) or
                                  # "narrow": only where lethal structure is within force_narrow_m of the track
                                  # (doors, gaps between columns); elsewhere the c-space centreline is used
    "force_narrow_m": 0.6,
    "smooth_cells": 3,            # moving-average half window of the exported centrelines (cells)
    "simplify_m": 0.1,
}


def merged(params):
    p = dict(GRAPH_DEFAULTS)
    p.update(params or {})
    return p


# ------------------------------------------------------------------------------------------------ skeleton
_OFFS = [(-1, 0), (-1, 1), (0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1)]   # P2..P9 (row, col)


def _zs_luts():
    lut = np.zeros((2, 256), bool)
    for code in range(256):
        b = [(code >> k) & 1 for k in range(8)]
        B = sum(b)
        A = sum(1 for k in range(8) if b[k] == 0 and b[(k + 1) % 8] == 1)
        p2, p3, p4, p5, p6, p7, p8, p9 = b
        if 2 <= B <= 6 and A == 1:
            lut[0, code] = (p2 * p4 * p6 == 0) and (p4 * p6 * p8 == 0)
            lut[1, code] = (p2 * p4 * p8 == 0) and (p2 * p6 * p8 == 0)
    return lut


_LUT = _zs_luts()


def _codes(img, ys, xs):
    c = np.zeros(len(ys), np.int64)
    for k, (dy, dx) in enumerate(_OFFS):
        c |= img[ys + dy, xs + dx].astype(np.int64) << k
    return c


def thin(mask):
    """Zhang-Suen thinning of a boolean image (only the border pixels are evaluated in each sub-iteration)."""
    img = np.pad(np.asarray(mask, bool), 1)
    st = np.ones((3, 3), bool)
    while True:
        changed = False
        for step in (0, 1):
            border = img & ~ndimage.binary_erosion(img, st, border_value=0)
            ys, xs = np.nonzero(border)
            if len(ys) == 0:
                continue
            rem = _LUT[step][_codes(img, ys, xs)]
            if rem.any():
                img[ys[rem], xs[rem]] = False
                changed = True
        if not changed:
            break
    return img[1:-1, 1:-1]


def crossing_number(sk):
    img = np.pad(sk, 1)
    ys, xs = np.nonzero(img)
    code = _codes(img, ys, xs)
    b = (code[:, None] >> np.arange(8)) & 1
    cn = np.sum((b == 0) & (np.roll(b, -1, axis=1) == 1), axis=1)
    nb = b.sum(1)
    out_cn = np.zeros(sk.shape, np.int8)
    out_nb = np.zeros(sk.shape, np.int8)
    out_cn[ys - 1, xs - 1] = cn
    out_nb[ys - 1, xs - 1] = nb
    return out_cn, out_nb


def _bfs_path(pixset, sources, targets):
    """Shortest 8-connected pixel path inside pixset from any of sources to any of targets (lists of (r, c))."""
    from collections import deque
    prev = {}
    dq = deque()
    for q in sources:
        if q in pixset and q not in prev:
            prev[q] = None
            dq.append(q)
    tset = set(targets)
    while dq:
        q = dq.popleft()
        if q in tset:
            out = [q]
            while prev[out[-1]] is not None:
                out.append(prev[out[-1]])
            return out[::-1]
        r, c = q
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                n = (r + dy, c + dx)
                if n != q and n in pixset and n not in prev:
                    prev[n] = q
                    dq.append(n)
    return None


def skeleton_graph(sk):
    """Graph of a one-cell skeleton: node zones = cells with crossing number >= 3 (junctions), one neighbour (ends)
    or >= 4 neighbours, grown by one cell (thin skeletons keep 2-cell staircases next to junctions); edges = the
    8-connected components of the remaining cells, each joining the node zones it touches, with its ordered cell
    path (shortest path inside the component). Returns (nodes: list of (K, 2) row/col arrays, edges: list of
    (u, v, (K, 2) path incl. one cell of each node))."""
    st = np.ones((3, 3), bool)
    cn, nb = crossing_number(sk)
    nodepx = sk & ((cn >= 3) | (nb == 1) | (nb >= 4))
    zone = ndimage.binary_dilation(nodepx, st) & sk
    nlab, nn = ndimage.label(zone, st)
    nodes = [np.argwhere(nlab == k + 1) for k in range(nn)]
    epx = sk & ~zone
    elab, ne = ndimage.label(epx, st)
    edges = []
    objs = ndimage.find_objects(elab)
    H, W = sk.shape
    for k, sl in enumerate(objs):
        r0, r1 = max(sl[0].start - 1, 0), min(sl[0].stop + 1, H)
        c0, c1 = max(sl[1].start - 1, 0), min(sl[1].stop + 1, W)
        m = elab[r0:r1, c0:c1] == k + 1
        ring = ndimage.binary_dilation(m, st) & ~m
        touch = nlab[r0:r1, c0:c1][ring]
        ids = sorted(set(int(t) for t in touch if t > 0))
        pix = [tuple(q) for q in (np.argwhere(m) + [r0, c0])]
        pixset = set(pix)
        if len(ids) < 2:
            if len(ids) == 0 and len(pix) > 2:      # isolated ring without junction: give it a node
                nodes.append(np.array([pix[0]]))
                u = len(nodes) - 1
                rest = set(pix[1:])
                path = _bfs_path(rest, [q for q in pix[1:] if max(abs(q[0] - pix[0][0]), abs(q[1] - pix[0][1])) == 1][:1],
                                 [q for q in pix[1:] if max(abs(q[0] - pix[0][0]), abs(q[1] - pix[0][1])) == 1][1:])
                if path:
                    edges.append((u, u, np.array([pix[0]] + path + [pix[0]])))
            continue
        if len(ids) > 2:                             # touches more zones (rare): join the two largest
            ids = sorted(ids, key=lambda i: -len(nodes[i - 1]))[:2]
        u, v = ids[0] - 1, ids[1] - 1
        nu = set(map(tuple, nodes[u]))
        nv = set(map(tuple, nodes[v]))

        def attach(nset):
            out = []
            for q in pix:
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        if (q[0] + dy, q[1] + dx) in nset:
                            out.append(q)
                            break
                    else:
                        continue
                    break
            return out
        src, dst = attach(nu), attach(nv)
        path = _bfs_path(pixset, src, dst)
        if not path:
            continue

        def nearest_node_cell(q, nset):
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if (q[0] + dy, q[1] + dx) in nset:
                        return (q[0] + dy, q[1] + dx)
            return q
        full = [nearest_node_cell(path[0], nu)] + path + [nearest_node_cell(path[-1], nv)]
        edges.append((u, v, np.array(full)))
    # node zones that touch each other directly cannot exist (they would be one zone); zones adjacent through no
    # edge cells are joined by the dilation above
    return nodes, edges


# ------------------------------------------------------------------------------------------------ graph ops
class Graph(object):
    def __init__(self, nodes, edges):
        self.nodes = {i: {"pix": p} for i, p in enumerate(nodes)}
        self.edges = {}
        for k, (u, v, path) in enumerate(edges):
            self.edges[k] = {"u": u, "v": v, "pix": path}
        self._next = len(edges)

    def degree(self):
        d = {n: 0 for n in self.nodes}
        for e in self.edges.values():
            d[e["u"]] += 1
            d[e["v"]] += 1
        return d

    def remove_edge(self, k):
        self.edges.pop(k, None)

    def drop_isolated(self):
        d = self.degree()
        for n in [n for n, k in d.items() if k == 0]:
            self.nodes.pop(n)

    def merge_degree2(self):
        changed = True
        while changed:
            changed = False
            d = self.degree()
            for n, k in d.items():
                if k != 2:
                    continue
                inc = [ek for ek, e in self.edges.items() if e["u"] == n or e["v"] == n]
                if len(inc) != 2 or inc[0] == inc[1]:
                    continue
                a, b = self.edges[inc[0]], self.edges[inc[1]]
                if a["u"] == a["v"] or b["u"] == b["v"]:
                    continue
                pa = a["pix"] if a["v"] == n else a["pix"][::-1]
                pb = b["pix"] if b["u"] == n else b["pix"][::-1]
                ua = a["u"] if a["v"] == n else a["v"]
                vb = b["v"] if b["u"] == n else b["u"]
                if ua == vb and ua == n:
                    continue
                self.edges.pop(inc[0])
                self.edges.pop(inc[1])
                self.edges[self._next] = {"u": ua, "v": vb, "pix": np.concatenate([pa, pb[1:]])}
                self._next += 1
                self.nodes.pop(n)
                changed = True
                break

    def components(self):
        parent = {n: n for n in self.nodes}

        def find(x):
            while parent[x] != x:
                parent[x] = parent[parent[x]]
                x = parent[x]
            return x
        for e in self.edges.values():
            parent[find(e["u"])] = find(e["v"])
        return {n: find(n) for n in self.nodes}


def _connected(g, a, b):
    adj = {}
    for e in g.edges.values():
        adj.setdefault(e["u"], []).append(e["v"])
        adj.setdefault(e["v"], []).append(e["u"])
    seen, stack = {a}, [a]
    while stack:
        n = stack.pop()
        if n == b:
            return True
        for m in adj.get(n, []):
            if m not in seen:
                seen.add(m)
                stack.append(m)
    return False


def _path_len(pix, res):
    d = np.diff(pix.astype(float), axis=0)
    return float(np.hypot(d[:, 0], d[:, 1]).sum() * res)


def douglas_peucker(P, eps):
    if len(P) <= 2:
        return np.arange(len(P))
    keep = np.zeros(len(P), bool)
    keep[0] = keep[-1] = True
    stack = [(0, len(P) - 1)]
    while stack:
        a, b = stack.pop()
        if b <= a + 1:
            continue
        ab = P[b] - P[a]
        L = np.hypot(ab[0], ab[1])
        seg = P[a + 1:b] - P[a]
        if L < 1e-9:
            d = np.hypot(seg[:, 0], seg[:, 1])
        else:
            d = np.abs(ab[0] * seg[:, 1] - ab[1] * seg[:, 0]) / L
        k = int(np.argmax(d))
        if d[k] > eps:
            m = a + 1 + k
            keep[m] = True
            stack += [(a, m), (m, b)]
    return np.flatnonzero(keep)


# ------------------------------------------------------------------------------------------------ build
def walkable_mask(grid, L, driven_any, p):
    cls, surf = L["cls"], L["surface"]
    known = cls != T.UNKNOWN
    ok = known & (cls != T.LETHAL)
    if p["walkable"] == "paved":
        ok &= (surf == T.SURF_PAVED) | (driven_any & known)
    if p["trust_driven"]:
        ok |= driven_any
    if p["close_cells"] > 0:
        ok = ndimage.binary_closing(ok, np.ones((3, 3), bool), iterations=int(p["close_cells"])) | ok
    # fill small holes (posts, tree pits) so they do not split the centreline
    holes = ndimage.binary_fill_holes(ok) & ~ok
    lab, n = ndimage.label(holes)
    if n:
        sizes = np.bincount(lab.ravel())
        small = sizes * grid.res ** 2 <= p["hole_fill_m2"]
        small[0] = False
        ok |= small[lab]
    lab, n = ndimage.label(ok, np.ones((3, 3), bool))
    if n:
        sizes = np.bincount(lab.ravel()) * grid.res ** 2
        touch = np.zeros(n + 1, bool)
        touch[np.unique(lab[driven_any & ok])] = True
        keep = touch & (sizes >= p["min_component_m2"])
        keep[0] = False
        ok = keep[lab]
    return ok


def build_graph(grid, L, driven_masks, session_poses, params=None, log=print):
    """grid + layer mosaic L (cls, surface, reasons, ground_z, slope_deg, clearance_m, overhang_h), driven_masks
    {session: bool (ny, nx)}, session_poses {session: (N, >=3) densified x, y, yaw}. Returns a dict graph."""
    p = merged(params)
    res = grid.res
    driven_any = np.any(np.stack(list(driven_masks.values())), 0) if driven_masks else np.zeros(grid.shape, bool)
    W = walkable_mask(grid, L, driven_any, p)
    D = ndimage.distance_transform_edt(W) * res               # distance to the nearest non-walkable cell
    # centrelines of the robot's configuration space: cells where the robot centre keeps half its width + margin
    # from anything non-walkable, plus the driven centre lines (doors the robot passed with a few cm to spare)
    track = np.zeros(grid.shape, bool)
    for P in session_poses.values():
        i, j, inside = grid.index(P[:, :2])
        track[j[inside], i[inside]] = True
    track = ndimage.binary_dilation(track, iterations=1) & W
    if p.get("force_track", "all") == "narrow" and "clearance_m" in L:
        forced = track & (L["clearance_m"] < p["force_narrow_m"])
        forced = ndimage.binary_dilation(forced, iterations=2) & track   # keep the forced stretches continuous
    else:
        forced = track
    Wc = (D >= p["robot_width_m"] / 2.0 + p["center_margin_m"]) | forced
    holes = ndimage.binary_fill_holes(Wc) & ~Wc
    lab, n = ndimage.label(holes)
    if n:
        small = np.bincount(lab.ravel()) * res * res <= p["center_hole_fill_m2"]
        # holes the robot drove around closely stay holes (the centreline must not cross the obstacle it avoided)
        near = np.unique(lab[ndimage.binary_dilation(track, iterations=int(p["center_hole_keep_cells"])) & holes])
        small[near] = False
        small[0] = False
        Wc |= small[lab]
    lab, n = ndimage.label(Wc, np.ones((3, 3), bool))
    if n:
        keep = np.zeros(n + 1, bool)
        keep[np.unique(lab[track])] = True
        keep[0] = False
        Wc = keep[lab]
    sk = thin(Wc)
    nodes, edges = skeleton_graph(sk)
    g = Graph(nodes, edges)
    log("  path graph: walkable %.0f m2, skeleton %d cells, raw graph %d nodes / %d edges" % (
        W.sum() * res * res, sk.sum(), len(g.nodes), len(g.edges)))
    # per-session distance to the trajectory
    dist_s = {}
    for nm, P in session_poses.items():
        m = np.zeros(grid.shape, bool)
        i, j, inside = grid.index(P[:, :2])
        m[j[inside], i[inside]] = True
        dist_s[nm] = ndimage.distance_transform_edt(~m) * res if m.any() else np.full(grid.shape, np.inf)
    drv_near = ndimage.binary_dilation(driven_any, iterations=3)

    def prune(min_len):
        changed = True
        while changed:
            changed = False
            d = g.degree()
            for k, e in list(g.edges.items()):
                if e["u"] == e["v"]:
                    if _path_len(e["pix"], res) < 2 * min_len:
                        g.remove_edge(k)
                        changed = True
                    continue
                for end, other in ((e["u"], e["v"]), (e["v"], e["u"])):
                    if d.get(end) == 1 and d.get(other, 0) >= 2:
                        tip = g.nodes[end]["pix"][0]
                        if _path_len(e["pix"], res) < min_len and not drv_near[tip[0], tip[1]]:
                            g.remove_edge(k)
                            changed = True
                            break
            g.drop_isolated()
            g.merge_degree2()

    prune(p["spur_min_m"])
    # attributes
    attrs_all(g, grid, L, D, dist_s, driven_any, p)
    # drop narrow inferred edges (unless the edge is the only link between two parts of the network), then prune
    # again and recompute
    for k, e in sorted(g.edges.items(), key=lambda kv: kv[1]["width_p10_m"]):
        if not e["driven"] and e["width_p10_m"] < p["min_width_m"]:
            g.remove_edge(k)
            if e["u"] != e["v"] and not _connected(g, e["u"], e["v"]):
                g.edges[k] = e
    g.drop_isolated()
    g.merge_degree2()
    prune(p["spur_min_m"])
    attrs_all(g, grid, L, D, dist_s, driven_any, p)
    # split edges that are only partly driven at the coverage transitions (the driven part is the trusted backbone,
    # the rest an inferred extension)
    if split_by_coverage(g, D, dist_s, p, res):
        attrs_all(g, grid, L, D, dist_s, driven_any, p)
    if p["detour_enable"]:
        n, left = detour_objects(g, W, D, L["cls"], driven_any, track, p, res)
        log("  path graph: %d edges led around lethal cells in filled holes, %d without room somewhere" % (n, left))
        attrs_all(g, grid, L, D, dist_s, driven_any, p)
    obstacles = (L["cls"] == T.LETHAL) & ((L["reasons"] & T.R_GEOMETRIC) > 0) & ~driven_any
    n = bridge_crossed(g, grid, W, D, obstacles, session_poses, p)
    log("  path graph: %d edges of short links the robot drove across off their centreline marked driven" % n)
    # keep the components that contain a driven edge
    comp = g.components()
    good = {comp[e["u"]] for e in g.edges.values() if e["driven"]}
    for k, e in list(g.edges.items()):
        if comp[e["u"]] not in good:
            g.remove_edge(k)
    g.drop_isolated()
    return finalize(g, grid, L, p)


def _cheapest(cost, a, b):
    """Cheapest 8-connected pixel path (N, 2) from a to b over the finite cells of cost (per cell length), or None."""
    ids = np.full(cost.shape, -1)
    ok = np.isfinite(cost)
    ids[ok] = np.arange(ok.sum())
    if ids[tuple(a)] < 0 or ids[tuple(b)] < 0:
        return None
    rows, cols, vals = [], [], []
    ny, nx = cost.shape
    for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
        A = np.s_[0:ny - dy, max(0, -dx):nx - max(0, dx)]
        B = np.s_[dy:ny, max(0, dx):nx - max(0, -dx)]
        m = ok[A] & ok[B]
        rows.append(ids[A][m])
        cols.append(ids[B][m])
        vals.append(math.hypot(dy, dx) * 0.5 * (cost[A][m] + cost[B][m]))
    n = int(ok.sum())
    M = coo_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), (n, n)).tocsr()
    _, prev = dijkstra(M, directed=False, indices=ids[tuple(a)], return_predecessors=True)
    out = [ids[tuple(b)]]
    while out[-1] != ids[tuple(a)]:
        if prev[out[-1]] < 0:
            return None
        out.append(prev[out[-1]])
    return np.argwhere(ok)[out[::-1]]


def _filled(pix):
    """Pixel chain with the cells of the straight line where it jumps (the pixels of a merged node are not in it), and the
    mask of the given pixels."""
    n = np.maximum(np.abs(np.diff(pix, axis=0)).max(1), 1)
    given = np.zeros(n.sum() + 1, bool)
    given[np.r_[0, np.cumsum(n)]] = True
    return np.concatenate([np.round(np.linspace(a, b, k, endpoint=False)).astype(int) for a, b, k in zip(pix[:-1], pix[1:], n)]
                          + [pix[-1:]]), given


def detour_objects(g, W, D, cls, driven_any, track, p, res):
    """Filling small holes keeps a bin or a tree from splitting a centreline, but leaves the centreline on top of it. The
    stretches where the robot does not fit (half width + margin to non-walkable cells and to the lethal cells of filled
    holes; the driven tracks always fit), also where the pixel chain jumps (junctions, merged nodes), are replaced by the
    cheapest way around (clearance up to detour_clear_m, driven cells preferred, at most detour_extra_m longer). A
    junction there moves to a free cell within detour_pad_m / 2 from which its driven edges can follow: the nearest driven
    one, the nearest one or the first one on those edges, with detour_clear_m around it if possible. The graph keeps its
    nodes and edges, and the edges the sessions that drove them. Returns (edges changed, edges that keep a stretch over an
    obstacle: no room around)."""
    Dt = ndimage.distance_transform_edt(W & ~((cls == T.LETHAL) & ~driven_any)) * res
    free = W & ((Dt >= p["robot_width_m"] / 2.0 + p["center_margin_m"]) | track)
    blocked = g.blocked = ~free
    # a detour needs the real gap (2 x distance - one cell) of the robot + margins; elsewhere only the cells in use
    line = np.zeros(W.shape, bool)
    for e in g.edges.values():
        line[e["pix"][:, 0], e["pix"][:, 1]] = True
    centre = {n: np.round(nd["pix"].mean(0)).astype(int) for n, nd in g.nodes.items()}
    for c in centre.values():
        line[c[0], c[1]] = True
    room = free & (track | line | (Dt >= (p["robot_width_m"] + res) / 2.0 + p["center_margin_m"]))
    cost = np.where(room, 1.0 + 3.0 * np.clip(1.0 - Dt / p["detour_clear_m"], 0.0, 1.0), np.inf)
    cost[driven_any & room] *= 0.6
    pad = int(round(p["detour_pad_m"] / res))
    lead = int(round(1.0 / res))

    def way_around(a, z, pix):
        old = np.r_[[a], pix, [z]]
        lo, hi = np.maximum(old.min(0) - pad, 0), np.minimum(old.max(0) + pad + 1, W.shape)
        w = _cheapest(cost[lo[0]:hi[0], lo[1]:hi[1]], a - lo, z - lo)
        return None if w is None or _path_len(w, res) > _path_len(old, res) + p["detour_extra_m"] else w + lo

    def led_around(e, moved):
        """(new pixels, replaced mask, ends without room, stretches without room) of an edge, or None: nothing blocked."""
        pix, own = _filled(np.r_[[centre[e["u"]]], e["pix"], [centre[e["v"]]]])
        own[0] = own[-1] = False
        n = len(pix)
        b = blocked[pix[:, 0], pix[:, 1]].copy()
        b[0] |= e["u"] in moved
        b[-1] |= e["v"] in moved
        if not b.any():
            return None
        lab, m = ndimage.label(ndimage.binary_dilation(b, iterations=lead))
        out, new, use, at, ends, fails = [], [], [], 0, set(), 0
        for k in range(1, m + 1):
            q = np.flatnonzero(lab == k)
            i0, i1 = max(q[0], at), q[-1]
            if i1 < i0:
                continue
            # a stretch at an end goes to the node itself: the last pixel can lie on the object next to it
            a = moved.get(e["u"], centre[e["u"]]) if i0 == 0 else pix[i0]
            z = moved.get(e["v"], centre[e["v"]]) if i1 == n - 1 else pix[i1]
            w = way_around(a, z, pix[i0:i1 + 1])
            found = w is not None
            if not found:
                fails += 1
                ends |= ({e["u"]} if i0 == 0 else set()) | ({e["v"]} if i1 == n - 1 else set())
                w = pix[i0:i1 + 1]
            out += [pix[at:i0], w]
            new += [np.zeros(i0 - at, bool), np.full(len(w), found)]
            use += [own[at:i0], np.ones(len(w), bool) if found else own[i0:i1 + 1]]
            at = i1 + 1
        use = np.concatenate(use + [own[at:]])
        out, new = np.concatenate(out + [pix[at:]])[use], np.concatenate(new + [np.zeros(n - at, bool)])[use]
        keep = np.r_[True, np.any(np.diff(out, axis=0) != 0, axis=1)]
        return out[keep], new[keep], ends, fails

    # junctions without room: the free cells they can move to, the first one last
    options = {n: [] for n, c in centre.items() if not free[c[0], c[1]]}
    ends = {n: [e["pix"] if e["u"] == n else e["pix"][::-1] for e in g.edges.values() if e["driven"] and n in (e["u"], e["v"])]
            for n in options}
    for q in (room, room & (Dt >= p["detour_clear_m"])):
        near = [ndimage.distance_transform_edt(~m, return_distances=False, return_indices=True) for m in (q & driven_any, q)]
        for n, t in options.items():
            c = centre[n]
            on = np.concatenate([x[q[x[:, 0], x[:, 1]]][:1] for x in ends[n]] + [np.zeros((0, 2), int)])
            z = np.r_[[m[:, c[0], c[1]] for m in near], on[np.argsort(np.hypot(*(on - c).T))]]
            t += list(z[np.hypot(*(z - c).T) * res <= p["detour_pad_m"] / 2.0][::-1])
    moved = {n: t.pop() for n, t in options.items() if t}
    while True:         # a junction moves only where all its driven edges can follow it
        res_e = {k: led_around(e, moved) for k, e in g.edges.items()}
        stay = set()
        for k, r in res_e.items():
            if r is not None and len(r[0]) < 2:
                stay |= {g.edges[k]["u"], g.edges[k]["v"]}
            elif r is not None and g.edges[k]["driven"]:
                stay |= r[2]
        stay &= set(moved)
        if not stay:
            break
        for n in stay:
            if options[n]:
                moved[n] = options[n].pop()
            else:
                del moved[n]
    changed = left = 0
    for k, r in res_e.items():
        if r is None:
            continue
        pix, new, _, fails = r
        left += fails > 0
        if new.any() and len(pix) >= 2:
            e = g.edges[k]
            e["cover_pix"] = e["pix"]
            e["pix"] = pix
            e["half"] = np.where(new, Dt[pix[:, 0], pix[:, 1]], D[pix[:, 0], pix[:, 1]])
            changed += 1
    for n, t in moved.items():
        g.nodes[n]["pix"] = t[None]
    return changed, left


def split_by_coverage(g, D, dist_s, p, res):
    """Cut edges into driven / not-driven runs (runs shorter than split_min_m are absorbed). Returns True if any."""
    changed = False
    for k, e in list(g.edges.items()):
        pix = e["pix"]
        r, c = pix[:, 0], pix[:, 1]
        half = D[r, c]
        cov = np.zeros(len(pix), bool)
        for ds in dist_s.values():
            cov |= ds[r, c] <= np.maximum(p["cover_min_m"], half)
        s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(pix.astype(float), axis=0).T))] * res
        # runs
        b = np.flatnonzero(np.diff(cov.astype(np.int8))) + 1
        starts = np.r_[0, b]
        ends = np.r_[b, len(pix)]
        if len(starts) < 2:
            continue
        lens = s[np.minimum(ends, len(pix) - 1)] - s[starts]
        val = cov[starts].copy()
        # absorb short runs into their neighbours (iteratively, shortest first)
        while len(val) > 1:
            i = int(np.argmin(lens))
            if lens[i] >= p["split_min_m"]:
                break
            val[i] = val[i - 1] if i > 0 else val[i + 1]
            keep = np.r_[True, val[1:] != val[:-1]]
            idx = np.cumsum(keep) - 1
            starts = starts[keep]
            ends = np.r_[starts[1:], len(pix)]
            lens = s[np.minimum(ends, len(pix) - 1)] - s[starts]
            val = val[keep]
            del idx
        if len(val) < 2:
            continue
        g.edges.pop(k)
        prev = e["u"]
        for q in range(len(val)):
            a = starts[q]
            bnd = ends[q] if q == len(val) - 1 else ends[q] + 1
            seg = pix[a:bnd]                     # a = previous split pixel (or 0)
            if q < len(val) - 1:
                nid = max(g.nodes) + 1
                g.nodes[nid] = {"pix": pix[ends[q]:ends[q] + 1], "split": True}
                v = nid
            else:
                v = e["v"]
            g.edges[g._next] = {"u": prev, "v": v, "pix": seg}
            g._next += 1
            prev = v
        changed = True
    return changed


def bridge_crossed(g, grid, W, D, obstacles, session_poses, p):
    """In a wide area the centreline of the free space can run metres from the robot's track, so a short link between
    two driven edges stays below driven_fraction although the robot drove across it, and cuts the driven network. A
    chain of not-driven edges at least min_width_m wide (p10; through nodes without a driven edge), none of them with
    `obstacles` (bool grid) under the robot body along its centreline (no room around them: see detour_objects), of at
    most bridge_max_m between two nodes with a driven edge becomes driven if a stretch of one session's track (consecutive
    poses) stays within bridge_offset_m of the chain with only walkable cells on the straight line to it (the same open
    area), passes within the driven radius max(cover_min_m, half width) of a driven edge at each end, and comes within
    bridge_offset_m of every chain cell. Returns the number of edges marked."""
    res, cap = grid.res, float(p["bridge_offset_m"])
    half = float(p["robot_width_m"]) / 2.0
    at = {}                                           # node -> its driven edges
    for e in g.edges.values():
        if e["driven"]:
            for n in (e["u"], e["v"]):
                at.setdefault(n, []).append(e)
    adj, length = {}, {}
    for k, e in g.edges.items():
        if not e["driven"] and e["u"] != e["v"] and e["width_p10_m"] >= p["min_width_m"] and \
                not len(T.swept_hits(_centreline(g, e, grid, p)[0], grid, obstacles, half)[0]):
            adj.setdefault(e["u"], []).append(k)
            adj.setdefault(e["v"], []).append(k)
            length[k] = _path_len(e["pix"], res)
    chains = {}
    for a in at:
        stack = [(a, [], 0.0, {a})]
        while stack:
            n, path, s, seen = stack.pop()
            for k in adj.get(n, []):
                e = g.edges[k]
                m = e["v"] if e["u"] == n else e["u"]
                if m in seen or s + length[k] > p["bridge_max_m"]:
                    continue
                if m in at:
                    chains.setdefault(frozenset(path + [k]), (a, path + [k], m))
                else:
                    stack.append((m, path + [k], s + length[k], seen | {m}))
    ends = {}

    def touches(R, n):          # does the stretch R pass within the driven radius of a driven edge at node n?
        if n not in ends:
            q = np.concatenate([e["pix"] for e in at[n]])
            ends[n] = (cKDTree(_pix_xy(q, grid)), np.maximum(p["cover_min_m"], D[q[:, 0], q[:, 1]]))
        tree, rad = ends[n]
        d, i = tree.query(R)
        return bool(np.any(d <= rad[i]))

    t = np.linspace(0.0, 1.0, 2 * int(math.ceil(cap / res)) + 1)
    marked = set()
    for a, path, b in chains.values():
        C = _pix_xy(np.concatenate([g.edges[k]["pix"] for k in path]), grid)
        tc = cKDTree(C)
        lo, hi = C.min(0) - cap, C.max(0) + cap
        who = set()
        for nm, P in session_poses.items():
            sel = np.flatnonzero(np.all((P[:, :2] >= lo) & (P[:, :2] <= hi), axis=1))
            if len(sel) == 0:
                continue
            Q = P[sel, :2]
            d, i = tc.query(Q)
            ok = d <= cap
            S = (Q[ok, None, :] + (C[i[ok]] - Q[ok])[:, None, :] * t[None, :, None]).reshape(-1, 2)
            ci, cj, inside = grid.index(S)
            vis = np.zeros(len(S), bool)
            vis[inside] = W[cj[inside], ci[inside]]
            ok[ok] = vis.reshape(-1, len(t)).all(1)
            idx = np.flatnonzero(ok)
            cut = np.flatnonzero((np.diff(sel[idx]) != 1) | (np.hypot(*np.diff(Q[idx], axis=0).T) > 1.0)) + 1
            for r in np.split(idx, cut) if len(idx) else []:
                R = Q[r]
                if touches(R, a) and touches(R, b) and cKDTree(R).query(C)[0].max() <= cap:
                    who.add(nm)
                    break
        if who:
            for k in path:
                e = g.edges[k]
                e["driven"] = True
                e["sessions"] = sorted(set(e["sessions"]) | who)
                marked.add(k)
    return len(marked)


def attrs_all(g, grid, L, D, dist_s, driven_any, p):
    res = grid.res
    for k, e in g.edges.items():
        pix = e["pix"]
        r, c = pix[:, 0], pix[:, 1]
        half = D[r, c]
        free = e.get("half", half)          # detoured stretches: distance to the object too
        e["length_m"] = _path_len(pix, res)
        e["width_min_m"] = float(max(2 * free.min() - res, 0.0))
        e["width_p10_m"] = float(max(2 * np.percentile(free, 10) - res, 0.0))
        e["width_median_m"] = float(max(2 * np.median(free) - res, 0.0))
        cl = L["clearance_m"][r, c].astype(float)
        e["clearance_min_m"] = float(np.nanmin(cl)) if np.isfinite(cl).any() else float("nan")
        sl = L["slope_deg"][r, c].astype(float)
        e["slope_p95_deg"] = float(np.nanpercentile(sl, 95)) if np.isfinite(sl).any() else float("nan")
        z = L["ground_z"][r, c].astype(float)
        e["z"] = z
        e["grade_max_pct"] = _max_grade(pix, z, res)
        sf = L["surface"][r, c]
        e["paved_frac"] = float(np.mean(sf == T.SURF_PAVED))
        e["conflict_frac"] = float(np.mean(L["cls"][r, c] == T.LETHAL))
        ov = L["overhang_h"][r, c].astype(float)
        e["indoor_frac"] = float(np.mean(np.isfinite(ov) & (ov < p["indoor_overhang_m"])))
        e["overhead_min_m"] = float(np.nanmin(ov)) if np.isfinite(ov).any() else float("nan")
        if "cover" in L:     # covered layer (covered.py): interior / cubierto / exterior
            from .covered import edge_cover
            e.update(edge_cover(L["cover"], pix))
        cov = {}
        cr, cc = e.get("cover_pix", pix).T
        for nm, ds in dist_s.items():
            ok = ds[cr, cc] <= np.maximum(p["cover_min_m"], D[cr, cc])
            cov[nm] = float(ok.mean())
        e["coverage"] = cov
        e["sessions"] = sorted(nm for nm, f in cov.items() if f >= p["driven_fraction"])
        e["driven_cells_frac"] = float(np.mean(driven_any[r, c]))
        e["driven"] = len(e["sessions"]) > 0


def _off_object(xs, xy, blocked, grid, reach=3):
    """Smoothed points xs with those on blocked cells (and their neighbours, fading out) pulled back to the pixels xy."""
    i, j, ok = grid.index(xs)
    hit = np.zeros(len(xs), bool)
    hit[ok] = blocked[j[ok], i[ok]]
    i, j, ok = grid.index(xy)
    hit[ok] &= ~blocked[j[ok], i[ok]]
    if not hit.any():
        return xs
    d = np.abs(np.arange(len(xs))[:, None] - np.flatnonzero(hit)[None]).min(1)
    w = np.clip(1.0 - np.maximum(d - reach, 0) / float(reach), 0.0, 1.0)[:, None]
    return w * xy + (1.0 - w) * xs


def _pix_xy(pix, grid):
    """Map positions (N, 2) of the pixels (row, col)."""
    return np.c_[grid.x0 + (pix[:, 1] + 0.5) * grid.res, grid.y0 + (pix[:, 0] + 0.5) * grid.res]


def _centreline(g, e, grid, p):
    """Exported centreline of an edge: the pixel chain with its ends at the node positions (junction centroids), the
    staircase smoothed and simplified. Returns (points (K, 2), indices of the K pixels they come from)."""
    xy = _pix_xy(e["pix"], grid)
    xy[0], xy[-1] = (_pix_xy(g.nodes[e[n]]["pix"].mean(0)[None], grid)[0] for n in ("u", "v"))
    if len(xy) > 4:
        k = int(p["smooth_cells"])
        xs = xy.copy()
        for c in range(2):
            pad = np.r_[np.full(k, xy[0, c]), xy[:, c], np.full(k, xy[-1, c])]
            xs[:, c] = np.convolve(pad, np.ones(2 * k + 1) / (2 * k + 1), mode="valid")
        xs[0], xs[-1] = xy[0], xy[-1]
        if "half" in e:     # detour: the smoothing must not cut its corners over the object
            xs = _off_object(xs, xy, g.blocked, grid)
        xy = xs
    keep = douglas_peucker(xy, p["simplify_m"])
    return xy[keep], keep


def _max_grade(pix, z, res, base_m=1.0):
    ok = np.isfinite(z)
    if ok.sum() < 3:
        return float("nan")
    d = np.r_[0, np.cumsum(np.hypot(*np.diff(pix.astype(float), axis=0).T)) * res]
    zz = np.interp(d, d[ok], z[ok])
    n = max(1, int(round(base_m / res)))
    if len(d) <= n:
        return float(abs(zz[-1] - zz[0]) / max(d[-1], 1e-6) * 100)
    g = np.abs(zz[n:] - zz[:-n]) / np.maximum(d[n:] - d[:-n], 1e-6)
    return float(np.max(g) * 100)


def finalize(g, grid, L, p):
    res = grid.res
    ids = {n: i for i, n in enumerate(sorted(g.nodes))}
    deg = g.degree()
    nodes = []
    for n in sorted(g.nodes):
        pix = g.nodes[n]["pix"]
        r, c = pix[:, 0].mean(), pix[:, 1].mean()
        x, y = grid.x0 + (c + 0.5) * res, grid.y0 + (r + 0.5) * res
        zz = L["ground_z"][pix[:, 0], pix[:, 1]].astype(float)
        nodes.append({"id": ids[n], "x": float(x), "y": float(y),
                      "z": float(np.nanmean(zz)) if np.isfinite(zz).any() else float("nan"),
                      "degree": int(deg[n]), "kind": "end" if deg[n] == 1 else ("junction" if deg[n] >= 3 else "node")})
    edges = []
    for k in sorted(g.edges):
        e = g.edges[k]
        u, v = ids[e["u"]], ids[e["v"]]
        xy, keep = _centreline(g, e, grid, p)
        z = e["z"]
        zk = z[keep]
        if not np.isfinite(zk).all() and np.isfinite(z).any():
            zk = np.interp(keep, np.flatnonzero(np.isfinite(z)), z[np.isfinite(z)])
        surf = "paved" if e["paved_frac"] >= 0.8 else ("mixed" if e["paved_frac"] >= 0.3 else "uncertain")
        edges.append({"id": len(edges), "u": u, "v": v, "points": np.c_[xy, zk],
                      "length_m": e["length_m"], "width_min_m": e["width_min_m"], "width_p10_m": e["width_p10_m"],
                      "width_median_m": e["width_median_m"], "clearance_min_m": e["clearance_min_m"],
                      "slope_p95_deg": e["slope_p95_deg"], "grade_max_pct": e["grade_max_pct"], "surface": surf,
                      "paved_frac": e["paved_frac"], "driven": bool(e["driven"]), "inferred": not e["driven"],
                      "sessions": len(e["sessions"]), "session_names": list(e["sessions"]),
                      "coverage": e["coverage"], "conflict_frac": e["conflict_frac"],
                      "indoor_frac": e["indoor_frac"], "overhead_min_m": e["overhead_min_m"]})
        if "cover_class" in e:
            edges[-1].update({k: e[k] for k in ("cover_class", "covered_frac", "interior_frac")})
    return {"nodes": nodes, "edges": edges, "params": p}


def graph_summary(G):
    E = G["edges"]
    if not E:
        return {"nodes": len(G["nodes"]), "edges": 0}
    L = np.array([e["length_m"] for e in E])
    dr = np.array([e["driven"] for e in E])
    w = np.array([e["width_p10_m"] for e in E])
    kinds = [n["kind"] for n in G["nodes"]]
    return {"nodes": len(G["nodes"]), "junctions": kinds.count("junction"), "ends": kinds.count("end"),
            "edges": len(E), "edges_driven": int(dr.sum()), "length_m": round(float(L.sum()), 1),
            "length_driven_m": round(float(L[dr].sum()), 1), "length_inferred_m": round(float(L[~dr].sum()), 1),
            "width_p10_m_median": round(float(np.median(w)), 2),
            "edges_with_conflict": int(sum(1 for e in E if e["conflict_frac"] > 0.05))}


# ------------------------------------------------------------------------------------------------ export
def _r(v, n=3):
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return None
    return round(float(v), n)


def edge_props(e):
    return {"kind": "edge", "id": e["id"], "u": e["u"], "v": e["v"], "length_m": _r(e["length_m"], 2),
            "width_min_m": _r(e["width_min_m"], 2), "width_p10_m": _r(e["width_p10_m"], 2),
            "width_median_m": _r(e["width_median_m"], 2), "clearance_min_m": _r(e["clearance_min_m"], 2),
            "slope_p95_deg": _r(e["slope_p95_deg"], 1), "grade_max_pct": _r(e["grade_max_pct"], 1),
            "surface": e["surface"], "paved_frac": _r(e["paved_frac"], 2), "driven": e["driven"],
            "inferred": e["inferred"], "sessions": e["sessions"], "session_names": e["session_names"],
            "conflict_frac": _r(e["conflict_frac"], 2), "indoor_frac": _r(e["indoor_frac"], 2),
            "overhead_min_m": _r(e["overhead_min_m"], 2),
            **({"cover_class": e["cover_class"], "covered_frac": _r(e["covered_frac"], 2),
                "interior_frac": _r(e["interior_frac"], 2)} if "cover_class" in e else {})}


def write_geojson(path, G, enu, meta):
    feats = []
    for e in G["edges"]:
        P = e["points"]
        z = np.where(np.isfinite(P[:, 2]), P[:, 2], 0.0)
        lat, lon, _ = enu.to_geodetic(np.c_[P[:, 0], P[:, 1], z])
        feats.append({"type": "Feature", "geometry": {"type": "LineString",
                                                      "coordinates": [[round(float(a), 8), round(float(b), 8)]
                                                                      for a, b in zip(lon, lat)]},
                      "properties": edge_props(e)})
    for n in G["nodes"]:
        lat, lon, _ = enu.to_geodetic(np.array([[n["x"], n["y"], n["z"] if math.isfinite(n["z"]) else 0.0]]))
        feats.append({"type": "Feature", "geometry": {"type": "Point", "coordinates": [round(float(lon[0]), 8),
                                                                                         round(float(lat[0]), 8)]},
                      "properties": {"kind": "node", "id": n["id"], "degree": n["degree"], "node_kind": n["kind"],
                                     "x": _r(n["x"]), "y": _r(n["y"])}})
    fc = {"type": "FeatureCollection", "umh_path_graph": dict(meta, format="umh_path_graph/1"), "features": feats}
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(fc, f, separators=(",", ":"))
    import os
    os.replace(tmp, path)


def write_yaml(path, G, meta):
    import os
    import yaml
    doc = dict(meta, format="umh_path_graph/1",
               notes="map-frame graph; edges[].points are [x, y, z] (m) along the centreline from node u to node v",
               nodes=[{"id": n["id"], "x": _r(n["x"]), "y": _r(n["y"]), "z": _r(n["z"]), "degree": n["degree"],
                       "kind": n["kind"]} for n in G["nodes"]],
               edges=[dict(edge_props(e), points=[[_r(a, 2), _r(b, 2), _r(c, 2)] for a, b, c in e["points"]])
                      for e in G["edges"]])
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        yaml.safe_dump(doc, f, default_flow_style=None, sort_keys=False, width=200)
    os.replace(tmp, path)


def load_yaml(path):
    import yaml
    with open(path) as f:
        d = yaml.safe_load(f)
    for e in d["edges"]:
        e["points"] = np.array([[np.nan if v is None else v for v in q] for q in e["points"]], float)
    return d


def plot_graph(ax, G, lw=1.6, annotate=False):
    for e in G["edges"]:
        P = e["points"]
        ax.plot(P[:, 0], P[:, 1], "-", color="tab:green" if e["driven"] else "tab:orange", lw=lw)
    if G["nodes"]:
        N = np.array([[n["x"], n["y"]] for n in G["nodes"]])
        j = np.array([n["kind"] == "junction" for n in G["nodes"]])
        ax.plot(N[j, 0], N[j, 1], "o", ms=3.5, color="k")
        ax.plot(N[~j, 0], N[~j, 1], "s", ms=2.5, color="tab:red")
        if annotate:
            for n in G["nodes"]:
                ax.annotate(str(n["id"]), (n["x"], n["y"]), fontsize=6)
