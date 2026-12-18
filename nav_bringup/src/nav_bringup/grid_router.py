"""Global planner on the navigation grid of a map version (ROS-free; Python 3.8+): `GridRouter`, with the interface the
mission uses of route_core.GraphRouter (plan_via, plan_follow, plan_edges, close, blockage, way_out, snap).

The navigation grid (<version>/products/navgrid: navgrid.npz + navgrid.yaml, format umh_navgrid/1) holds per 0.2 m cell
the confidence that the robot can drive with its centre there (0: never; 100: it drove it), the kind of ground, the
distance to the nearest non-traversable cell and the free width. A route uses cells with conf >= known_min, or
>= use_min when ground seen but not driven is allowed.

Two scales, without losing a passage:
- whether the robot fits is decided on the cells. A coarse node is a connected component of usable cells INSIDE a block of
  4 x 4 cells, and two nodes are linked when two of their cells touch: a gap of one cell keeps its own node, and the two
  sides of a wall never share one. So two cells are joined by coarse links exactly when they are joined cell by cell;
- a route is searched from both ends on the coarse nodes; those on a route not much costlier than the best one are the
  band where it is searched again cell by cell (16 directions). The band contains the coarse route, so the fine route
  always exists. It is then pulled straight where that is not costlier, and its corners are rounded.

Cost = length x (1 + what the ground lacks: confidence, clearance, free width, levelness), see GRID_DEFAULTS.

Places are closed (close) instead of taking something off a network: a zone is a set of points and the distance to keep
from them. In a wide place the next route passes beside it, in a corridor it goes another way.

Where the robot must never go (outside the perimeter of the campus) the grid holds confidence 0, from 1.5 m inside the
limit on. A route stays on cells with conf > 0 but for the first approach_max_m of a robot that stands off them, less than
that margin: so no route crosses the limit, also from a robot driven outside with the joystick, which is refused."""
import copy
import json
import math
import os

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix, csr_matrix
from scipy.sparse.csgraph import connected_components, dijkstra
from scipy.spatial import cKDTree

from nav_bringup import route_core as RC
from umh_map_builder import routing as R
from umh_map_builder.elevation import GridSpec
from umh_map_builder.geodesy import EnuFrame

FORMAT = "umh_navgrid/1"
GRID_DEFAULTS = {                   # with those of umh_map_builder.routing it shares: max_snap_m, w_inferred, w_slope,
                                    # w_tight (the same meaning, per metre of route instead of per edge)
    "min_width_m": 1.25,            # free width of the layer below which w_tight counts: up to 5 cells free, 1.0 m (the
                                    # controller needs 1.07 m; under 0.95 m the mission keeps out, min_free_width_m)
    "w_known": 0.15,                # extra cost at known_min, 0 at conf 100: small, so that the route does not stick to
                                    # the passes the robot drove
    "clear_pref_m": 1.2,            # the route prefers this distance to non-traversable ground (as path_shape) ...
    "w_clear": 2.0,                 # ... extra cost beside it, falling to 0 at clear_pref_m
    "band_factor": 0.05,            # fine search: coarse nodes on routes up to this fraction ...
    "band_extra_m": 4.0,            # ... plus this costlier than the best one
    "band_cells_max": 300000,       # ... the best of them, at most this many cells (time of the fine search)
    "straight_max_m": 20.0,         # the route is pulled straight over at most this
    "w_vertex": 0.1,                # ... a vertex costs as much as this many metres of good ground
    "round_iters": 40,              # corners rounded by this many passes (~1 m radius)
    "goal_shift_m": 0.5,            # a destination inside a closed zone moves to open ground at most this far (more: an
                                    # obstacle stands on it, or nothing leads there)
    "goal_room_m": 0.7,             # a place to arrive at has this much clearance, the robot's half diagonal and 0.1 m ...
    "goal_room_reach_m": 1.2,       # ... if the ground has it at most this far from the point asked for
    "approach_max_m": 1.2,          # a robot off the grid's ground (conf 0) drives straight to it over at most this much of
                                    # such ground; below the margin the grid keeps inside the perimeter (1.5 m)
    # a line drawn by the operator (plan_line)
    "line_piece_m": 40.0,           # it is followed by pieces of this length: a line that crosses itself or comes back
                                    # keeps its order
    "line_snap_m": 4.0,             # a piece ends on the line, or at most this far from it; where there is no usable
                                    # ground so near, it joins the next piece
    "line_dev_m": (6.0, 20.0),      # how far from the line a piece may go: the first that has a way
    "line_scale_m": 1.5,            # ... and how much it minds (as follow_dev_scale_m): a corner is cut by a metre or two
    "stretch_min_m": 2.0,           # stretches by kind of ground shorter than this join the one before
    # closed zones: the route's centre line keeps ...
    "zone_keep_m": 0.6,             # ... this from the cells of an obstacle (the corner of the footprint: it can turn)
    "zone_stuck_m": 1.5,            # ... this from a place the controller does not pass, with nothing to see there
    "zone_cut_m": 0.3,              # ... this from the cut across a narrow place
    "zone_new_cells": 12,           # a zone with fewer usable cells than this is closed already
}
GROUND = {1: "driven", 2: "known", 3: "seen", 4: "doubtful", 5: "air"}      # air: no robot has seen it, only from above
B = 4                               # cells per side of a block
_T = {}                             # tables of the 4 x 4 blocks, made once


def merged(params):
    p = dict(R.ROUTE_DEFAULTS)
    p.update(GRID_DEFAULTS)
    p.update(params or {})
    return p


def load_perimeter(vdir, enu):
    """Rings [(K, 2) map xy] of the perimeter the autonomy never leaves (products/web/perimeter.geojson), [] without it."""
    path = os.path.join(vdir, "products", "web", "perimeter.geojson")
    if enu is None or not os.path.exists(path):
        return []
    with open(path) as f:
        doc = json.load(f)
    out = []
    for q in doc.get("features", []):
        g = q.get("geometry") or {}
        if (q.get("properties") or {}).get("kind") == "perimeter" and g.get("type") in ("Polygon", "MultiPolygon"):
            for rings in ([g["coordinates"]] if g["type"] == "Polygon" else g["coordinates"]):
                out += [RC.latlon_to_xy(enu, [c[1] for c in ring], [c[0] for c in ring]) for ring in rings]
    return out


def inside(xy, rings):
    """Whether a point is inside the polygon of the rings (even-odd rule: an inner ring is a hole)."""
    n = 0
    for P in rings:
        A, D = P, np.roll(P, -1, axis=0)
        k = (A[:, 1] > xy[1]) != (D[:, 1] > xy[1])
        x = A[k, 0] + (xy[1] - A[k, 1]) * (D[k, 0] - A[k, 0]) / (D[k, 1] - A[k, 1])
        n += int((x > xy[0]).sum())
    return n % 2 == 1


def navgrid_path(vdir, planner="grid"):
    """The grid of a planner: "grid", the ground the robot drove or saw; "air", the same one plus the paths known only
    from above (aerial photo, aerial LiDAR, OpenStreetMap), which always need permission."""
    return os.path.join(vdir, "products", "navgrid_air" if planner == "air" else "navgrid", "navgrid.yaml")


def load_router(vdir, planner="grid", params=None, route_params=None, log=None):
    """The router of a map version: planner "grid", "air" (navgrid_path), or "graph" (the path graph, the baseline the
    grid is compared with). A version without the aerial grid is served by the grid, and without any by the graph (log, if
    given, gets the warning)."""
    if planner not in ("grid", "air", "graph"):
        raise ValueError("unknown planner %r (grid | air | graph)" % planner)
    gpath = os.path.join(vdir, "products", "path_graph", "path_graph.yaml")
    if planner == "air":
        if os.path.exists(navgrid_path(vdir, "air")):
            return GridRouter.from_version(vdir, params, route_params, "air")
        if log:
            log("no aerial navigation grid in %s: only the ground the robot has seen" % vdir)
        planner = "grid"
    if planner == "grid":
        if os.path.exists(navgrid_path(vdir)):
            return GridRouter.from_version(vdir, params, route_params)
        if log:
            log("no navigation grid in %s: planning on the path graph" % vdir)
    return RC.GraphRouter.from_file(gpath, params, route_params)


# ------------------------------------------------------------------------------------------------ blocks of cells
def _tables():
    """For each of the 65536 masks of a 4 x 4 block (bit 4 row + column): BIT (is the cell usable), LAB (the component
    of each usable cell, 8-connected inside the block, 0 ..), N (number of components)."""
    if not _T:
        m = np.arange(1 << (B * B), dtype=np.uint32)
        bit = ((m[:, None] >> np.arange(B * B, dtype=np.uint32)) & 1).astype(bool)
        lab = np.where(bit, np.arange(B * B), 99).astype(np.uint8)
        pairs = [(a, b) for a in range(B * B) for b in range(a + 1, B * B)
                 if max(abs(a // B - b // B), abs(a % B - b % B)) == 1]
        while True:
            old = lab.copy()
            for a, b in pairs:
                k = bit[:, a] & bit[:, b]
                lab[k, a] = lab[k, b] = np.minimum(lab[k, a], lab[k, b])
            if np.array_equal(old, lab):
                break
        root = bit & (lab == np.arange(B * B))
        rank = np.cumsum(root, axis=1) - 1
        lab = np.take_along_axis(rank, np.minimum(lab, B * B - 1).astype(np.int64), axis=1)
        _T.update(BIT=bit, LAB=lab.astype(np.uint8), N=root.sum(1).astype(np.int32))
    return _T


# cells that touch across the border of two blocks: (cell of the first, cell of the second) for the block to the east,
# north, north-east and north-west
_E = [(B * r + B - 1, B * q) for r in range(B) for q in range(B) if abs(r - q) <= 1]
_N = [(B * (B - 1) + c, q) for c in range(B) for q in range(B) if abs(c - q) <= 1]
_NE, _NW = [(B * B - 1, 0)], [(B * (B - 1), B - 1)]


class Coarse(object):
    """The coarse graph of the cells with conf >= limit. mask / base: per block (flat, with a border of empty blocks) its
    usable cells and the id of its first node; per node: block, cost (mean of its cells), xy (their centroid), cells
    (how many), main (in the part of the map that holds most of the driven ground); ea, eb, ew: the links."""

    def __init__(self, router, limit):
        self.limit, self.grid = limit, router.grid
        self.H, self.W = (router.grid.ny + B - 1) // B + 2, (router.grid.nx + B - 1) // B + 2
        M = np.zeros((self.H, self.W), np.uint16)
        for k in range(B * B):
            u = router.conf[k // B::B, k % B::B] >= limit
            M[1:1 + u.shape[0], 1:1 + u.shape[1]] |= u.astype(np.uint16) << np.uint16(k)
        self.mask = M.ravel()
        blocks = np.flatnonzero(self.mask)
        self.base = np.zeros(len(self.mask), np.int32)
        self.n = 0
        self.block = np.zeros(0, np.int32)
        self.cost, self.xy, self.cells = np.zeros(0, np.float32), np.zeros((0, 2), np.float32), np.zeros(0, np.int32)
        driven = self._add_nodes(router, blocks)
        self.ea, self.eb, self.ew = self._links(blocks)
        self._csr = None
        _, part = connected_components(self.csr, directed=False)
        score = np.bincount(part, weights=self.cells + 10.0 * driven) if self.n else np.zeros(1)
        self.main = part == int(np.argmax(score))

    def _add_nodes(self, router, blocks):
        """Nodes of the blocks, after the ones there are; returns their number of driven cells."""
        T, g = _tables(), self.grid
        m = self.mask[blocks]
        cnt = T["N"][m]
        self.base[blocks] = self.n + np.r_[0, np.cumsum(cnt)[:-1]] if len(blocks) else 0
        n = int(cnt.sum())
        acc = np.zeros((5, n))
        for k in range(B * B):
            on = T["BIT"][m, k]
            b = blocks[on]
            j, i = (b // self.W - 1) * B + k // B, (b % self.W - 1) * B + k % B
            q = self.base[b] - self.n + T["LAB"][m[on], k]
            for a, v in zip(acc, (np.ones(len(b)), router.cost[j, i].astype(float), g.x0 + (i + 0.5) * g.res,
                                  g.y0 + (j + 0.5) * g.res, (router.kind[j, i] == 1).astype(float))):
                a += np.bincount(q, weights=v, minlength=n)
        c = np.maximum(acc[0], 1.0)
        self.block = np.r_[self.block, np.repeat(blocks, cnt).astype(np.int32)]
        self.cost = np.r_[self.cost, (acc[1] / c).astype(np.float32)]
        self.xy = np.r_[self.xy, np.c_[acc[2] / c, acc[3] / c].astype(np.float32)]
        self.cells = np.r_[self.cells, acc[0].astype(np.int32)]
        self.n += n
        return acc[4]

    def _links(self, blocks, touched=None):
        """Links from the blocks to their neighbours to the east and north (touched: bool per block, only those with one
        of them touched): (node, node, cost)."""
        T = _tables()
        keys = []
        for off, pairs in ((1, _E), (self.W, _N), (self.W + 1, _NE), (self.W - 1, _NW)):
            a, b = blocks, blocks + off
            k = self.mask[b] > 0
            if touched is not None:
                k &= touched[a] | touched[b]
            a, b = a[k], b[k]
            ma, mb = self.mask[a], self.mask[b]
            for ka, kb in pairs:
                k = T["BIT"][ma, ka] & T["BIT"][mb, kb]
                na = self.base[a[k]] + T["LAB"][ma[k], ka]
                nb = self.base[b[k]] + T["LAB"][mb[k], kb]
                keys.append(na.astype(np.int64) << 32 | nb)
        key = np.unique(np.concatenate(keys))
        a, b = (key >> 32).astype(np.int32), (key & 0xFFFFFFFF).astype(np.int32)
        d = np.hypot(*(self.xy[a] - self.xy[b]).T)
        return a, b, (d * 0.5 * (self.cost[a] + self.cost[b])).astype(np.float32)

    @property
    def csr(self):
        if self._csr is None:
            self._csr = coo_matrix((np.r_[self.ew, self.ew], (np.r_[self.ea, self.eb], np.r_[self.eb, self.ea])),
                                   (self.n, self.n)).tocsr()
        return self._csr

    def closed(self, router, j, i):
        """The same graph with the cells (j, i) no longer usable (router: the one with its conf already 0 there)."""
        T = _tables()
        b = (j // B + 1) * self.W + i // B + 1
        bit = (B * (j % B) + i % B).astype(np.uint16)
        c = copy.copy(self)
        c.mask, c.base, c._csr = self.mask.copy(), self.base.copy(), None
        np.bitwise_and.at(c.mask, b, np.invert(np.uint16(1) << bit))
        touched = np.zeros(len(c.mask), bool)
        touched[b] = True
        blocks = np.flatnonzero(touched)
        n0 = self.n
        c._add_nodes(router, blocks[c.mask[blocks] > 0])
        # a piece of a node of the main part is in it, also when nothing joins them any more
        first = np.argmax(T["BIT"][c.mask[c.block[n0:]]] & (T["LAB"][c.mask[c.block[n0:]]] ==
                                                           (np.arange(n0, c.n) - c.base[c.block[n0:]])[:, None]), axis=1)
        bn = c.block[n0:]
        c.main = np.r_[self.main, self.main[self.base[bn] + T["LAB"][self.mask[bn], first]]]
        dead = touched[self.block]
        c.main[:n0] &= ~dead
        keep = ~(dead[self.ea] | dead[self.eb])
        near = np.unique(np.concatenate([blocks - o for o in (0, 1, self.W, self.W + 1, self.W - 1)]))
        a, bb, w = c._links(near[c.mask[near] > 0], touched)
        c.ea, c.eb, c.ew = np.r_[self.ea[keep], a], np.r_[self.eb[keep], bb], np.r_[self.ew[keep], w]
        return c

    def node_at(self, j, i):
        """Node of a usable cell."""
        b = (j // B + 1) * self.W + i // B + 1
        return int(self.base[b] + _tables()["LAB"][self.mask[b], B * (j % B) + i % B])

    def cells_of(self, nodes):
        """Cells (j, i) of the nodes."""
        T = _tables()
        b = self.block[nodes]
        m = self.mask[b]
        q, k = np.nonzero(T["BIT"][m] & (T["LAB"][m] == (nodes - self.base[b])[:, None]))
        b = b[q]
        return (b // self.W - 1) * B + k // B, (b % self.W - 1) * B + k % B


# ------------------------------------------------------------------------------------------------ search cell by cell
# the 8 neighbours (dj, di), then the 8 knight's moves with the two neighbours each one passes between
_STEPS = [(0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1), (-1, 0), (-1, 1)]
_KNIGHT = [((1, 2), 0, 1), ((2, 1), 1, 2), ((2, -1), 2, 3), ((1, -2), 3, 4), ((-1, -2), 4, 5), ((-2, -1), 5, 6),
           ((-2, 1), 6, 7), ((-1, 2), 7, 0)]


def cell_path(C, res, start, goal):
    """Cheapest path between two cells of C (float (ny, nx): cost per metre, inf = not usable; two empty cells around)
    in 16 directions: (cells (K, 2) of (j, i), cost), or (None, inf)."""
    nx = C.shape[1]
    flat = C.ravel()
    cell = np.flatnonzero(np.isfinite(flat))
    n = len(cell)
    ids = np.full(flat.shape, -1, np.int32)
    ids[cell] = np.arange(n, dtype=np.int32)
    s, g = ids[start[0] * nx + start[1]], ids[goal[0] * nx + goal[1]]
    if s < 0 or g < 0:
        return None, float("inf")
    off = [q for q in _STEPS] + [k[0] for k in _KNIGHT]
    nb = np.empty((n, len(off)), np.int32)
    for k, (dj, di) in enumerate(off):
        nb[:, k] = ids[cell + dj * nx + di]
    ok = nb >= 0
    for k, (_, a, b) in enumerate(_KNIGHT):
        ok[:, 8 + k] &= ok[:, a] & ok[:, b]
    c = flat[cell].astype(np.float64)
    length = np.array([math.hypot(*q) for q in off]) * res
    w = (0.5 * length)[None] * (c[:, None] + c[np.maximum(nb, 0)])
    G = csr_matrix((w[ok], nb[ok], np.r_[0, np.cumsum(ok.sum(1))].astype(np.int32)), (n, n))
    d, prev = dijkstra(G, directed=True, indices=int(s), return_predecessors=True)
    if not np.isfinite(d[g]):
        return None, float("inf")
    path = [int(g)]
    while path[-1] != s:
        path.append(int(prev[path[-1]]))
    q = cell[np.array(path[::-1])]
    return np.c_[q // nx, q % nx], float(d[g])


class CostField(object):
    """Cost per metre of a rectangle of the map (inf: not usable) for lines between map points."""

    def __init__(self, C, x0, y0, res):
        self.C, self.x0, self.y0, self.res = C, x0, y0, res

    def at(self, P):
        j = np.floor((P[:, 1] - self.y0) / self.res).astype(np.int64)
        i = np.floor((P[:, 0] - self.x0) / self.res).astype(np.int64)
        return self.C[np.clip(j, 0, self.C.shape[0] - 1), np.clip(i, 0, self.C.shape[1] - 1)]

    def lines(self, A, D, step=0.1):
        """Cost of the straight lines A -> D (N, 2); inf across ground that is not usable."""
        L = np.hypot(*(D - A).T)
        m = np.maximum(np.ceil(L / step).astype(np.int64), 1)
        rep = np.repeat(np.arange(len(A)), m)
        first = np.r_[0, np.cumsum(m)[:-1]]
        f = (np.arange(len(rep)) - first[rep] + 0.5) / m[rep]
        return np.add.reduceat(self.at(A[rep] + f[:, None] * (D - A)[rep]), first) * L / m


_HOPS = (1, 2, 3, 4, 5, 6, 8, 10, 12, 15, 20, 25, 30, 40, 50)


def straighten(P, field, max_m=20.0, w_vertex=0.1):
    """The cheapest polyline over points of the path P (N, 2) joined by straight lines of at most max_m, then over the
    vertices left, of at most 4 max_m: the zig-zags of the cells go, the route keeps its way round what costs more."""
    return _straighten(_straighten(P, field, max_m, w_vertex), field, 4.0 * max_m, w_vertex)


def _straighten(P, field, max_m, w_vertex):
    n = len(P)
    if n < 3:
        return P
    a, b = [], []
    for h in _HOPS:
        k = np.arange(n - h) if h < n else np.zeros(0, int)
        a.append(k)
        b.append(k + h)
    a, b = np.concatenate(a), np.concatenate(b)
    k = (np.hypot(*(P[b] - P[a]).T) <= max_m) | (b - a == 1)
    a, b = a[k], b[k]
    w = field.lines(P[a], P[b]) + w_vertex
    # a step of the cell path is always possible (a knight's move may graze the corner of a cell)
    one = (b - a == 1) & ~np.isfinite(w)
    if one.any():
        ca, cb = field.at(P[a[one]]), field.at(P[b[one]])
        w[one] = 0.5 * np.hypot(*(P[b[one]] - P[a[one]]).T) * np.where(np.isfinite(ca + cb), ca + cb, 20.0) + w_vertex
    order = np.lexsort((b, a))
    a, b, w = a[order], b[order], w[order]
    at = np.searchsorted(a, np.arange(n + 1))
    bl, wl, dist, pv = b.tolist(), w.tolist(), [0.0] + [float("inf")] * (n - 1), [0] * n
    for i in range(n - 1):
        di = dist[i]
        for q in range(at[i], at[i + 1]):
            v = di + wl[q]
            if v < dist[bl[q]]:
                dist[bl[q]], pv[bl[q]] = v, i
    out = [n - 1]
    while out[-1] != 0:
        out.append(pv[out[-1]])
    return P[out[::-1]]


def rounded(P, field, iters=40, step=0.25):
    """P (N, 2) resampled every step with its corners rounded: each point moves to the middle of its neighbours while the
    ground there is usable and not worse."""
    Q = resample(P, step)
    n = len(Q)
    if n < 3 or iters <= 0:
        return Q
    c = field.at(Q)
    for it in range(int(iters)):
        for k0 in (1, 2):
            k = np.arange(k0, n - 1, 2)
            if len(k) == 0:
                continue
            X = 0.5 * (Q[k - 1] + Q[k + 1])
            cx = field.at(X)
            ok = np.isfinite(cx) & (cx <= np.maximum(c[k], 1.2) + 0.05)
            ok &= np.isfinite(field.at(0.5 * (X + Q[k - 1]))) & np.isfinite(field.at(0.5 * (X + Q[k + 1])))
            Q[k[ok]], c[k[ok]] = X[ok], cx[ok]
    return resample(Q, step)


def resample(P, step=0.25):
    P = np.asarray(P, float)
    s = RC.arclen(P[:, 0], P[:, 1])
    if s[-1] < 1e-6:
        return P[:1].copy()
    si = np.linspace(0.0, s[-1], max(2, int(math.ceil(s[-1] / step)) + 1))
    return np.c_[np.interp(si, s, P[:, 0]), np.interp(si, s, P[:, 1])]


# ------------------------------------------------------------------------------------------------ router
class GridRouter(object):
    def __init__(self, grid, conf, kind, clear, width, params=None, route_params=None, known_min=60, use_min=20,
                 slope_deg=None, georef=None, version="", graph_path=None):
        """grid: GridSpec; conf, kind, clear, width (uint8 (ny, nx), clear / width in dm): the layers of the navigation
        grid; slope_deg: the traversability product's layer (None: slope costs nothing); graph_path: the version's path
        graph, read only for a request by its edge ids; params, route_params: as route_core.GraphRouter."""
        self.grid, self.conf, self.kind, self.clear, self.width = grid, conf, kind, clear, width
        self.p, self.rp = RC.merged(params), merged(route_params)
        self.known_min, self.use_min = int(known_min), int(use_min)
        self.enu = EnuFrame.from_dict(georef) if georef else None
        self.version, self.graph_path = str(version), graph_path
        self.max_snap_m = float(self.rp["max_snap_m"])
        self.edges = {}                                     # no network: a route has no edge ids
        self.perimeter = []                                 # rings of the campus limit (load_perimeter), to refuse a
                                                            # waypoint outside instead of moving it inside
        self.cost = self._cost(slope_deg)
        self._coarse = {}
        self._open = None                                   # the router without closed zones (close)
        self._shut = None                                   # the cells closed
        self._graph = None

    @classmethod
    def from_version(cls, vdir, params=None, route_params=None, planner="grid"):
        import yaml
        from umh_map_builder import products as PRD
        path = navgrid_path(vdir, planner)
        with open(path) as f:
            meta = yaml.safe_load(f)
        if meta.get("format") != FORMAT:
            raise ValueError("%s: format %s, expected %s" % (path, meta.get("format"), FORMAT))
        with np.load(os.path.join(os.path.dirname(path), "navgrid.npz")) as z:
            L = {k: z[k] for k in ("conf", "kind", "clear", "width")}
            ny, nx = L["conf"].shape
            g = GridSpec(float(z["x0"]), float(z["y0"]), float(z["res"]), nx, ny)
        try:
            sg, S = PRD.read_layers(vdir, "traversability", ["slope_deg"], (g.x0, g.y0),
                                    (g.x0 + g.nx * g.res, g.y0 + g.ny * g.res))
            slope = S["slope_deg"] if sg == g else None
        except (OSError, KeyError):
            slope = None
        r = cls(g, L["conf"], L["kind"], L["clear"], L["width"], params, route_params, meta["known_min"],
                meta["use_min"], slope, meta.get("georef"), os.path.basename(os.path.normpath(vdir)),
                os.path.join(vdir, "products", "path_graph", "path_graph.yaml"))
        r.perimeter = load_perimeter(vdir, r.enu)
        for ai in (False, True):
            r.coarse(ai)
        return r

    def _cost(self, slope_deg):
        """Cost per metre of every cell (float16)."""
        p = self.rp
        conf = np.arange(256, dtype=np.float32)
        span = max(self.known_min - self.use_min, 1)
        lack = np.where(conf >= self.known_min, p["w_known"] * (100.0 - conf) / max(100.0 - self.known_min, 1.0),
                        p["w_known"] + p["w_inferred"] * (0.5 + (self.known_min - conf) / span))
        dm = np.arange(256, dtype=np.float32) / 10.0
        near = p["w_clear"] * np.clip(1.0 - dm / p["clear_pref_m"], 0.0, 1.0)
        tight = np.where(dm < p["min_width_m"], p["w_tight"], 0.0)
        c = 1.0 + np.maximum(lack, 0.0).astype(np.float32)[self.conf]
        c += near.astype(np.float32)[self.clear]
        c += tight.astype(np.float32)[self.width]
        if slope_deg is not None:
            c += (p["w_slope"] / 15.0) * np.clip(np.nan_to_num(slope_deg), 0.0, 30.0).astype(np.float32)
        return c.astype(np.float16)

    # -------------------------------------------------------------- levels
    def limit(self, allow_inferred=None):
        """Lowest confidence a route may use."""
        ai = self.p["allow_inferred"] if allow_inferred is None else allow_inferred
        return self.use_min if ai else self.known_min

    def coarse(self, allow_inferred=None):
        lim = self.limit(allow_inferred)
        if lim not in self._coarse:
            if self._open is None:
                self._coarse[lim] = Coarse(self, lim)
            else:
                j, i = self._shut
                k = self._open.conf[j, i] >= lim
                full = self._open.coarse(allow_inferred)
                self._coarse[lim] = full.closed(self, j[k], i[k]) if k.any() else full
        return self._coarse[lim]

    def cell(self, xy):
        g = self.grid
        return int(math.floor((xy[1] - g.y0) / g.res)), int(math.floor((xy[0] - g.x0) / g.res))

    def conf_at(self, xy):
        """Confidence (0 outside the map) of map points (N, 2)."""
        i, j, ok = self.grid.index(np.atleast_2d(np.asarray(xy, float)))
        out = np.zeros(len(ok), np.uint8)
        out[ok] = self.conf[j[ok], i[ok]]
        return out

    def _nearest(self, c, xy, goal=False):
        """The usable ground of the main part nearest to xy: (xy on it, distance, node), or None. A point on a usable cell
        stays where it is. goal (a place to arrive at): where the robot fits whatever its heading (goal_room_m from what is
        not traversable), if there is such a place beside it, at most goal_room_reach_m away; in a narrow path there is not."""
        g = self.grid
        q = np.asarray(xy, float)[:2]
        j, i = self.cell(q)
        r, room = None, int(round(self.rp["goal_room_m"] * 10)) if goal else 0
        if 0 <= j < g.ny and 0 <= i < g.nx and self.conf[j, i] >= c.limit:
            n = c.node_at(j, i)
            if c.main[n]:
                r = q.copy(), 0.0, n
                if self.clear[j, i] >= room:
                    return r
        r = r or self._nearest_cell(c, q)
        if r is None or not room or self.clear[self.cell(r[0])] >= room:
            return r
        j, i = self._around(r[0][None], self.rp["goal_room_reach_m"])
        k = (self.conf[j, i] >= c.limit) & (self.clear[j, i] >= room)
        j, i = j[k], i[k]
        X = np.c_[g.x0 + (i + 0.5) * g.res, g.y0 + (j + 0.5) * g.res]
        t = np.linspace(0.0, 1.0, 21)[:, None]
        for k in np.argsort(np.hypot(*(X - r[0]).T)):           # (on the same side: usable ground all the way to it)
            if c.main[c.node_at(int(j[k]), int(i[k]))] and (self.conf_at(r[0] + t * (X[k] - r[0])) >= c.limit).all():
                return X[k], float(np.hypot(*(X[k] - q))), c.node_at(int(j[k]), int(i[k]))
        return r

    def _nearest_cell(self, c, q):
        """The usable cell of the main part nearest to q: (its xy, distance, node), or None."""
        g = self.grid
        d = np.where(c.main, np.hypot(c.xy[:, 0] - q[0], c.xy[:, 1] - q[1]), np.inf)
        if not len(d) or not np.isfinite(d.min()):
            return None
        j, i = c.cells_of(np.flatnonzero(d <= d.min() + 2.0 * B * g.res))
        X, Y = g.x0 + (i + 0.5) * g.res, g.y0 + (j + 0.5) * g.res
        d = np.hypot(X - q[0], Y - q[1])
        k = int(np.argmin(d))
        return np.array([X[k], Y[k]]), float(d[k]), c.node_at(int(j[k]), int(i[k]))

    def snap(self, xy, allow_inferred=None):
        """The point of the usable ground nearest to xy (map frame), where a route to / from xy starts or ends: the one
        snapping rule for the route manager and the GUI. -> dict(edge (None), s (None), dist_m, xy (2,), driven (it needs
        no permission), conf, ground)."""
        r = self._nearest(self.coarse(allow_inferred), xy, goal=True)
        if r is None:
            return {"edge": None, "s": None, "dist_m": float("inf"), "xy": np.asarray(xy, float)[:2], "driven": False,
                    "conf": 0, "ground": None}
        j, i = self.cell(r[0])
        return {"edge": None, "s": None, "dist_m": r[1], "xy": r[0], "driven": bool(self.conf[j, i] >= self.known_min),
                "conf": int(self.conf[j, i]), "ground": GROUND.get(int(self.kind[j, i]))}

    def snap_distance(self, xy):
        return self.snap(xy, True)["dist_m"]

    # -------------------------------------------------------------- closed zones
    def close(self, zones):
        """This router with the zones (dicts with "points" (K, 2) map xy and "keep" m, see blockage / narrow) closed: no
        route comes closer than keep to their points."""
        if not zones:
            return self
        g = self.grid
        J, I = [], []
        for z in zones:
            P = np.atleast_2d(np.asarray(z["points"], float))
            j, i = self._around(P, z["keep"])
            J.append(j)
            I.append(i)
        key = np.unique(np.concatenate(J).astype(np.int64) * g.nx + np.concatenate(I))
        j, i = key // g.nx, key % g.nx
        k = self.conf[j, i] > 0
        j, i = j[k], i[k]
        r = copy.copy(self)
        r.conf = self.conf.copy()
        r.conf[j, i] = 0
        base = self._open or self
        if self._shut is not None:
            j, i = np.r_[self._shut[0], j], np.r_[self._shut[1], i]
        r._open, r._shut, r._coarse = base, (j, i), {}
        return r

    def _around(self, P, keep):
        """Cells (j, i) whose centre is within keep of a point of P."""
        g = self.grid
        lo, hi = P.min(0) - keep, P.max(0) + keep
        i = np.arange(max(int((lo[0] - g.x0) / g.res), 0), min(int((hi[0] - g.x0) / g.res) + 1, g.nx))
        j = np.arange(max(int((lo[1] - g.y0) / g.res), 0), min(int((hi[1] - g.y0) / g.res) + 1, g.ny))
        J, I = [q.ravel() for q in np.meshgrid(j, i, indexing="ij")]
        if len(J) == 0:
            return J, I
        d, _ = cKDTree(P).query(np.c_[g.x0 + (I + 0.5) * g.res, g.y0 + (J + 0.5) * g.res], distance_upper_bound=keep)
        k = np.isfinite(d)
        return J[k], I[k]

    def adds(self, zone):
        """Whether closing the zone takes usable ground away (it is not closed already)."""
        j, i = self._around(np.atleast_2d(np.asarray(zone["points"], float)), zone["keep"])
        return int((self.conf[j, i] >= self.use_min).sum()) >= self.rp["zone_new_cells"]

    def blockage(self, route, s, cells=None, stuck_at=None):
        """The zone to close for a blockage of the route at arc length s: round the obstacle cells (K, 2) that block it
        (route_core.blocking_cells); with none, or for a robot stuck at arc length stuck_at, round what it has in front."""
        stuck = stuck_at is not None or cells is None or not len(cells)
        if stuck:
            s = (s if stuck_at is None else stuck_at) + self.p["robot_length_m"] / 2.0
        k = route.index_at(s)
        xy = (float(route.x[k]), float(route.y[k]))
        return {"kind": "stuck" if stuck else "obstacle", "x": xy[0], "y": xy[1],
                "points": np.array([xy]) if stuck else np.vstack([np.asarray(cells, float), [xy]]),
                "keep": self.rp["zone_stuck_m" if stuck else "zone_keep_m"]}

    def narrow(self, route, q):
        """The zone to close for a narrow place of the route (path_shape.narrow_places): the cut across it, from obstacle
        to obstacle."""
        a = route.yaw[q["index"]]
        o = np.linspace(-q["right_m"], q["left_m"], 2 + int((q["right_m"] + q["left_m"]) / 0.1))
        return {"kind": "narrow", "x": q["x"], "y": q["y"],
                "points": np.c_[q["x"] - math.sin(a) * o, q["y"] + math.cos(a) * o], "keep": self.rp["zone_cut_m"]}

    def direct(self, a, b):
        """Whether the robot may drive straight from a to b: at most approach_max_m of the line off the grid's ground (conf
        0; closed zones do not count, the robot must get out of them)."""
        a, b = np.asarray(a, float)[:2], np.asarray(b, float)[:2]
        n = max(int(math.ceil(math.hypot(*(b - a)) / 0.05)), 1)
        Q = a + ((np.arange(n) + 0.5) / n)[:, None] * (b - a)
        return float(np.mean((self._open or self).conf_at(Q) == 0)) * math.hypot(*(b - a)) <= self.rp["approach_max_m"]

    def way_out(self, zone, robot_xy):
        """How the robot leaves a blockage: (first leg of the new route or None, the point it is planned from). On the
        grid, straight from the robot."""
        return None, np.asarray(robot_xy, float)[:2]

    # -------------------------------------------------------------- plans
    def plan_via(self, points, allow_inferred=None, mode="via", names=None, line=None, robot=True):
        """Leg by leg through the points (N, 2), each one moved to the nearest usable ground (<= max_snap_m), except the
        first one, the robot (robot False: a point like the others): the route starts where it is, straight to the usable
        ground (see direct). names: one per point for the errors (default 'point <k>'): a routing.RouteError names the
        offending point (its index in .point). line: KD-tree of a line to stay close to (plan_follow)."""
        P = np.asarray(points, float)[:, :2]
        if len(P) < 2:
            raise ValueError("a route needs at least two points")
        names = list(names) if names is not None else ["point %d" % k for k in range(len(P))]
        c = self.coarse(allow_inferred)
        Q, nodes = [], []
        for k in range(len(P)):
            q, n = self._on_ground(c, P, k, names, allow_inferred, robot and k == 0)
            Q.append(q)
            nodes.append(n)
        if line is None:
            D = self._coarse_distance(c.csr, nodes)
        else:
            D = self._line_distance(c, nodes, line)
        legs = []
        for k in range(len(P) - 1):
            if not np.isfinite(D[k][nodes[k + 1]]):
                raise self._cut_off(c, D[k], Q, k, names, line)
            xy = self._fine(c, D[k] + D[k + 1], Q[k], Q[k + 1], line)
            legs.append(self._leg(xy, P[0] if k == 0 and robot else None, allow_inferred))
        r = RC.Route.from_legs(legs, self.version, mode)
        if len(r.x) < 2:
            raise ValueError("%s is already at %s" % (names[0], names[-1]))
        return r

    def _on_ground(self, c, P, k, names, allow_inferred, robot):
        """Point k of a request on the usable ground: (xy, node). With closed zones the robot leaves them by the shortest
        way, and a destination stays where it was on the open map, or at most goal_shift_m from there."""
        if not robot and self.perimeter and not inside(P[k], self.perimeter):
            raise R.RouteError("%s is outside the campus" % names[k], "outside", point=k, name=names[k])
        r = self._nearest(c if self._open is None or robot else self._open.coarse(allow_inferred), P[k], goal=not robot)
        d = float("inf") if r is None else r[1]
        far = self.max_snap_m
        if d <= far and robot and not self.direct(P[k], r[0]):
            far = self.rp["approach_max_m"]
        if d > far:
            raise R.RouteError("%s is %.1f m from the usable ground (max %.1f)" % (names[k], d, far), "snap", max_m=far,
                               point=k, name=names[k], dist_m=d)
        if self._open is None or robot:
            return r[0], r[2]
        s = self._nearest(c, r[0])
        if s is None or s[1] > self.rp["goal_shift_m"]:
            raise self._far(k, names, float("inf") if s is None else s[1])
        return s[0], s[2]

    def _far(self, k, names, d):
        return R.RouteError("%s is %.1f m from the ground still open (max %.1f)" % (names[k], d, self.max_snap_m), "snap",
                            max_m=self.max_snap_m, point=k, name=names[k], dist_m=d)

    def _cut_off(self, c, d, Q, k, names, line):
        """The error for a leg k -> k + 1 that the closed zones (or the limits of a line) cut: it names the point left on
        the smaller part."""
        near = np.isfinite(d) & c.main
        if line is not None or c.cells[near].sum() < 0.5 * c.cells[c.main].sum():
            return R.RouteError("%s and %s: no way left between them" % (names[k], names[k + 1]), "disconnected", point=k,
                                name=names[k])
        return self._far(k + 1, names, float(np.hypot(*(c.xy[near] - Q[k + 1]).T).min()))

    def _line_factor(self, line, xy):
        """Map matching: extra factor of the cost with the distance to the line (inf beyond follow_max_dev_m)."""
        d, _ = line.query(xy, distance_upper_bound=self.p["follow_max_dev_m"])
        return 1.0 + (d / self.p["follow_dev_scale_m"]) ** 2

    @staticmethod
    def _coarse_distance(G, nodes):
        return dijkstra(G, directed=True, indices=nodes)

    def _line_distance(self, c, nodes, line):
        """Distances from the nodes to all the others over those the line lets through (the only ones searched)."""
        f = self._line_factor(line, c.xy).astype(np.float32)
        on = np.isfinite(f)
        out = np.full((len(nodes), c.n), np.inf)
        if not on[nodes].all():
            return out
        sel = np.flatnonzero(on)
        G, f = c.csr[sel][:, sel], f[sel]
        row = np.repeat(np.arange(len(sel), dtype=np.int32), np.diff(G.indptr))
        G = csr_matrix((G.data * 0.5 * (f[row] + f[G.indices]), G.indices, G.indptr), G.shape)
        out[:, sel] = self._coarse_distance(G, np.searchsorted(sel, nodes))
        return out

    def _fine(self, c, total, a, b, line):
        """The route a -> b cell by cell in the band of coarse nodes with a low total cost, straight and rounded:
        (K, 2)."""
        p, g = self.rp, self.grid
        na, nb = c.node_at(*self.cell(a)), c.node_at(*self.cell(b))
        best = float(total[na])
        sel = np.flatnonzero(total <= best * (1.0 + p["band_factor"]) + p["band_extra_m"])
        if c.cells[sel].sum() > p["band_cells_max"]:
            sel = sel[np.argsort(total[sel], kind="stable")]
            k = int(np.searchsorted(np.cumsum(c.cells[sel]), p["band_cells_max"]))
            sel = np.unique(np.r_[np.flatnonzero(total <= best * (1.0 + 1e-6) + 1e-3), sel[:k]])
        j, i = c.cells_of(np.unique(np.r_[sel, na, nb]))
        j0, i0 = int(j.min()) - 2, int(i.min()) - 2
        C = np.full((int(j.max()) - j0 + 3, int(i.max()) - i0 + 3), np.inf, np.float32)
        v = self.cost[j, i].astype(np.float32)
        if line is not None:
            # (a cell of a node inside the limit of the line may be outside it by centimetres: the limit's factor)
            v *= np.minimum(self._line_factor(line, np.c_[g.x0 + (i + 0.5) * g.res, g.y0 + (j + 0.5) * g.res]),
                            1.0 + (self.p["follow_max_dev_m"] / self.p["follow_dev_scale_m"]) ** 2)
        C[j - j0, i - i0] = v
        ja, ia = self.cell(a)
        jb, ib = self.cell(b)
        q, _ = cell_path(C, g.res, (ja - j0, ia - i0), (jb - j0, ib - i0))
        field = CostField(C, g.x0 + i0 * g.res, g.y0 + j0 * g.res, g.res)
        P = np.c_[field.x0 + (q[:, 1] + 0.5) * g.res, field.y0 + (q[:, 0] + 0.5) * g.res]
        P = np.vstack([np.asarray(a, float)[None], P[1:-1], np.asarray(b, float)[None]])
        P = straighten(P, field, p["straight_max_m"], p["w_vertex"])
        return rounded(P, field, p["round_iters"])

    def _leg(self, xy, start, allow_inferred):
        """A leg for Route.from_legs: poses every 0.25 m, from start (the robot) when it is off the usable ground."""
        segs = []
        n0 = 0
        if start is not None and math.hypot(*(xy[0] - start)) > 0.05:
            ap = resample(np.vstack([start, xy[0]]))
            segs.append({"kind": "approach", "edge": None, "length_m": round(float(np.hypot(*(xy[0] - start))), 2)})
            n0 = len(ap) - 1
            xy = np.vstack([ap[:-1], xy])
        if len(xy) < 2:
            xy = np.vstack([xy, xy])
        g = self.grid
        i, j, ok = g.index(xy)
        i, j = np.clip(i, 0, g.nx - 1), np.clip(j, 0, g.ny - 1)
        segs += self._stretches(xy[n0:], self.conf[j, i][n0:], self.kind[j, i][n0:], allow_inferred)
        k = 4                                               # heading from a +-1 m window, as umh_map_builder.routing
        X, Y = np.pad(xy[:, 0], k, mode="edge"), np.pad(xy[:, 1], k, mode="edge")
        yaw = np.arctan2(Y[2 * k:] - Y[:-2 * k], X[2 * k:] - X[:-2 * k])
        return {"x": xy[:, 0], "y": xy[:, 1], "z": np.zeros(len(xy)), "yaw": yaw,
                "corridor_width_m": self.width[j, i] / 10.0, "segments": segs}

    def _stretches(self, xy, conf, kind, allow_inferred):
        """Stretches of a leg by kind of ground: segments {"kind": "ground", "edge": None, "ground": driven | known | seen
        | doubtful | air, "driven": needs no permission, "length_m"}."""
        known = conf >= self.known_min if self.limit(allow_inferred) < self.known_min else np.ones(len(conf), bool)
        cl = np.where(known, np.where(kind == 1, 1, 2), np.where(kind >= 4, kind, 3))
        s = RC.arclen(xy[:, 0], xy[:, 1])
        k = np.flatnonzero(np.r_[True, cl[1:] != cl[:-1]])
        out = []                                            # [class, s0, s1]
        for c, a, b in zip(cl[k].tolist(), s[k].tolist(), np.r_[s[k[1:]], s[-1]].tolist()):
            # a short stretch joins the one before, never across the line that needs permission
            if out and (c == out[-1][0] or (b - a < self.rp["stretch_min_m"] and (c <= 2) == (out[-1][0] <= 2))):
                out[-1][2] = b
            else:
                out.append([c, a, b])
        return [{"kind": "ground", "edge": None, "ground": GROUND[c], "driven": c <= 2, "length_m": round(b - a, 2)}
                for c, a, b in out]

    def plan_follow(self, polyline, allow_inferred=None, start=None, start_name="start"):
        """Map matching of a polyline (N, 2): cheapest route from its first to its last point (or from `start`, named
        start_name in the errors) that stays close to the line; from a start far from it, first to its first point."""
        L = np.asarray(polyline, float)[:, :2]
        if len(L) < 2:
            raise ValueError("a line needs at least two points")
        line = cKDTree(resample(L, 0.5))
        if start is None:
            return self.plan_via([L[0], L[-1]], allow_inferred, "follow", ["line start", "line end"], line, robot=False)
        s0 = np.asarray(start, float)[:2]
        try:
            return self.plan_via([s0, L[-1]], allow_inferred, "follow", [start_name, "line end"], line)
        except R.RouteError:
            a = self.plan_via([s0, L[0]], allow_inferred, "follow", [start_name, "line start"])
            try:
                b = self.plan_via([(a.x[-1], a.y[-1]), L[-1]], allow_inferred, "follow", ["line start", "line end"], line)
            except R.RouteError as e:
                e.point += 1                                # the points of the request: start, line start, line end
                raise
            return RC.Route.from_legs([q.cut(0.0) for q in (a, b)], self.version, "follow")

    def line_points(self, polyline, allow_inferred=None):
        """A line drawn by the operator as stops on the usable ground: (points (K, 2), guides: per point, the piece of the
        line that ends there, (M, 2)). The last point of the line stays as drawn (plan_via moves it, at most max_snap_m)."""
        L = resample(np.asarray(polyline, float)[:, :2], 1.0)
        if len(L) < 2:
            raise ValueError("a line needs at least two points")
        Q, d, at = self._beside(L, self.rp["line_snap_m"], allow_inferred)
        n = max(int(round(self.rp["line_piece_m"])), 2)
        P, guides, a = [], [], 0
        for b in list(range(n, len(L) - n // 2, n)) + [len(L) - 1]:
            last = b == len(L) - 1
            if not last:                                    # the sample nearest to the ground round the end of the piece
                w = np.arange(max(a + 1, b - n // 4), min(b + n // 4, len(L) - 2) + 1)
                b = int(w[np.argmin(d[w])])
                if not np.isfinite(d[b]):
                    continue
            P.append(L[b] if last else Q[at[b]])
            guides.append(L[a:b + 1])
            a = b
        return np.array(P), guides

    def _beside(self, L, near, allow_inferred):
        """Usable ground next to the points L: (its cells (K, 2) map xy, distance of each point to them, inf beyond near,
        and which one it is)."""
        c, g = self.coarse(allow_inferred), self.grid
        lo, hi = L.min(0) - near, L.max(0) + near
        k = c.main & (c.xy[:, 0] > lo[0] - 1) & (c.xy[:, 0] < hi[0] + 1) & (c.xy[:, 1] > lo[1] - 1) & (c.xy[:, 1] < hi[1] + 1)
        if not k.any():
            return np.zeros((0, 2)), np.full(len(L), np.inf), np.zeros(len(L), int)
        j, i = c.cells_of(np.flatnonzero(k))
        Q = np.c_[g.x0 + (i + 0.5) * g.res, g.y0 + (j + 0.5) * g.res]
        d, at = cKDTree(Q).query(L, distance_upper_bound=near)
        return Q, d, at

    def off_ground(self, polyline, allow_inferred=None, tol_m=1.0):
        """The pieces of a drawn line farther than tol_m from the usable ground: [(M, 2)]."""
        L = resample(np.asarray(polyline, float)[:, :2], 0.5)
        _, d, _ = self._beside(L, tol_m, allow_inferred)
        e = np.flatnonzero(np.diff(np.r_[0, (~np.isfinite(d)).astype(np.int8), 0]))
        return [L[max(a - 1, 0):b + 1] for a, b in zip(e[::2], e[1::2])]

    def plan_line(self, start, points, guides, allow_inferred=None, names=None, join=False):
        """Route through the points (see line_points), each leg close to the piece of the line that ends there; the robot
        (start, or None: from the first piece's beginning) drives to the first one its own way, as in plan_via. A point that
        a closed zone took (an obstacle stands on it) is left out. join: the robot was on its way: it joins the line ahead of
        where it is, as far along as it is off it, instead of at its beginning."""
        P, G = [np.asarray(q, float)[:2] for q in points], [np.asarray(q, float) for q in guides]
        names = list(names or ["point %d" % (k + 1) for k in range(len(P))])
        if join and start is not None and len(G[0]) > 2:
            d = np.hypot(*(G[0] - np.asarray(start, float)[:2]).T)
            n = int(np.argmin(d))
            s = RC.arclen(G[0][:, 0], G[0][:, 1])
            G[0] = G[0][min(int(np.searchsorted(s, s[n] + d[n])), len(G[0]) - 2):]
        first = G[0][0] if len(G[0]) > 1 else P[0]
        legs, done, k = [], [], 0                           # done: (from, route, guide, from the robot) of each piece
        if start is not None:
            a = np.asarray(start, float)[:2]
            if math.hypot(*(a - first)) > self.rp["line_snap_m"]:        # to where the line begins
                r = self.plan_via([a, first], allow_inferred, "via", ["the robot", "the beginning of the line"])
                legs.append(r.cut(0.0))
                a = np.array([r.x[-1], r.y[-1]])
            robot = not legs
        else:
            a, robot = first, False
        while k < len(P):
            last = k == len(P) - 1
            try:
                r = self._along(a, P[k], G[k], allow_inferred, names[k], robot)
            except R.RouteError as e:
                if last or e.point == 0:
                    raise
                G[k + 1] = np.vstack([G[k], G[k + 1]])
                k += 1
                continue
            # a piece that ends in a dead end (the line crosses a hedge there) is driven in and out: without that point
            if done and r.length + done[-1][1].length > 1.25 * sum(RC.arclen(q[:, 0], q[:, 1])[-1] for q in (
                    done[-1][2], G[k])) + 5.0:
                a0, r0, g0, rb0 = done[-1]
                g = np.vstack([g0, G[k]])
                try:
                    d = self._along(a0, P[k], g, allow_inferred, names[k], rb0)
                except R.RouteError:
                    d = None
                if d is not None and d.length < 0.8 * (r.length + r0.length):
                    done.pop()
                    a, r, G[k], robot = a0, d, g, rb0
            done.append((a, r, G[k], robot))
            a, robot, k = np.array([r.x[-1], r.y[-1]]), False, k + 1
        return RC.Route.from_legs(legs + [r.cut(0.0) for _, r, _, _ in done], self.version, "via")

    def _along(self, a, b, guide, allow_inferred, name, robot):
        """One leg of plan_line: the cheapest way close to the guide, or without it when there is none."""
        tree = cKDTree(resample(guide, 0.5)) if len(guide) > 1 else None
        for dev in self.rp["line_dev_m"] if tree is not None else ():
            r = copy.copy(self)
            r.p = dict(self.p, follow_max_dev_m=float(dev), follow_dev_scale_m=self.rp["line_scale_m"])
            try:
                return r.plan_via([a, b], allow_inferred, "via", ["the robot" if robot else "the line", name], tree, robot)
            except R.RouteError as e:
                if e.code != "disconnected":
                    raise
        return self.plan_via([a, b], allow_inferred, "via", ["the robot" if robot else "the line", name], robot=robot)

    def plan_edges(self, edge_ids, start=None, allow_inferred=None, start_name="start"):
        """Edge sequence of this version's path graph -> follow its geometry."""
        base = self._open or self
        if base._graph is None:
            if not self.graph_path or not os.path.exists(self.graph_path):
                raise ValueError("edge ids without a path graph: send the geometry instead")
            base._graph = RC.GraphRouter.from_file(self.graph_path)
        return self.plan_follow(base._graph.edges_polyline(edge_ids), allow_inferred, start, start_name)

    # -------------------------------------------------------------- ground for the route shaping
    def ground(self):
        """What path_shape keeps a route on: (grid, confidence of every cell with the closed zones at 0, known_min)."""
        return self.grid, self.conf, self.known_min


def agree(router, L):
    """The layers of the robot's map (cls: changed in place) as the planner's grid sees the ground: free where the grid
    holds ground to drive on that the map does not know, or judged on a few points from afar (the aerial grid). Nothing
    changes with the confirmed grid."""
    from umh_map_builder import traversability as T
    L["cls"][(router.clear > 0) & ((L["cls"] == T.UNKNOWN) | (L["cls"] == T.LETHAL)) & (router.kind != 1)] = T.FREE
    return L


def traversable_masks(router):
    """(ground the robot's body may cover when a route uses the grid, all the traversable ground, cells its centre may be
    on): the cells within half the robot's width of a usable cell, those the grid holds as traversable, the usable ones. The
    masks of path_shape.CSpace.from_layers."""
    hw = router.p["robot_width_m"] / 2.0
    use = router.conf >= router.use_min
    n = int(math.ceil(hw / router.grid.res))
    y, x = np.ogrid[-n:n + 1, -n:n + 1]
    body = ndimage.binary_dilation(use, structure=np.hypot(x, y) * router.grid.res <= hw + 0.5 * router.grid.res)
    free = router.clear > 0
    return (body & free) | use, free | use, use
