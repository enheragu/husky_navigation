"""Global path shaping on the static configuration space of a map version (ROS-free; Python 3.8+).

`shape_route` turns the route of the planner (grid_router or the path graph) into a coarse global path that the local
planner refines with what it sees. A graph route follows the zig-zags of the skeleton of the walkable c-space at junctions
and the operator's own track where the walkable area is a swath; a grid route needs little more than the last centimetres
of margin ("graph route" below: the planner's):
- an elastic band on the route polyline inside the static c-space (walkable ground: that of the planner, see
  CSpace.from_layers; in narrow passages the traversable ground, so that the path is centred between the real walls):
  contraction (shortens and smooths), a push away from non-walkable ground while closer than `clear_pref_m`; every
  point keeps >= min(`clear_min_m`, the graph route's own clearance there) from non-walkable ground (never less than
  the graph route had) and stays within `band_m` of the graph route. On the grid it also stays on cells the planner
  may use: the confidence does not fall below what the route had around it (or known_min), and closed zones stay
  closed (`Ground`). Moves are small and every segment is checked, so the band never jumps over an obstacle: the
  topology (the graph's edge sequence) is kept. The start, the waypoints, the goal and points off the walkable ground
  (approach segments) stay put; before the band, graph-route stretches with a static obstacle under the footprint move
  sideways where there is room (`_escape`). Coarse (1 m knots) then fine (route poses) passes; the result is validated
  densely and the graph route is kept when anything fails;
- per pose: clearance to non-walkable ground (`clear`) and to geometric obstacles / unknown ground (`gclear`; cells the
  robot drove are not obstacles there: map artefacts), narrow-passage flags (`narrow`: free width across the path <
  narrow_width_m, each side's free space the smallest within +-narrow_window_m along the path; edges narrower than
  narrow_edge_width_m, door zones; padded by narrow_pad_m), the free width between the obstacles of the static map alone
  (`free`: unknown ground is not a wall; narrow_places: where it is under the autonomy's limit) and the doors on the route
  (crossing arc length; the path crosses a door straight and perpendicular over +-door_straight_m);
- the corridor (where the local planner may go) = walkable ground within corridor_max_half_m of the path and connected
  to it, plus corridor_min_half_m around the path (corridor_interior_grid).
Doors come from the map annotations (<map_root>/annotations/pois.json, kind `puerta`), re-projected onto the version
(load_features)."""
import math
import os

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

from umh_map_builder import pathgraph as PG
from umh_map_builder import traversability as T

SHAPE_DEFAULTS = {
    "enable": True,                 # false: the graph route as is (only the per-pose annotations)
    "walkable": "paved",            # "paved": paved surface or driven (the path graph's rule); "traversable": any known
                                    # non-lethal ground (uncertain surface too)
    "narrow_walkable": "traversable",  # in narrow passages: the c-space of any known non-lethal ground (or driven), so
                                    # the path is centred between the real walls, not inside the walkable strip (indoor
                                    # floors next to the track are often "uncertain" surface); "": as elsewhere
    "clear_pref_m": 1.2,            # preferred clearance robot centre -> non-walkable (half width 0.335 + 0.865)
    "clear_min_m": 0.7,             # kept at least (half width + 0.365), or the graph route's own clearance if smaller
    "floor_window_m": 1.0,          # ... the graph route's clearance taken as the minimum within +-this
    "centre_search_m": 0.4,         # ... and at least the free-space centreline's clearance (best across the path
    "centre_tol_m": 0.06,           #     within +-centre_search_m) minus centre_tol_m (narrow passages: centred)
    "band_m": 3.0,                  # never farther than this from the graph route
    "w_smooth": 0.5,                # elastic band: contraction gain (to the neighbours' midpoint)
    "w_clear": 0.5,                 # ... push gain per metre of clearance deficit
    "max_move_m": 0.05,             # ... per iteration
    "lethal_keep_m": 0.45,          # ... a point never moves closer than this to a static obstacle (also those on
                                    #     driven cells: footprint half width + a cell) unless it already was
    "escape_ramp_m": 1.5,           # graph-route stretches closer than lethal_keep_m to a static obstacle are first
                                    # moved sideways by the smallest offset that clears them (within band_m), ramped in
                                    # and out over this; none (e.g. a threshold across a doorway): kept
    "grad_m": 0.3,                  # ... clearance slope across the path measured over +-this
    "push_smooth_cells": 1.5,       # ... on the clearance field smoothed by a Gaussian of this sigma (cells)
    "relax_iters": 40,              # final contraction-only iterations (removes cell-scale wiggles, same limits)
    "coarse_step_m": 1.0,
    "coarse_iters": 250,
    "fine_iters": 80,
    "narrow_width_m": 1.3,          # narrow passage: free width across the path (geometric obstacles / unknown ground
                                    # on both sides) below this (robot 0.67 + 2 x (TEB's normal 0.2 m + a cell)) ...
    "narrow_window_m": 0.5,         # ... each side's free space the smallest within +-this along the path (half the
                                    #     robot's length: obstacles staggered by less than it flank the body together)
    "narrow_edge_width_m": 0.95,    # ... or a graph edge with a p10 width below this
    "narrow_cover_classes": [],     # ... or a graph edge whose cover_class (products cover layer, when present) is
                                    #     one of these (e.g. [interior])
    "narrow_pad_m": 1.5,            # narrow stretches padded by this (slow down / switch controller before them)
    "narrow_join_m": 10.0,          # narrow places (narrow_places) less than this apart are one: the robot would stop
                                    # again a few metres after the joystick left it
    "door_route_max_m": 2.0,        # a door belongs to the route when the route passes this close to its centre
    "door_straight_m": 1.5,         # the path crosses a door straight and perpendicular over +-this
    "door_zone_m": 3.0,             # narrow mode within this of a door crossing
}
STILL_M = 1e-4                      # a point of the band that moves less in an iteration is at rest
DOOR_KIND = "puerta"


def merged(params):
    p = dict(SHAPE_DEFAULTS)
    p.update(params or {})
    return p


def arclen(P):
    P = np.asarray(P, float)
    return np.r_[0.0, np.cumsum(np.hypot(np.diff(P[:, 0]), np.diff(P[:, 1])))]


# ------------------------------------------------------------------------------------------------ static c-space
def read_static(vdir, lo=None, hi=None):
    """(GridSpec, layers) of a map version's products: traversability cls / surface / reasons (+ cover when the version
    has it) + elevation driven."""
    from umh_map_builder import products as PRD
    g, L = PRD.read_layers(vdir, "traversability", ["cls", "surface", "reasons", "cover"], lo, hi, optional=True)
    _, E = PRD.read_layers(vdir, "elevation", ["driven"], (g.x0, g.y0), (g.x0 + g.nx * g.res, g.y0 + g.ny * g.res))
    L["driven"] = E["driven"]
    return g, L


class CSpace(object):
    """Static configuration space on a grid (map frame): walkable mask W, Dw = distance of each cell to the nearest
    non-walkable cell, Dg = distance to the nearest geometric obstacle / unknown cell (m, cell centres), Do = the same
    without the unknown cells (walls: the obstacles alone; default geo); lethal = the static map's geometric obstacles
    INCLUDING those on driven cells (artefacts / thresholds / steps inside driven edges: walkable for the graph, but the
    band pushes the path away from them where there is room)."""

    def __init__(self, grid, walkable, geo=None, params=None, lethal=None, traversable=None, walls=None):
        self.grid = grid
        self.p = merged(params)
        self.W = np.asarray(walkable, bool)
        self.Dw = (ndimage.distance_transform_edt(self.W) * grid.res).astype(np.float32)
        G = ~self.W if geo is None else np.asarray(geo, bool)
        self.Dg = np.minimum(ndimage.distance_transform_edt(~G) * grid.res, 20.0).astype(np.float32)
        self.Do = self.Dg if walls is None else np.minimum(
            ndimage.distance_transform_edt(~np.asarray(walls, bool)) * grid.res, 20.0).astype(np.float32)
        self.lethal = G if lethal is None else np.asarray(lethal, bool)
        # clearance to every static obstacle (also those on driven cells: steps / thresholds inside driven edges)
        self.Dl = self.Dg if lethal is None else np.minimum(
            ndimage.distance_transform_edt(~self.lethal) * grid.res, 20.0).astype(np.float32)
        # the band's push field: clearance to non-walkable ground and to every static obstacle, smoothed (the walkable
        # edges are rasterised driven cells: a ragged ridge)
        F = np.minimum(self.Dw, self.Dl)
        self.centre = None          # cells the robot's centre may be on (navigation grid), for the detours
        sm = self.p["push_smooth_cells"]
        self.Dws = ndimage.gaussian_filter(F, sm) if sm > 0 else F
        # narrow passages (narrow_walkable): the same fields on the traversable ground
        self.Dt = self.Dts = None
        if traversable is not None:
            self.Dt = (ndimage.distance_transform_edt(np.asarray(traversable, bool)) * grid.res).astype(np.float32)
            F = np.minimum(self.Dt, self.Dl)
            self.Dts = ndimage.gaussian_filter(F, sm) if sm > 0 else F

    @classmethod
    def from_layers(cls, grid, L, params=None, graph_params=None, masks=None):
        """Walkable = the planner's ground: masks = (walkable, traversable in narrow passages, cells for the robot's centre)
        of the navigation grid (grid_router.traversable_masks), or, without it, the path graph's rule (pathgraph.walkable_mask,
        params.walkable); geometric obstacles = lethal for geometry or unknown ground, except cells the robot drove (map
        artefacts on driven paths)."""
        p = merged(params)
        drv = np.asarray(L["driven"]) > 0
        leth = (L["cls"] == T.LETHAL) & ((L["reasons"] & T.R_GEOMETRIC) > 0)
        geo = (leth | (L["cls"] == T.UNKNOWN)) & ~drv
        if masks is not None:
            cs = cls(grid, masks[0], geo, p, lethal=leth, walls=leth & ~drv,
                     traversable=masks[1] if p["narrow_walkable"] == "traversable" else None)
            cs.centre = masks[2]
            return cs
        gp = PG.merged(graph_params)
        gp["walkable"] = p["walkable"]
        W = PG.walkable_mask(grid, L, drv, gp)
        Wt = None
        if p["narrow_walkable"] == "traversable" and p["walkable"] != "traversable":
            Wt = PG.walkable_mask(grid, L, drv, dict(gp, walkable="traversable")) | W
        return cls(grid, W, geo, p, lethal=leth, traversable=Wt, walls=leth & ~drv)

    def _bilinear(self, F, xy, outside=0.0):
        """Bilinear interpolation of a cell-centre field at map points (N, 2); `outside` outside the grid."""
        return self._take(F, self._weights(xy), outside)

    def _weights(self, xy):
        """Where map points (N, 2) fall between the cell centres, for _take on any number of fields."""
        g = self.grid
        xy = np.asarray(xy, float).reshape(-1, 2)
        fx = (xy[:, 0] - g.x0) / g.res - 0.5
        fy = (xy[:, 1] - g.y0) / g.res - 0.5
        i0, j0 = np.floor(fx).astype(np.int64), np.floor(fy).astype(np.int64)
        inside = (i0 >= 0) & (i0 < g.nx - 1) & (j0 >= 0) & (j0 < g.ny - 1)
        i0c = np.minimum(np.maximum(i0, 0), g.nx - 2)
        j0c = np.minimum(np.maximum(j0, 0), g.ny - 2)
        ax = np.minimum(np.maximum(fx - i0c, 0.0), 1.0)
        ay = np.minimum(np.maximum(fy - j0c, 0.0), 1.0)
        return j0c * g.nx + i0c, ax, ay, inside

    def _take(self, F, w, outside=0.0):
        k, ax, ay, inside = w
        nx, Ff = self.grid.nx, F.reshape(-1)
        f00, f10, f01, f11 = Ff[k], Ff[k + 1], Ff[k + nx], Ff[k + nx + 1]
        v = (f00 * (1 - ax) + f10 * ax) * (1 - ay) + (f01 * (1 - ax) + f11 * ax) * ay
        v[~inside] = outside
        return v

    def clear(self, xy, nar=None):
        """Clearance (m) of map points to non-walkable ground (0 outside the grid / off the walkable ground); points
        flagged in nar (bool per point) use the traversable ground of narrow passages when it is loaded."""
        return self._two(self.Dw, self.Dt, xy, nar)

    def _two(self, F, Fn, xy, nar):
        """F at the points, Fn (narrow passages) at the points flagged in nar."""
        return self._two_at(F, Fn, self._weights(xy), nar)

    def _two_at(self, F, Fn, w, nar):
        if nar is None or Fn is None or not np.any(nar):
            return self._take(F, w)
        nar = np.asarray(nar, bool)
        out = np.empty(len(nar))
        for G, m in ((Fn, nar), (F, ~nar)):
            out[m] = self._take(G, tuple(a[m] for a in w))
        return out

    def push(self, xy, nar=None):
        """The band's smoothed push field (walkable or, flagged points, traversable clearance, and static obstacles)."""
        return self._two(self.Dws, self.Dts, xy, nar)

    def gclear(self, xy):
        """Clearance (m) of map points to geometric obstacles / unknown ground."""
        return self._bilinear(self.Dg, xy)

    def oclear(self, xy):
        """Clearance (m) of map points to geometric obstacles alone (unknown ground and outside the map: free)."""
        return self._bilinear(self.Do, xy, outside=20.0)

    def _in(self, mask, xy):
        i, j, ok = self.grid.index(np.atleast_2d(np.asarray(xy, float)))
        out = np.zeros(len(ok), bool)
        out[ok] = mask[j[ok], i[ok]]
        return out

    def walkable_at(self, xy):
        return self._in(self.W, xy)

    def centre_at(self, xy):
        return self._in(self.centre, xy)


class Ground(object):
    """The cells a route of the navigation grid may use (grid_router.GridRouter.ground: grid, confidence with the closed
    zones at 0, known_min)."""

    def __init__(self, grid, conf, known_min):
        self.grid, self.conf, self.known_min = grid, conf, int(known_min)

    def at(self, xy, tol_m=0.0):
        """Confidence at map points (N, 2), 0 outside the grid; tol_m: the best one that close in x and y."""
        g, out = self.grid, None
        for ox, oy in ((0.0, 0.0),) if tol_m <= 0 else ((-1, -1), (-1, 1), (1, -1), (1, 1)):
            i = np.floor((xy[:, 0] + ox * tol_m - g.x0) / g.res).astype(np.int64)
            j = np.floor((xy[:, 1] + oy * tol_m - g.y0) / g.res).astype(np.int64)
            ok = (i >= 0) & (i < g.nx) & (j >= 0) & (j < g.ny)
            v = np.where(ok, self.conf[np.where(ok, j, 0), np.where(ok, i, 0)], 0).astype(np.int32)
            out = v if out is None else np.maximum(out, v)
        return out

    def floor(self, P, half):
        """Confidence each pose of a route (N, 2) keeps: the route's own lowest within +-half poses, at most known_min; 0 only
        where the route itself is off the ground (the approach of a robot that stands off it)."""
        f = np.arange(0.0, 1.0, 0.2)
        Q = P[:-1, None] + f[None, :, None] * (P[1:] - P[:-1])[:, None]
        c = self.at(np.vstack([Q.reshape(-1, 2), P[-1:]]), 0.1)
        c = np.r_[c[:-1].reshape(-1, len(f)).min(1), c[-1]]             # per segment, at its first pose
        off = (c == 0) | np.r_[False, c[:-1] == 0]
        low = ndimage.minimum_filter1d(np.where(c == 0, 255, c), size=2 * half + 3, mode="nearest")
        return np.where(off, 0, np.minimum(low, self.known_min))


# ------------------------------------------------------------------------------------------------ elastic band
def _band(P, floor_pt, floor_seg, movable, cs, p, iters, P0, tree, fracs, nar=None, keep=None, ground=None, cfl=None):
    """Elastic band iterations (odd / even points alternately, so that each moved point's neighbours are fixed while
    it moves). floor_pt (N,): clearance kept by each point; floor_seg (N - 1,): by the segment k -> k + 1; P0 (N, 2):
    the graph route's points of the same indices (band check: the point's own original first, the whole graph route
    through `tree` only when that is not enough). keep (N,): per point, the distance to a static obstacle it does not
    give up (default lethal_keep_m). ground, cfl (N,): the planner's cells and the confidence each point and its segments
    keep."""
    P = np.array(P, float)
    n = len(P)
    idx_all = np.flatnonzero(movable)
    idx_all = idx_all[(idx_all > 0) & (idx_all < n - 1)]
    groups = [idx_all[idx_all % 2 == 0], idx_all[idx_all % 2 == 1]]
    mm, ws, wc, pref, band = p["max_move_m"], p["w_smooth"], p["w_clear"], p["clear_pref_m"], p["band_m"]
    gh = p["grad_m"]
    lk = p["lethal_keep_m"]
    fr = np.asarray(fracs, float)
    nf = len(fr)
    calm = 0
    nar = np.zeros(n, bool) if nar is None else np.asarray(nar, bool)
    again = np.ones(n, bool)        # points to look at: those that moved, or with a neighbour that did, since the last time
    for _ in range(int(iters)):
        moved = 0.0
        for idx in groups:
            idx = idx[again[idx]]
            m = len(idx)
            if m == 0:
                continue
            again[idx] = False
            ni = nar[idx]
            prv, nxt, cur = P[idx - 1], P[idx + 1], P[idx]
            t = nxt - prv
            tl = np.maximum(np.hypot(t[:, 0], t[:, 1]), 1e-9)
            nrm = np.c_[-t[:, 1] / tl, t[:, 0] / tl]
            step = ws * (0.5 * (prv + nxt) - cur)
            w_cur = cs._weights(cur)
            d = cs._two_at(cs.Dw, cs.Dt, w_cur, ni)
            dl_cur = cs._take(cs.Dl, w_cur)
            if wc > 0:
                # clearance slope across the path over +-gh on the smoothed field (~0 on the ridge, where the cell-scale
                # gradient flips sign and would make the band jitter across a narrow passage)
                ss = cs.push(np.r_[cur + gh * nrm, cur - gh * nrm], np.r_[ni, ni])
                gn = (ss[:m] - ss[m:]) / (2.0 * gh)
                # the deficit counts the static obstacles too: bins and trees filled inside the walkable floor do not
                # lower d, and only lethal_keep_m kept the path off them (v0006, 55 routes: 337 m closer than 0.60 m to
                # one with room beside, before 2026-12-09)
                dp = np.minimum(d, dl_cur)
                push = wc * np.maximum(pref - dp, 0.0) * np.minimum(np.maximum(gn, -1.0), 1.0)
                step = step + push[:, None] * nrm
            sl = np.hypot(step[:, 0], step[:, 1])
            step *= (np.minimum(sl, mm) / np.maximum(sl, 1e-12))[:, None]
            cand = cur + step
            # one batched lookup: the candidate, the neighbours, then the samples of its two segments
            Q = [cand, prv, nxt] + [cand + f * (prv - cand) for f in fr] + [cand + f * (nxt - cand) for f in fr]
            w_q = cs._weights(np.concatenate(Q))
            dv = cs._two_at(cs.Dw, cs.Dt, w_q, np.tile(ni, 3 + 2 * nf)).reshape(3 + 2 * nf, m)
            dc = dv[0]
            ok = (dc >= floor_pt[idx]) | (dc >= d - 1e-3)
            if lk > 0:
                # static obstacles: the point keeps lethal_keep_m or never gets closer than it was; a segment between
                # two points that keep it keeps it too (since 2026-12-03: a coarse 1 m chord cut 0.31 m past a lethal
                # cell, predeploy sim seed 106, TEB "trajectory is not feasible"; not between points already closer,
                # in a cluttered passage that froze the band off the centre: more lethal cells under the footprint)
                dlv = cs._take(cs.Dl, w_q).reshape(3 + 2 * nf, m)
                ok &= (dlv[0] >= (lk if keep is None else keep[idx])) | (dlv[0] >= dl_cur - 1e-3)
                if nf:
                    ok &= np.all(dlv[3:3 + nf] >= lk - 1e-3, axis=0) | (np.minimum(dlv[0], dlv[1]) < lk)
                    ok &= np.all(dlv[3 + nf:] >= lk - 1e-3, axis=0) | (np.minimum(dlv[0], dlv[2]) < lk)
            if nf:
                # a segment keeps its floor, or (points still below their floor, moving up to it) the lower of its
                # two ends: it never dips below both
                lo_p = np.minimum(floor_seg[idx - 1], np.minimum(dc, dv[1]) - 1e-3)
                lo_n = np.minimum(floor_seg[idx], np.minimum(dc, dv[2]) - 1e-3)
                ok &= np.all(dv[3:3 + nf] >= lo_p[None], axis=0)
                ok &= np.all(dv[3 + nf:] >= lo_n[None], axis=0)
            if ground is not None:
                # cells below the confidence floor under the point and its segments: none, or fewer than before
                lo_c = np.concatenate([cfl[idx]] + [np.minimum(cfl[idx], cfl[idx - 1])] * nf +
                                      [np.minimum(cfl[idx], cfl[idx + 1])] * nf)
                nb_new = (ground.at(np.concatenate(Q[:1] + Q[3:])) < lo_c).reshape(1 + 2 * nf, m).sum(0)
                if nb_new.any():
                    Qc = [cur] + [cur + f * (prv - cur) for f in fr] + [cur + f * (nxt - cur) for f in fr]
                    ok &= (nb_new == 0) | (nb_new < (ground.at(np.concatenate(Qc)) < lo_c).reshape(1 + 2 * nf, m).sum(0))
            far = np.hypot(*(cand - P0[idx]).T) > band - 0.3
            if far.any():
                dd, _ = tree.query(cand[far])
                ok[np.flatnonzero(far)[dd > band]] = False
            if ok.any():
                moved = max(moved, float(np.max(sl[ok])))
                P[idx[ok]] = cand[ok]
                k = idx[ok & (sl > STILL_M)]
                again[k - 1] = again[k] = again[k + 1] = True
        calm = calm + 1 if moved < 2e-3 else 0
        if calm >= 5:
            break
    return P


def _running_min(a, half):
    if half <= 0:
        return np.asarray(a, float).copy()
    return ndimage.minimum_filter1d(np.asarray(a, float), size=2 * half + 1, mode="nearest")


def door_passes(P, door, p):
    """Every pass of the path P (N, 2) through a door: [(k, lo, hi)], k = the pose nearest to the door's centre, lo .. hi
    = the poses that belong to the pass (between the turns back). One per stretch of the path near the door and, inside
    it, per crossing of the doorway line: the door may close between the way out and the way back, and closed glass is
    invisible to the LiDAR."""
    P = np.asarray(P, float)[:, :2]
    v = P - [door["x"], door["y"]]
    d = np.hypot(v[:, 0], v[:, 1])
    fold = np.zeros(len(P), bool)
    if door.get("heading_deg") is None:
        u, touch = d, np.inf                                  # no doorway line: away from the door's centre and back
        # ... or a fold of the path past the door's nearest point (out-and-back turning just behind the door: the
        # path rises only ~0.25 m from the door before it turns back, too little to tell by the distance alone)
        from nav_bringup import route_core as RC
        sP = np.r_[0.0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
        fold[RC.fold_tips(P, sP, RC.merged({}))] = True
    else:
        h = math.radians(float(door["heading_deg"]))
        u, touch = np.abs(-math.sin(h) * v[:, 0] + math.cos(h) * v[:, 1]), 0.2
    out = []
    for a, b in _runs(d <= p["door_route_max_m"] + 0.5):
        w = u[a:b]
        before, after = np.minimum.accumulate(w), np.minimum.accumulate(w[::-1])[::-1]
        rise = w - np.maximum(before, after)
        turn = ((rise >= 0.25) | (fold[a:b] & (rise >= 0.05))) & (np.maximum(before, after) <= touch)
        cuts = [0] + [int(a + i + np.argmax(w[i:j])) for i, j in _runs(turn)] + [len(P) - 1]
        for lo, hi in zip(cuts[:-1], cuts[1:]):
            i0, i1 = max(lo, a), min(hi + 1, b)
            k = int(i0 + np.argmin(d[i0:i1]))
            if d[k] <= p["door_route_max_m"]:
                out.append((k, lo, hi))
    return out


def _door_anchor(P, s, door, p, cs, k, lo, hi):
    """Indices and positions that make the path cross a door straight and perpendicular on the pass (k, lo, hi) of
    door_passes (or None)."""
    c = np.array([door["x"], door["y"]], float)
    if door.get("heading_deg") is None:
        return None
    h = math.radians(float(door["heading_deg"]))
    n = np.array([-math.sin(h), math.cos(h)])               # doorway line direction (cos h, sin h) rotated +90 deg
    k0, k1 = max(k - 4, lo), min(k + 4, hi)
    if np.dot(P[k1] - P[k0], n) < 0:
        n = -n
    sel = np.flatnonzero(np.abs(s - s[k]) <= p["door_straight_m"])
    sel = sel[(sel > lo) & (sel < hi)]
    if len(sel) == 0:
        return None
    Q = c[None] + (s[sel] - s[k])[:, None] * n[None]
    if np.any(cs.clear(Q, np.ones(len(Q), bool)) < 0.15):
        return None                                           # the marked door is not on walkable ground: no forcing
    return sel, Q


def _turns(P):
    """Absolute heading change (rad) at each interior vertex of a polyline (N - 2,)."""
    d = np.diff(np.asarray(P, float), axis=0)
    h = np.arctan2(d[:, 1], d[:, 0])
    return np.abs((np.diff(h) + np.pi) % (2.0 * np.pi) - np.pi)


def _escape(P0, nrm, cs, p, nar, fixed, ground=None, cfl=None):
    """Graph-route stretches closer than lethal_keep_m to a static obstacle (the footprint on it: e.g. a path-graph
    skeleton across a small step cluster in an open plaza, v0005 edges 135 / 130, predeploy sim seed 106) moved sideways
    by the smallest offset within band_m that keeps every point of the stretch (+- half a robot length) >= lethal_keep_m
    from static obstacles and on walkable ground, ramped in / out over escape_ramp_m. The band cannot do it: those
    points are off the walkable ground (kept as approach segments) and the clearance slope across an obstacle under the
    path is ~0. No offset (a threshold across a doorway, an obstacle filling the passage) or a stretch touching the
    route's ends or a fixed point: kept. Returns (points, number of stretches moved)."""
    lk, ramp = p["lethal_keep_m"], max(p["escape_ramp_m"], 0.25)
    n = len(P0)
    if lk <= 0 or n < 4:
        return P0.copy(), 0
    dl = cs._bilinear(cs.Dl, P0)
    bad = dl < lk
    if not bad.any():
        return P0.copy(), 0
    s = arclen(P0)
    # stretches closer than 2 ramps + a robot length apart move together (one offset)
    runs = []
    for a, b in _runs(bad):
        if runs and s[a] - s[runs[-1][1] - 1] < 2.0 * ramp + 1.0:
            runs[-1] = (runs[-1][0], b)
        else:
            runs.append((a, b))
    fx = np.zeros(n, bool) if fixed is None else np.asarray(fixed, bool)
    P = P0.copy()
    moved = 0
    offs = np.arange(0.1, p["band_m"] - 0.5 + 1e-6, 0.05)
    for a, b in runs:
        s_a, s_b = s[a] - 0.5, s[b - 1] + 0.5
        w = np.zeros(n)
        w[(s >= s_a) & (s <= s_b)] = 1.0
        lo, hi = (s >= s_a - ramp) & (s < s_a), (s > s_b) & (s <= s_b + ramp)
        w[lo] = 0.5 - 0.5 * np.cos(np.pi * (s[lo] - (s_a - ramp)) / ramp)
        w[hi] = 0.5 + 0.5 * np.cos(np.pi * (s[hi] - s_b) / ramp)
        sel = np.flatnonzero(w > 0)
        if sel[0] == 0 or sel[-1] == n - 1 or fx[sel].any():
            continue
        ws, ni = w[sel], (np.zeros(len(sel), bool) if nar is None else np.asarray(nar, bool)[sel])
        # every point keeps lethal_keep_m (ramp points: what they had, if less) and walkable clearance >= the graph
        # route's around the stretch (capped at lethal_keep_m)
        need_l = np.where(ws >= 1.0, lk, np.minimum(lk, dl[sel]))
        ok0 = ~bad[sel]
        d0 = cs.clear(P0[sel], ni)
        need_w = min(lk, float(d0[ok0].min())) if ok0.any() else lk
        need_wp = np.where(ws >= 1.0, need_w, np.minimum(need_w, d0))
        turn_max = np.maximum(_turns(P0[sel[0] - 1:sel[-1] + 2]) + math.radians(10.0), math.radians(30.0))
        best = None
        for o in offs:
            for sg in (1.0, -1.0):
                Q = P0[sel] + (sg * o * ws)[:, None] * nrm[sel]
                Mq = 0.5 * (Q[1:] + Q[:-1])
                dq = cs._bilinear(cs.Dl, np.r_[Q, Mq])
                if np.any(dq < np.r_[need_l, np.minimum(need_l[1:], need_l[:-1])] - 1e-3):
                    continue
                wq = cs.clear(np.r_[Q, Mq], np.r_[ni, ni[1:] | ni[:-1]])
                if np.any(wq < np.r_[need_wp, np.minimum(need_wp[1:], need_wp[:-1])] - 1e-3):
                    continue
                if ground is not None and np.any(ground.at(Q, 0.1) < cfl[sel]):
                    continue
                # no kink: offsets along the normals of a sharp corner fold the polyline (loops, reversals)
                if np.any(_turns(np.r_[P0[sel[0] - 1:sel[0]], Q, P0[sel[-1] + 1:sel[-1] + 2]]) > turn_max):
                    continue
                score = float(dq.min())
                if best is None or score > best[0]:
                    best = (score, Q)
            if best is not None:
                break
        if best is not None:
            P[sel] = best[1]
            moved += 1
    return P, moved


def shape_polyline(P0, cs, params=None, fixed=None, doors=(), nar=None, ground=None):
    """Shaped polyline (N, 2) for a route polyline P0 (N, 2, poses ~0.25 m apart): same number of points, index k
    still corresponds to P0[k] (for the per-pose attributes). fixed: bool (N,) points that must not move; ground: the
    planner's cells (Ground). Returns (P, info dict)."""
    p = merged(params)
    P0 = np.asarray(P0, float)[:, :2]
    n = len(P0)
    info = {"shaped": False, "reason": ""}
    if n < 4:
        info["reason"] = "too short"
        return P0.copy(), info
    s0 = arclen(P0)
    step = max(s0[-1] / max(n - 1, 1), 1e-3)
    nar = np.zeros(n, bool) if nar is None else np.asarray(nar, bool)
    t = np.gradient(P0, axis=0)
    t /= np.maximum(np.hypot(t[:, 0], t[:, 1]), 1e-9)[:, None]
    nrm = np.c_[-t[:, 1], t[:, 0]]
    # the graph route off static obstacles under it first (Pe: the band's start and the floors' reference; P0 stays
    # the band_m reference)
    win = int(round(p["floor_window_m"] / step))
    cfl = None if ground is None else ground.floor(P0, win)
    Pe, info["escaped"] = _escape(P0, nrm, cs, p, nar, fixed, ground, cfl)
    D0 = cs.clear(Pe, nar)
    # clearance each point keeps: clear_min_m, or less where the graph route had less (within +-floor_window_m) -
    # but in a narrow passage at least the free-space centreline's (the best clearance across the path within
    # +-centre_search_m, minus centre_tol_m): the band moves the path to the centreline, never back to the old track
    offs = np.arange(-p["centre_search_m"], p["centre_search_m"] + 1e-6, 0.1)
    best = np.max(np.stack([cs.clear(Pe + o * nrm, nar) for o in offs]), axis=0)
    track = _running_min(D0, win)
    centre = _running_min(best, win) - p["centre_tol_m"]
    floor = np.clip(np.minimum(p["clear_min_m"], np.maximum(track, centre)) - 0.02, 0.0, None)
    fx = np.zeros(n, bool) if fixed is None else np.asarray(fixed, bool).copy()
    fx[[0, -1]] = True
    fx |= D0 < 0.05                                           # off the walkable ground (approach segments): kept
    P = Pe.copy()
    door_info = []
    for dr, ps in [(dr, ps) for dr in doors or () for ps in door_passes(P, dr, p) or [None]]:
        a = None if ps is None else _door_anchor(P, s0, dr, p, cs, *ps)
        if a is None:
            door_info.append({"name": dr.get("name"), "anchored": False})
            continue
        sel, Q = a
        P[sel] = Q
        fx[sel] = True
        floor[sel] = np.minimum(floor[sel], cs.clear(Q, nar[sel]) - 0.02)
        door_info.append({"name": dr.get("name"), "anchored": True})
    info["doors"] = door_info
    tree = cKDTree(P0)
    # coarse knots
    k = max(int(round(p["coarse_step_m"] / step)), 1)
    knots = np.unique(np.r_[np.arange(0, n, k), np.flatnonzero(fx), n - 1])
    fl_k = floor[knots]
    seg = np.array([floor[a:b + 1].min() for a, b in zip(knots[:-1], knots[1:])]) if len(knots) > 1 else np.zeros(0)
    Pk = _band(P[knots], fl_k, seg, ~fx[knots], cs, p, p["coarse_iters"], P0[knots], tree,
               tuple(np.arange(1, 10) / 10.0), nar[knots], None, ground, None if cfl is None else cfl[knots])
    # back to every pose (linear in the index between knots), then the fine pass
    lk = p["lethal_keep_m"]
    for a, b, A, B in zip(knots[:-1], knots[1:], Pk[:-1], Pk[1:]):
        if b - a > 1:
            f = (np.arange(a + 1, b) - a) / float(b - a)
            C = A[None] + f[:, None] * (B - A)[None]
            if lk > 0:
                # the chord cuts closer to a static obstacle than lethal_keep_m / the route's own points (a bend round
                # it, e.g. an escape ramp): the points shifted with their knots instead
                ref = P[a + 1:b]
                if np.any(cs._bilinear(cs.Dl, C) < np.minimum(lk, cs._bilinear(cs.Dl, ref)) - 1e-3):
                    C = ref + (1.0 - f)[:, None] * (A - P[a])[None] + f[:, None] * (B - P[b])[None]
            P[a + 1:b] = np.where(fx[a + 1:b, None], P[a + 1:b], C)
    P[knots] = Pk
    seg_f = np.minimum(floor[:-1], floor[1:])
    P = _band(P, floor, seg_f, ~fx, cs, p, p["fine_iters"], P0, tree, (0.5,), nar, None, ground, cfl)
    if p["relax_iters"] > 0:
        # contraction only: it keeps the margin to static obstacles the push won (up to clear_min_m), else it pulls
        # the bends back to lethal_keep_m
        keep = np.clip(cs._bilinear(cs.Dl, P), lk, p["clear_min_m"]) if lk > 0 else None
        P = _band(P, floor, seg_f, ~fx, cs, dict(p, w_clear=0.0), p["relax_iters"], P0, tree, (0.5,), nar, keep, ground,
                  cfl)
    lim = _running_min(np.minimum(floor, D0), win) - 0.03
    # static obstacles: lethal_keep_m, or what the (escaped) graph route had within +-floor_window_m if less. The band
    # keeps it per point, but the coarse knots' chords (interpolated to every pose) can cut past an obstacle: the
    # predeploy sim seed 106 route passed 0.31 m from a lethal cell after the escape, TEB "trajectory is not feasible"
    # (looked up at the nearest point of the escaped route sampled every 5 cm: an obstacle under the graph route is a
    # point, the index of a shaped point drifts along the route)
    liml = None
    if p["lethal_keep_m"] > 0:
        Ped = resample(Pe, 0.05)[0]
        liml = (cKDTree(Ped), _running_min(np.minimum(p["lethal_keep_m"], cs._bilinear(cs.Dl, Ped)),
                                           int(round(p["floor_window_m"] / 0.05))) - 0.06)
    info["repaired"] = 0
    for _ in range(4):
        bad, why = validate(P, lim, cs, p, tree, nar, liml, ground, cfl)
        if not len(bad):
            info["shaped"] = True
            return P, info
        # back to the graph route around the bad stretches (+-2 m, blended over 1 m on each side)
        w = np.zeros(n)
        for b in bad:
            w[max(b - 2 * win, 0):b + 2 * win + 2] = 1.0
        ramp = np.r_[np.linspace(0, 1, win + 2)[1:-1], 1.0, np.linspace(1, 0, win + 2)[1:-1]]
        w = np.clip(np.maximum(w, np.convolve(w, ramp / ramp.max(), "same") / max(win, 1)), 0.0, 1.0)
        P = (1.0 - w[:, None]) * P + w[:, None] * Pe
        info["repaired"] += len(bad)
    info["reason"] = why
    if info["escaped"] and not len(validate(Pe, lim, cs, p, tree, nar, liml, ground, cfl)[0]):
        info["shaped"] = True                     # the band failed: the escaped graph route (off the obstacles) as is
        info["band_failed"] = why
        return Pe, info
    return P0.copy(), info


def validate(P, lim, cs, p, tree, nar=None, liml=None, ground=None, cfl=None):
    """Dense check of a shaped polyline (same indexing as the graph route): every sample of segment k keeps lim[k]
    (the floor / the graph route's own clearance within +-floor_window_m, less a tolerance) from non-walkable ground,
    liml (if given: (KD-tree of the reference route, per-point floor)) from static obstacles at the nearest reference
    point, stays within band_m of the graph route and, with ground, on cells of the confidence cfl[k] (0.1 m of
    tolerance: half a cell). Returns (indices of the bad segments, reason)."""
    A, B = P[:-1], P[1:]
    L = np.hypot(*(B - A).T)
    m = np.maximum(np.ceil(L / 0.05).astype(int), 1)
    rep = np.repeat(np.arange(len(A)), m)
    f = np.concatenate([np.arange(q) / float(q) for q in m])
    Q = A[rep] + f[:, None] * (B - A)[rep]
    ns = None if nar is None else (nar[:-1] | nar[1:])[rep]
    bad = cs.clear(Q, ns) < np.minimum(lim[:-1], lim[1:])[rep]
    if liml is not None:
        bad |= cs._bilinear(cs.Dl, Q) < liml[1][liml[0].query(Q)[1]]
    dd, _ = tree.query(Q)
    bad |= dd > p["band_m"] + 0.15
    if ground is not None:
        bad |= ground.at(Q, 0.1) < np.minimum(cfl[:-1], cfl[1:])[rep]
    if not bad.any():
        return [], ""
    q = Q[np.argmax(bad)]
    return np.unique(rep[bad]), "clearance below the planned route's, off its ground or off the band at (%.1f, %.1f)" % (
        q[0], q[1])


# ------------------------------------------------------------------------------------------------ route
def resample(P, step=0.25):
    s = arclen(P)
    if s[-1] < 1e-6:
        return P[:1].copy(), np.zeros(1)
    m = max(2, int(math.ceil(s[-1] / step)) + 1)
    si = np.linspace(0, s[-1], m)
    return np.c_[np.interp(si, s, P[:, 0]), np.interp(si, s, P[:, 1])], si


def heading(X, Y, k=4):
    """Heading from a +-k pose window (like umh_map_builder.routing)."""
    Xp = np.r_[np.full(k, X[0]), X, np.full(k, X[-1])]
    Yp = np.r_[np.full(k, Y[0]), Y, np.full(k, Y[-1])]
    return np.arctan2(Yp[2 * k:] - Yp[:-2 * k], Xp[2 * k:] - Xp[:-2 * k])


def _runs(mask):
    """[(i0, i1)] half-open runs of True."""
    m = np.r_[False, np.asarray(mask, bool), False]
    d = np.diff(m.astype(int))
    return list(zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1)))


def side_extents(cs, xy, yaw, max_m=2.0, step=0.05, clear=None):
    """Free space to the left / right of each pose up to the first geometric obstacle / unknown ground (m, capped);
    clear: another clearance than cs.gclear (cs.oclear: up to the first geometric obstacle)."""
    clear = clear or cs.gclear
    nrm = np.c_[-np.sin(yaw), np.cos(yaw)]
    offs = np.arange(0.0, max_m + 1e-6, step)
    out = []
    for sgn in (1.0, -1.0):
        Q = xy[:, None, :] + sgn * offs[None, :, None] * nrm[:, None, :]
        hit = clear(Q.reshape(-1, 2)).reshape(len(xy), len(offs)) <= 0.1          # ~ the obstacle's surface
        out.append(np.where(hit.any(1), offs[np.argmax(hit, 1)], max_m))
    return out[0], out[1]


def annotate(route, cs, params=None, doors=()):
    """Per-pose clearances, narrow flags and doors of a Route (in place)."""
    p = merged(params)
    xy = np.c_[route.x, route.y]
    n = len(xy)
    route.clear = cs.clear(xy) if cs is not None else np.full(n, np.nan)
    route.gclear = cs.gclear(xy) if cs is not None else np.full(n, np.nan)
    route.side_l = route.side_r = route.free_l = route.free_r = np.full(n, np.nan)
    raw = np.zeros(n, bool)
    if cs is not None and n > 1:
        route.side_l, route.side_r = side_extents(cs, xy, route.yaw)
        route.free_l, route.free_r = side_extents(cs, xy, route.yaw, clear=cs.oclear)
        # each side's smallest free space within +-narrow_window_m (before 2026-12-03 per pose: two obstacles staggered
        # along the path, one on each side, were never seen as a passage; predeploy sim seed 105, v0005 (213, 76))
        h = int(round(p["narrow_window_m"] / max(float(np.median(np.diff(route.s))), 1e-3)))
        # a pose ON an obstacle (a graph edge across a bin in a plaza) has no free space across it but is no passage
        # either: its neighbours tell (else the detour round the bin would be limited to narrow_detour_half_m)
        on = route.gclear <= 0.1
        sl, sr = np.where(on, np.inf, route.side_l), np.where(on, np.inf, route.side_r)
        raw |= (_running_min(sl, h) + _running_min(sr, h)) < p["narrow_width_m"]
    if route.segments and len(route.seg_s0):
        for j, sg in enumerate(route.segments):
            w = sg.get("width_p10_m")
            cov = sg.get("cover_class")
            if sg.get("kind") == "edge" and ((w is not None and w < p["narrow_edge_width_m"]) or
                                             (cov is not None and cov in (p["narrow_cover_classes"] or ()))):
                s1 = route.seg_s0[j + 1] if j + 1 < len(route.seg_s0) else route.length
                raw |= (route.s >= route.seg_s0[j]) & (route.s <= s1)
    route.doors = []
    for dr in doors or ():
        for i, (k, _, _) in enumerate(door_passes(xy, dr, p)):
            sd = float(route.s[k])
            q = dict(dr)
            q.update({"s": sd, "dist_m": round(float(np.hypot(route.x[k] - dr["x"], route.y[k] - dr["y"])), 2),
                      "index": k, "pass": i})
            route.doors.append(q)
            raw |= np.abs(route.s - sd) <= p["door_zone_m"]
    route.doors.sort(key=lambda q: q["s"])
    narrow = raw.copy()
    if raw.any() and p["narrow_pad_m"] > 0:
        for a, b in _runs(raw):
            narrow |= (route.s >= route.s[a] - p["narrow_pad_m"]) & (route.s <= route.s[b - 1] + p["narrow_pad_m"])
    route.narrow = narrow
    route.narrow_core = raw
    return route


def narrow_places(route, limit_m, doors=(), params=None):
    """Stretches of an annotated route with less free width than limit_m (Route.free), except at marked doors (+-
    door_straight_m: their own logic crosses them): [{"s", "s1" (arc lengths), "index", "x", "y" (the narrowest pose),
    "width_m", "left_m", "right_m" (the free width and its two sides there), "need_m", "edge" (None on the grid), "at"}].
    "at": "start" / "goal" / "waypoint", the route starts / ends / has a waypoint inside it; "link", it is on an approach off
    the planner's ground or on the way back to the node behind the robot; None, the only ones another route can go round."""
    if limit_m <= 0 or not np.isfinite(route.free).all():
        return []
    p = merged(params)
    xy = np.c_[route.x, route.y]
    low = route.free < limit_m - 1e-6
    for dr in doors or ():
        for k, _, _ in door_passes(xy, dr, p):
            low &= np.abs(route.s - route.s[k]) > p["door_straight_m"]
    out = []
    for a, b in _runs(low):
        k = int(a + np.argmin(route.free[a:b]))
        sg = route.segment_at(route.s[k]) or {}
        at = "start" if a == 0 else "goal" if b == len(low) else \
            "waypoint" if any(a <= j < b for j in route.anchors) else \
            "link" if sg.get("kind", "approach") == "approach" or sg.get("back") else None
        out.append({"s": float(route.s[a]), "s1": float(route.s[b - 1]), "index": k, "x": float(route.x[k]),
                    "y": float(route.y[k]), "need_m": float(limit_m), "width_m": round(float(route.free[k]), 2),
                    "left_m": float(route.free_l[k]), "right_m": float(route.free_r[k]), "edge": sg.get("edge"), "at": at})
    return out


def join_places(places, gap_m):
    """narrow_places less than gap_m apart as one, with the width of the narrowest (never the one the route starts in: the
    robot drives out of it and stops before the next)."""
    out = []
    for q in places:
        if out and out[-1]["at"] != "start" and q["s"] - out[-1]["s1"] < gap_m:
            a = out[-1]
            out[-1] = dict(min(a, q, key=lambda k: k["width_m"]), s=a["s"], s1=q["s1"], at=q["at"] or a["at"])
        else:
            out.append(q)
    return out


def shape_route(route, cs, params=None, doors=(), log=None, ground=None):
    """The shaped Route (a new object; segments / anchors / map version kept) with its annotations; the planned route
    as is when shaping is off, there is no c-space or the shaped path fails validation. ground: GridRouter.ground() of the
    router that planned it (None: the path graph)."""
    from nav_bringup import route_core as RC
    p = merged(params)
    if cs is None or not p["enable"] or len(route.x) < 4:
        r = route.copy() if hasattr(route, "copy") else route
        r.shape_info = {"shaped": False, "reason": "off" if cs is None or not p["enable"] else "too short"}
        return annotate(r, cs, p, doors)
    P0 = np.c_[route.x, route.y]
    fixed = np.zeros(len(P0), bool)
    for a in getattr(route, "anchors", []) or []:
        fixed[int(a)] = True
    nar = None
    if cs.Dt is not None:            # narrow passages of the graph route: shaped on the traversable ground
        nar = annotate(route.copy(), cs, p, doors).narrow
    P, info = shape_polyline(P0, cs, p, fixed, doors, nar, None if ground is None else Ground(*ground))
    if not info["shaped"]:
        if log and info.get("reason") not in ("", "too short"):
            log("route shaping skipped: %s" % info["reason"])
        r = route.copy()
        r.shape_info = info
        return annotate(r, cs, p, doors)
    # resample at 0.25 m keeping the correspondence to the graph route (original arc length per pose)
    s_old = route.s
    sP = arclen(P)
    Q, si = resample(P, 0.25)
    kf = np.interp(si, sP, np.arange(len(P), dtype=float))      # fractional index into the graph route
    s_map = np.interp(kf, np.arange(len(P), dtype=float), s_old)
    z = np.interp(s_map, s_old, np.where(np.isfinite(route.z), route.z, 0.0))
    width = 2.0 * cs.clear(Q)
    # segment starts on the new arc length
    seg_s0 = np.interp(route.seg_s0, s_map, si) if len(route.seg_s0) else route.seg_s0
    anchors = []
    for a in getattr(route, "anchors", []) or []:
        anchors.append(int(np.argmin(np.abs(kf - a))))
    r = RC.Route(Q[:, 0], Q[:, 1], z, heading(Q[:, 0], Q[:, 1]), width, route.segments, route.map_version,
                 route.mode, seg_s0=seg_s0, anchors=anchors)
    info["length_graph_m"] = round(float(route.length), 2)
    info["length_m"] = round(float(r.length), 2)
    r.shape_info = info
    return annotate(r, cs, p, doors)


# ------------------------------------------------------------------------------------------------ corridor
def corridor_interior_grid(cs, route, grid, T_grid_map, s_lo, s_hi, min_half, max_half):
    """Corridor on any grid whose frame is T_grid_map * map (bool (ny, nx)): walkable ground within max_half of the
    route poses in [s_lo, s_hi] that is connected to the path, plus every cell within min_half of the path."""
    m = (route.s >= s_lo) & (route.s <= s_hi)
    out = np.zeros(grid.shape, bool)
    if m.sum() < 1:
        return out
    R = np.c_[route.x[m], route.y[m]]
    Xc, Yc = grid.centers()
    C = np.c_[Xc.ravel(), Yc.ravel()]
    Ti = np.linalg.inv(T_grid_map)
    Cm = C @ Ti[:2, :2].T + Ti[:2, 3]                                   # cell centres in the map frame
    d, _ = cKDTree(R).query(Cm, distance_upper_bound=max_half + 0.5)
    inner = (d <= min_half).reshape(grid.shape)
    cand = (d <= max_half) & cs.walkable_at(Cm)
    cand = cand.reshape(grid.shape) | inner
    lab, nl = ndimage.label(cand, np.ones((3, 3), bool))
    if nl == 0:
        return inner
    keep = np.zeros(nl + 1, bool)
    keep[np.unique(lab[inner])] = True
    keep[0] = False
    return keep[lab]


# ------------------------------------------------------------------------------------------------ annotations
def load_features(path, vdir, enu=None, version=None):
    """Doors (POI kind puerta) of the map annotations file, placed on the map version vdir (re-projected through the points'
    keyframe anchors, else lat / lon): list of dicts with x, y (map frame), name, id, heading_deg (doorway line, rotated with
    the re-projection), width_m, door (auto | manual | None) and glass (bool)."""
    from umh_map_builder import annotations as A
    if not path or not os.path.exists(path):
        return []
    doc = A.load(path)
    version = version or os.path.basename(os.path.normpath(vdir))
    kfs = None
    doors = []
    for q in doc.get("pois", []):
        if q.get("deleted") or q.get("kind") != DOOR_KIND:
            continue
        if q.get("map_version") == version and q.get("x") is not None:
            x, y, dyaw = float(q["x"]), float(q["y"]), 0.0
        else:
            if kfs is None:
                kfs = A.keyframes(vdir)
            r = A.reproject(q, kfs, enu)
            if r["x"] is None:
                continue
            x, y, dyaw = r["x"], r["y"], r["dyaw_deg"]
        h = q.get("heading_deg")
        doors.append({"id": q.get("id"), "name": q.get("name") or q.get("id"), "x": x, "y": y,
                      "heading_deg": None if h is None else float(h) + dyaw, "width_m": q.get("width_m"),
                      "door": q.get("door"), "glass": bool(q.get("glass"))})
    return doors


# ------------------------------------------------------------------------------------------------ metrics
def path_metrics(x, y, cs=None, win_m=1.0):
    """Length, heading changes and clearances of a polyline (poses ~0.25 m apart): turn_deg_per_10m = total absolute
    heading change (heading over +-win_m / 2) per 10 m; zigzags_per_100m = sign changes of the turn direction with
    > 5 deg turned in between; curv_p95 (1 / m); clear_min / clear_p5 (to non-walkable ground) and gclear_min (to
    geometric obstacles) when a c-space is given."""
    P = np.c_[np.asarray(x, float), np.asarray(y, float)]
    s = arclen(P)
    L = float(s[-1])
    out = {"length_m": round(L, 2)}
    if len(P) < 5 or L < 1.0:
        return out
    Q, si = resample(P, 0.25)
    k = max(int(round(win_m / 2 / 0.25)), 1)
    h = np.unwrap(heading(Q[:, 0], Q[:, 1], k))
    dh = np.diff(h)
    out["turn_deg_per_10m"] = round(float(np.degrees(np.abs(dh).sum()) / L * 10.0), 2)
    curv = np.abs(dh) / 0.25
    out["curv_p95"] = round(float(np.percentile(curv, 95)), 3)
    # zig-zags: direction reversals of the turning with >= 5 deg turned in each run
    sgn, acc, flips, last = 0, 0.0, 0, 0
    for v in dh:
        sv = 1 if v > 1e-4 else (-1 if v < -1e-4 else 0)
        if sv == 0:
            continue
        if sv == sgn or sgn == 0:
            acc += abs(v)
            sgn = sv
        else:
            if acc >= math.radians(5.0):
                if last and last != sgn:
                    flips += 1
                last = sgn
            sgn, acc = sv, abs(v)
    out["zigzags_per_100m"] = round(flips / L * 100.0, 2)
    if cs is not None:
        d = cs.clear(Q)
        g = cs.gclear(Q)
        out["clear_min_m"] = round(float(d.min()), 3)
        out["clear_p5_m"] = round(float(np.percentile(d, 5)), 3)
        out["gclear_min_m"] = round(float(g.min()), 3)
        out["frac_clear_below_0p6"] = round(float(np.mean(d < 0.6)), 3)
        out["frac_off_walkable"] = round(float(np.mean(d < 0.05)), 4)
        hq = heading(Q[:, 0], Q[:, 1], k)
        l, r = side_extents(cs, Q, hq)
        out["frac_narrow"] = round(float(np.mean(l + r < SHAPE_DEFAULTS["narrow_width_m"])), 3)
        sw = T.sweep_footprint(np.c_[Q, hq], cs.grid, 0.99, 0.67)
        out["lethal_cells_in_footprint"] = int((sw & cs.lethal).sum())
    return out
