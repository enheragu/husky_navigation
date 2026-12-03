"""Local occupancy image around the robot for the GUI (ROS-free; Python 3.8+): the live traversability grid
(nav_bringup live layer, OccupancyGrid in the odom frame) resampled into a north-up window of the map frame and encoded
as a palette PNG of a few KB, with the obstacles that the static map does not explain (people, parked things)
highlighted with the route manager's own rule (route_core.explained_by_static).

Pixels: 0 unknown (transparent), 1 free (faint), 2 obstacle the static map knows, 3 unexpected obstacle.
"""
import io
import math

import numpy as np

PALETTE = [(0, 0, 0, 0), (80, 200, 120, 55), (120, 20, 20, 200), (255, 40, 200, 235)]


def encode_png(idx, palette=PALETTE):
    from PIL import Image
    im = Image.fromarray(np.ascontiguousarray(idx, np.uint8), "P")
    pal = []
    for r, g, b, _ in palette:
        pal += [r, g, b]
    im.putpalette(pal + [0] * (768 - len(pal)))
    buf = io.BytesIO()
    im.save(buf, "PNG", optimize=True, transparency=bytes(a for _, _, _, a in palette))
    return buf.getvalue()


def occupancy_window(grid, data, T_map_grid, center_xy, window_m=24.0, res=0.2, static=None):
    """grid: GridSpec of the live grid (its own frame), data (ny, nx) int8 occupancy (-1 unknown, 0..99, 100 lethal),
    T_map_grid: 4x4 pose of the grid frame in the map. Returns (idx (n, n) uint8, row 0 = north, (x0, y0) map corner
    (south-west) of the window, counts dict)."""
    n = int(round(window_m / res))
    x0 = math.floor((center_xy[0] - window_m / 2) / res) * res
    y0 = math.floor((center_xy[1] - window_m / 2) / res) * res
    xs = x0 + (np.arange(n) + 0.5) * res
    ys = y0 + (np.arange(n) + 0.5) * res
    X, Y = np.meshgrid(xs, ys[::-1])                       # row 0 = north
    P = np.c_[X.ravel(), Y.ravel()]
    Ti = np.linalg.inv(T_map_grid)
    Q = P @ Ti[:2, :2].T + Ti[:2, 3]
    i, j, ok = grid.index(Q)
    v = np.full(len(P), -1, np.int16)
    v[ok] = np.asarray(data)[j[ok], i[ok]]
    idx = np.zeros(len(P), np.uint8)
    idx[(v >= 0) & (v < 100)] = 1
    leth = v >= 100
    idx[leth] = 3
    if static is not None and leth.any():
        from nav_bringup.route_core import explained_by_static
        k = np.nonzero(leth)[0]
        idx[k[explained_by_static(P[k], static)]] = 2
    counts = {"lethal": int(leth.sum()), "unexpected": int((idx == 3).sum())}
    return idx.reshape(n, n), (x0, y0), counts


def occupancy_payload(grid, data, T_map_grid, center_xy, enu, window_m=24.0, res=0.2, static=None, stamp=None):
    """The 'occ' payload: PNG bytes + lat/lon bounds [[south, west], [north, east]] for a Leaflet image overlay."""
    idx, (x0, y0), counts = occupancy_window(grid, data, T_map_grid, center_xy, window_m, res, static)
    n = idx.shape[0]
    lat, lon, _ = enu.to_geodetic(np.array([[x0, y0, 0.0], [x0 + n * res, y0 + n * res, 0.0]]))
    return {"png": encode_png(idx), "bounds": [[round(float(lat[0]), 7), round(float(lon[0]), 7)],
                                               [round(float(lat[1]), 7), round(float(lon[1]), 7)]],
            "counts": counts, "stamp": stamp}
