"""Local images around the robot for the GUI (ROS-free; Python 3.8+), north-up windows of the map frame encoded as
palette PNGs of a few KB:
- occupancy: the live traversability grid (nav_bringup live layer, OccupancyGrid in the odom frame) with the obstacles
  that the static map does not explain (people, parked things) highlighted with the route manager's own rule
  (route_core.explained_by_static). Pixels: 0 unknown (transparent), 1 free (faint), 2 obstacle the static map knows,
  3 unexpected obstacle;
- LiDAR: the live layer's fine near zone (/nav/live_traversability/near, nav_bringup.near_cloud) at 5 cm, each pixel
  coloured by the height of the lowest point there (what the robot would meet first). Pixels: 0 nothing, 1..4 the
  height classes of LIDAR_CLASSES, 5 a dark rim. In the image every point is grown by one pixel and ringed by the rim:
  at the map's closest zoom a pixel is ~1/2 screen pixel, so single walls would fade over the colours of the map.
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


LIDAR_CLASSES = (0.30, 0.60, 0.90)          # upper bounds (m over the floor) of classes 1..3; class 4 above
LIDAR_PALETTE = [(0, 0, 0, 0), (255, 90, 54, 255), (255, 176, 0, 255), (63, 208, 255, 255), (178, 141, 255, 255),
                 (15, 15, 20, 170)]


def lidar_window(points_map, center_xy, window_m=10.0, res=0.05):
    """points_map (N, 3): map x y and the height over the floor. Returns (idx (n, n) uint8, row 0 = north, (x0, y0)
    map corner (south-west) of the window): per pixel the class of the lowest point in it (0: none)."""
    n = int(round(window_m / res))
    x0 = math.floor((center_xy[0] - window_m / 2) / res) * res
    y0 = math.floor((center_xy[1] - window_m / 2) / res) * res
    P = np.asarray(points_map, float).reshape(-1, 3)
    i = np.floor((P[:, 0] - x0) / res).astype(np.int64)
    j = np.floor((P[:, 1] - y0) / res).astype(np.int64)
    ok = (i >= 0) & (i < n) & (j >= 0) & (j < n)
    cls = (np.searchsorted(np.asarray(LIDAR_CLASSES), P[ok, 2]) + 1).astype(np.uint8)
    idx = np.full(n * n, 255, np.uint8)
    np.minimum.at(idx, (n - 1 - j[ok]) * n + i[ok], cls)          # row 0 = north
    idx[idx == 255] = 0
    return idx.reshape(n, n), (x0, y0)


def _shifts(a, fill):
    """The 9 copies of a 2-D array shifted by -1..1 pixels in both axes (fill at the borders)."""
    P = np.pad(a, 1, constant_values=fill)
    n, m = a.shape
    return [P[1 + di:1 + di + n, 1 + dj:1 + dj + m] for di in (-1, 0, 1) for dj in (-1, 0, 1)]


def lidar_image(idx):
    """The drawn image of lidar_window's classes: each point grown by one pixel (the lowest class wins) and ringed by
    one pixel of rim (5)."""
    c = np.where(idx > 0, idx, 255).astype(np.uint8)
    g = np.minimum.reduce(_shifts(c, 255))
    ring = np.logical_or.reduce(_shifts(g < 255, False)) & (g == 255)
    out = np.where(g < 255, g, 0).astype(np.uint8)
    out[ring] = 5
    return out


def lidar_payload(points_map, center_xy, enu, window_m=10.0, res=0.05, stamp=None):
    """The 'lidar' payload: PNG bytes (lidar_image) + lat/lon bounds [[south, west], [north, east]] + the number of
    points."""
    idx, (x0, y0) = lidar_window(points_map, center_xy, window_m, res)
    n = idx.shape[0]
    idx = lidar_image(idx)
    lat, lon, _ = enu.to_geodetic(np.array([[x0, y0, 0.0], [x0 + n * res, y0 + n * res, 0.0]]))
    return {"png": encode_png(idx, LIDAR_PALETTE), "bounds": [[round(float(lat[0]), 7), round(float(lon[0]), 7)],
                                                               [round(float(lat[1]), 7), round(float(lon[1]), 7)]],
            "n": int(len(points_map)), "stamp": stamp}
