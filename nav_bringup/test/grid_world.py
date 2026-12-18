"""Synthetic navigation grids for the tests and the mission fuzz: the layers of products/navgrid computed from a mask of
traversable cells."""
import numpy as np
from scipy import ndimage

from nav_bringup import grid_router as GR
from umh_map_builder.elevation import GridSpec

FIT_M = 0.385                        # the robot's centre fits this far from what is not traversable (half width + 0.05 m)


def layers(free, res, seen=None, doubtful=None, driven=None, allowed=None):
    """conf, kind, clear, width of a mask of traversable cells: known ground (conf 80), seen (40) and doubtful (10) where the
    masks say, driven (100); nothing outside allowed (the perimeter)."""
    D = ndimage.distance_transform_edt(np.pad(free, 1))[1:-1, 1:-1] * res
    H = np.minimum(D, 12.7)
    for r in np.arange(res, 1.61, res):
        H[(ndimage.distance_transform_edt(D < r) * res <= r) & (D > 0) & (H < r)] = r
    conf, kind = np.full(free.shape, 80, np.uint8), np.full(free.shape, 2, np.uint8)
    for m, c, k in ((seen, 40, 3), (doubtful, 10, 4), (driven, 100, 1)):
        if m is not None:
            conf[m], kind[m] = c, k
    go = D >= FIT_M
    if allowed is not None:
        go &= allowed
    conf[~go] = kind[~go] = 0
    return conf, kind, np.clip(np.round(D * 10), 0, 255).astype(np.uint8), \
        np.clip(np.round(H * 20), 0, 255).astype(np.uint8)


def router(free, x0=0.0, y0=0.0, res=0.2, params=None, route_params=None, georef=None, version="vTEST", graph_path=None,
           **kinds):
    g = GridSpec(x0, y0, res, free.shape[1], free.shape[0])
    conf, kind, clear, width = layers(free, res, **kinds)
    return GR.GridRouter(g, conf, kind, clear, width, params, route_params, georef=georef, version=version,
                         graph_path=graph_path)


def raw(conf, res=0.2):
    """A router on a confidence given cell by cell (no clearance nor width cost)."""
    big = np.full(conf.shape, 200, np.uint8)
    return GR.GridRouter(GridSpec(0.0, 0.0, res, conf.shape[1], conf.shape[0]), conf.astype(np.uint8),
                         np.where(conf > 0, 2, 0).astype(np.uint8), big, big)


def boxes(shape_m, rects, res=0.2):
    """Mask of shape_m = (width, height) that is True inside the rectangles (x0, y0, x1, y1)."""
    m = np.zeros((int(round(shape_m[1] / res)), int(round(shape_m[0] / res))), bool)
    for x0, y0, x1, y1 in rects:
        m[int(round(y0 / res)):int(round(y1 / res)), int(round(x0 / res)):int(round(x1 / res))] = True
    return m
