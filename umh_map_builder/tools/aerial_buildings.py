#!/usr/bin/env python3
"""Building footprints of an aerial LiDAR as reference data of the absolute anchoring (umh_map_builder/anchoring.py).

  aerial_buildings.py <folder with *.laz> <out.npz> --box E0 N0 E1 N1 [--res 0.5] [--min-area 60]

Points classified as building (ASPRS class 6) on a UTM grid of the tiles' CRS (PNOA-LiDAR: EPSG:25830), holes closed,
small regions dropped. Writes `buildings` (bool, row 0 = south edge) and `grid` (e0, n0, res, width, height); list it in
reference.yaml as buildings: {source, flight_date, file}. Needs laspy with lazrs (PC only)."""
import argparse
import glob
import os

import laspy
import numpy as np
from scipy import ndimage

ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
ap.add_argument("folder")
ap.add_argument("out")
ap.add_argument("--box", type=float, nargs=4, required=True, metavar=("E0", "N0", "E1", "N1"))
ap.add_argument("--res", type=float, default=0.5)
ap.add_argument("--min-area", type=float, default=60.0, help="smallest building (m2)")
a = ap.parse_args()
e0, n0, e1, n1 = a.box
W, H = int(round((e1 - e0) / a.res)), int(round((n1 - n0) / a.res))
m = np.zeros((H, W), bool)
for f in sorted(glob.glob(os.path.join(a.folder, "*.laz"))):
    las = laspy.read(f)
    x, y = np.asarray(las.x), np.asarray(las.y)
    k = (np.asarray(las.classification) == 6) & (x >= e0) & (x < e1) & (y >= n0) & (y < n1)
    m[((y[k] - n0) / a.res).astype(int).clip(0, H - 1), ((x[k] - e0) / a.res).astype(int).clip(0, W - 1)] = True
m = ndimage.binary_opening(ndimage.binary_closing(m, iterations=2), iterations=2)
lab, n = ndimage.label(m)
big = 1 + np.nonzero(ndimage.sum(m, lab, range(1, n + 1)) * a.res ** 2 >= a.min_area)[0]
m = np.isin(lab, big)
np.savez_compressed(a.out, buildings=m, grid=np.array([e0, n0, a.res, W, H], float))
print("%d buildings, %.0f m2 -> %s" % (len(big), m.sum() * a.res ** 2, a.out))
