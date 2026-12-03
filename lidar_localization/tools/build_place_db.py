#!/usr/bin/env python3
"""Builds the place database (Scan Context descriptors + map poses of the keyframes) of a map version.

  build_place_db.py --map-root <maps/umh> [--version vNNNN|LATEST] --out <placedb.npz>

Uses the builder's per-session descriptor cache (<map_root>/cache/<fingerprint>/scancontext_v2.npz) when present,
else the sessions' range images (session paths from the version's manifest). The node builds it on start-up when
~place_db does not exist; this tool does it ahead of time (Python 3.8 venv or 3.12, no ROS)."""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
for p in ("../src", "../../map_session_logger/src", "../../umh_map_builder/src"):
    sys.path.insert(0, os.path.join(HERE, p))

from lidar_localization.maps import MapVersion, PlaceDB  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--map-root", required=True)
ap.add_argument("--version", default=None)
ap.add_argument("--out", required=True)
a = ap.parse_args()
mapv = MapVersion(a.map_root, a.version, load_points=False)
db = PlaceDB.build(mapv)
db.save(a.out)
print("%s: %d keyframes of %s -> %s" % (mapv.version, len(db), ", ".join(mapv.sessions), a.out))
