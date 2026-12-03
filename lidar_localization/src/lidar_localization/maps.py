"""Prior map access (no ROS): a `umh_map/1` version folder (tiles, georeference, optimised keyframe poses) and the
place database (Scan Context descriptors of the map keyframes, with their map poses) used for global relocalization.

The place database comes from the map's sessions: their keyframe range images, levelled with the bias-corrected
accelerometer, exactly as `umh_map_builder` computes them for loop closures (it reuses the builder's per-session cache
`<map_root>/cache/<fingerprint>/scancontext_v2.npz` when present). Descriptors are session-intrinsic and the poses
come from the version's `graph/poses_<session>.npy`, so a database belongs to one map version."""
import os

import numpy as np
import yaml
from scipy.spatial import cKDTree

from map_session_logger.geometry import yaw_of
from umh_map_builder.geodesy import EnuFrame
from umh_map_builder.mapgen import read_pcd
from umh_map_builder.scancontext import ScanContext

PLACEDB_FORMAT = "lidar_localization_placedb/1"


def resolve_version(map_root, version=None):
    """Version folder name: `version` or the content of <map_root>/LATEST."""
    if version and version != "LATEST":
        return version
    with open(os.path.join(map_root, "LATEST")) as f:
        return f.read().strip()


class MapVersion(object):
    """Tiles (0.2 m voxels, map frame), georeference and keyframe poses of one map version."""

    def __init__(self, map_root, version=None, load_points=True, log=print):
        self.map_root = map_root
        self.version = resolve_version(map_root, version)
        self.dir = os.path.join(map_root, self.version)
        with open(os.path.join(self.dir, "manifest.yaml")) as f:
            self.manifest = yaml.safe_load(f)
        with open(os.path.join(self.dir, "georef.yaml")) as f:
            self.georef = yaml.safe_load(f)
        self.enu = EnuFrame.from_dict(self.georef["enu_origin"])
        self.sessions = [s["name"] for s in self.manifest["sessions"]]
        T, sid = [], []
        for i, s in enumerate(self.sessions):
            P = np.load(os.path.join(self.dir, "graph", "poses_%s.npy" % s))
            T.append(P)
            sid.append(np.full(len(P), i, np.int32))
        self.kf_T = np.concatenate(T) if T else np.zeros((0, 4, 4))
        self.kf_session = np.concatenate(sid) if sid else np.zeros(0, np.int32)
        self.kf_tree = cKDTree(self.kf_T[:, :2, 3]) if len(self.kf_T) else None
        with open(os.path.join(self.dir, "tiles", "index.yaml")) as f:
            self.tile_index = yaml.safe_load(f)
        self.tile_m = float(self.tile_index["tile_m"])
        self.tiles = {}
        self.n_points = 0
        if load_points:
            self.load_tiles()
            log("map %s: %d tiles, %d points, %d keyframes (%s)" % (self.version, len(self.tiles), self.n_points,
                                                                     len(self.kf_T), ", ".join(self.sessions)))

    def load_fine(self, log=print):
        """Fine tiles (tiles_fine/: fine voxels recorded in fine-map zones) and the version's zones
        (products/zones.yaml), if present. Returns the number of fine points."""
        if getattr(self, "fine_tiles", None) is not None:
            return self.n_fine
        self.fine_tiles, self.n_fine, self.zones = {}, 0, None
        idx = os.path.join(self.dir, "tiles_fine", "index.yaml")
        if os.path.exists(idx):
            with open(idx) as f:
                fi = yaml.safe_load(f)
            for t in fi.get("tiles", []):
                a = read_pcd(os.path.join(self.dir, "tiles_fine", t["file"]))
                self.fine_tiles[(int(t["ix"]), int(t["iy"]))] = np.stack([a["x"], a["y"], a["z"]], axis=1).astype(np.float32)
            self.n_fine = int(sum(len(v) for v in self.fine_tiles.values()))
            self.fine_voxel = fi.get("voxel_m")
        zp = os.path.join(self.dir, "products", "zones.yaml")
        if os.path.exists(zp):
            try:
                from map_session_logger.zones import ZoneSet
                self.zones = ZoneSet.load(zp)
            except ImportError:
                self.zones = None
        log("map %s: %d fine tiles (%d points), zones %s" % (self.version, len(self.fine_tiles), self.n_fine,
                                                           len(self.zones) if self.zones is not None else None))
        return self.n_fine

    def in_zone(self, xy):
        z = getattr(self, "zones", None)
        return bool(z is not None and z.contains(np.asarray(xy, float)[None, :2])[0])

    def load_tiles(self):
        for t in self.tile_index["tiles"]:
            a = read_pcd(os.path.join(self.dir, "tiles", t["file"]))
            self.tiles[(int(t["ix"]), int(t["iy"]))] = np.stack([a["x"], a["y"], a["z"]], axis=1).astype(np.float32)
        self.n_points = int(sum(len(v) for v in self.tiles.values()))

    def points_near(self, xy, radius, fine=False, exclude_radius=None):
        """Map points (float64, map frame) within `radius` (horizontal) of xy (fine: from the fine tiles), optionally
        without those within exclude_radius."""
        xy = np.asarray(xy, dtype=float)[:2]
        tiles = self.fine_tiles if fine else self.tiles
        lo = np.floor((xy - radius) / self.tile_m).astype(int)
        hi = np.floor((xy + radius) / self.tile_m).astype(int)
        out = []
        r2 = radius * radius
        for ix in range(lo[0], hi[0] + 1):
            for iy in range(lo[1], hi[1] + 1):
                p = tiles.get((ix, iy))
                if p is None:
                    continue
                d = p[:, :2] - xy.astype(np.float32)
                d2 = np.einsum("ij,ij->i", d, d)
                m = d2 <= r2
                if exclude_radius:
                    m &= d2 > exclude_radius * exclude_radius
                if m.any():
                    out.append(p[m])
        if not out:
            return np.zeros((0, 3))
        return np.concatenate(out).astype(np.float64)

    def coverage_distance(self, xy):
        """Horizontal distance (m) from xy to the nearest map keyframe (where the map was recorded from)."""
        if self.kf_tree is None:
            return float("inf")
        d, _ = self.kf_tree.query(np.asarray(xy, dtype=float)[:2])
        return float(d)

    def keyframes_near(self, xy, radius):
        if self.kf_tree is None:
            return np.zeros(0, np.int64)
        return np.array(sorted(self.kf_tree.query_ball_point(np.asarray(xy, dtype=float)[:2], radius)), np.int64)

    def sensor_z_near(self, xy, radius=15.0):
        """Height of the map keyframes' scan frame near xy (median of those within radius, else the nearest): the
        sensor height a robot standing there would have, used to level a search around a hypothesis."""
        idx = self.keyframes_near(xy, radius)
        if len(idx):
            return float(np.median(self.kf_T[idx, 2, 3]))
        _, j = self.kf_tree.query(np.asarray(xy, dtype=float)[:2])
        return float(self.kf_T[j, 2, 3])


class PlaceDB(object):
    """Scan Context descriptors of map keyframes + their map poses (scan frame) + ring-key KD-tree."""

    def __init__(self, desc, T_map_scan, session, version, sessions, sc_params=None):
        self.sc = ScanContext(**(sc_params or {}))
        self.desc = np.asarray(desc, np.float32)
        self.T = np.asarray(T_map_scan, float)
        self.session = np.asarray(session, np.int32)
        self.version = version
        self.sessions = list(sessions)
        self.yaw = yaw_of(self.T[:, :3, :3]) if len(self.T) else np.zeros(0)
        self.keys = np.array([ScanContext.ring_key(d) for d in self.desc]) if len(self.desc) else np.zeros((0, self.sc.rings))
        self.key_tree = cKDTree(self.keys) if len(self.keys) else None
        self.xy_tree = cKDTree(self.T[:, :2, 3]) if len(self.T) else None

    def __len__(self):
        return len(self.desc)

    @classmethod
    def build(cls, mapv, sessions_override=None, log=print):
        """From the builder's descriptor cache of each session of the version, or from the sessions themselves."""
        from umh_map_builder import loops as L
        desc, T, sess = [], [], []
        for i, s in enumerate(mapv.manifest["sessions"]):
            P = np.load(os.path.join(mapv.dir, "graph", "poses_%s.npy" % s["name"]))
            cf = os.path.join(mapv.map_root, "cache", str(s.get("fingerprint", "")), "scancontext_v2.npz")
            if os.path.exists(cf):
                z = np.load(cf)
                D, ok = z["D"], z["ok"]
                src = "builder cache"
            else:
                from umh_map_builder.sessions import SessionData
                path = (sessions_override or {}).get(s["name"], s["path"])
                D, ok = L.session_descriptors(SessionData(path))
                src = "session range images"
            if len(D) != len(P):
                raise ValueError("session %s: %d descriptors for %d poses" % (s["name"], len(D), len(P)))
            desc.append(D[ok])
            T.append(P[ok])
            sess.append(np.full(int(ok.sum()), i, np.int32))
            log("place db: %s: %d / %d keyframes (%s)" % (s["name"], int(ok.sum()), len(P), src))
        return cls(np.concatenate(desc), np.concatenate(T), np.concatenate(sess), mapv.version, mapv.sessions)

    def save(self, path):
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        tmp = path + ".tmp.npz"
        np.savez_compressed(tmp, format=PLACEDB_FORMAT, desc=self.desc, T=self.T, session=self.session,
                            version=self.version, sessions=np.array(self.sessions))
        os.replace(tmp, path)

    @classmethod
    def load(cls, path, version=None):
        z = np.load(path)
        if str(z["format"]) != PLACEDB_FORMAT:
            raise ValueError("%s: not a %s file" % (path, PLACEDB_FORMAT))
        if version is not None and str(z["version"]) != version:
            raise ValueError("%s is for map %s, not %s" % (path, z["version"], version))
        return cls(z["desc"], z["T"], z["session"], str(z["version"]), [str(s) for s in z["sessions"]])

    @classmethod
    def load_or_build(cls, path, mapv, log=print):
        if path and os.path.exists(path):
            try:
                db = cls.load(path, mapv.version)
                log("place db: %d keyframes from %s" % (len(db), path))
                return db
            except (ValueError, KeyError) as e:
                log("place db: %s; rebuilding" % e)
        db = cls.build(mapv, log=log)
        if path:
            db.save(path)
            log("place db: saved %s" % path)
        return db

    def query(self, desc_q, k=30, region=None, max_dist=None):
        """Candidates (index, sc distance, yaw) sorted by distance. yaw: rotation of the query levelled frame relative
        to the keyframe's (p_kf = Rz(yaw) p_query, see ScanContext.yaw_from_shift). region = (xy, radius): every
        keyframe inside it is compared (prior available); otherwise the ring-key top-k."""
        if not len(self.desc):
            return []
        if region is not None:
            idx = self.xy_tree.query_ball_point(np.asarray(region[0], float)[:2], float(region[1]))
        else:
            _, nn = self.key_tree.query(ScanContext.ring_key(desc_q), k=min(k, len(self.desc)))
            idx = np.atleast_1d(nn)
        out = []
        for j in idx:
            d, shift = self.sc.distance(desc_q, self.desc[j])
            if max_dist is None or d <= max_dist:
                out.append((int(j), float(d), float(self.sc.yaw_from_shift(shift))))
        out.sort(key=lambda r: r[1])
        return out
