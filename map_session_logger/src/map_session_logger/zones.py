"""Fine-map zones (pure numpy): polygons and circles in the map frame where the recorder keeps finer voxels of the
close points (doors, the lab, handover points, covered passages). The map builder writes them per version
(`<version>/products/zones.yaml`, umh_map_builder.covered); the recorder tests the robot position against them through
the odometry -> map alignment (live: TF map -> odom of lidar_localization; offline: a map-frame trajectory of the same
run)."""
import numpy as np
import yaml

from .geometry import Trajectory, inv, pose_matrix


def points_in_polygon(xy, poly):
    """Even-odd ray casting: bool (N,) for points xy (N, 2) inside the polygon (M, 2) (closed implicitly)."""
    xy = np.atleast_2d(np.asarray(xy, np.float64))
    P = np.asarray(poly, np.float64)
    x, y = xy[:, 0:1], xy[:, 1:2]
    x0, y0 = P[:, 0][None], P[:, 1][None]
    x1, y1 = np.roll(P[:, 0], -1)[None], np.roll(P[:, 1], -1)[None]
    with np.errstate(invalid="ignore", divide="ignore"):
        cross = ((y0 > y) != (y1 > y)) & (x < (x1 - x0) * (y - y0) / (y1 - y0) + x0)
    return (np.count_nonzero(cross, axis=1) % 2) == 1


class ZoneSet(object):
    """polygons: list of (M, 2) arrays (map frame); circles: list of (x, y, radius); names / kinds per zone."""

    def __init__(self, polygons=(), circles=(), names=None, frame="map"):
        self.polygons = [np.asarray(p, np.float64) for p in polygons]
        self.circles = np.asarray(list(circles), np.float64).reshape(-1, 3)
        self.names = list(names or [])
        self.frame = frame

    def __len__(self):
        return len(self.polygons) + len(self.circles)

    def contains(self, xy):
        """bool (N,): inside any zone."""
        xy = np.atleast_2d(np.asarray(xy, np.float64))[:, :2]
        out = np.zeros(len(xy), bool)
        for p in self.polygons:
            out |= points_in_polygon(xy, p)
        if len(self.circles):
            d = np.hypot(xy[:, None, 0] - self.circles[None, :, 0], xy[:, None, 1] - self.circles[None, :, 1])
            out |= np.any(d <= self.circles[None, :, 2], axis=1)
        return out

    @classmethod
    def load(cls, path):
        """YAML: {frame: map, zones: [{name, kind, polygon: [[x, y], ...]} | {name, kind, center: [x, y], radius_m}]}."""
        with open(path) as f:
            d = yaml.safe_load(f) or {}
        polys, circles, names = [], [], []
        for z in d.get("zones", []):
            if z.get("polygon"):
                polys.append(z["polygon"])
            elif z.get("center") is not None:
                circles.append((z["center"][0], z["center"][1], float(z.get("radius_m", 5.0))))
            names.append(z.get("name", z.get("kind", "zone")))
        return cls(polys, circles, names, d.get("frame", "map"))


class OdomToMap(object):
    """Alignment of a session's odometry frame to the map from a map-frame trajectory of the same run (e.g. a map
    version's trajectories/<session>.tum): C(t) = T_map(t_k) inv(T_odom(t_k)) at the trajectory stamps, interpolated."""

    def __init__(self, map_tum_path, odom_traj, max_gap=1.5):
        d = np.loadtxt(map_tum_path, comments="#", ndmin=2)
        st, Tm = d[:, 0], pose_matrix(d[:, 1:4], d[:, 4:8])
        To, ok = odom_traj.interpolate(st, max_gap=max_gap)
        if not ok.any():
            raise ValueError("the map trajectory %s does not overlap the odometry" % map_tum_path)
        st, Tm, To = st[ok], Tm[ok], To[ok]
        self.corr = Trajectory(st, Tm @ np.array([inv(T) for T in To]))

    def __call__(self, stamp, T_odom):
        s = float(np.clip(stamp, self.corr.stamps[0], self.corr.stamps[-1]))
        C, ok = self.corr.interpolate(np.array([s]), max_gap=1e9)
        return C[0] @ np.asarray(T_odom) if ok[0] else None


def zone_test(zones, to_map):
    """Callable (stamp, T_odom_scan) -> bool for the recorder: the scan origin, moved to the map frame, in a zone."""
    def test(stamp, T_odom):
        T = to_map(stamp, T_odom)
        return bool(T is not None and zones.contains(T[:2, 3][None])[0])
    return test
