"""WGS84 <-> ECEF <-> local ENU (exact, no external dependencies)."""
import math

import numpy as np

A = 6378137.0
F = 1.0 / 298.257223563
E2 = F * (2 - F)


def geodetic_to_ecef(lat_deg, lon_deg, h):
    lat, lon = np.radians(lat_deg), np.radians(lon_deg)
    n = A / np.sqrt(1 - E2 * np.sin(lat) ** 2)
    return np.stack([(n + h) * np.cos(lat) * np.cos(lon), (n + h) * np.cos(lat) * np.sin(lon),
                     (n * (1 - E2) + h) * np.sin(lat)], axis=-1)


def ecef_to_geodetic(xyz):
    xyz = np.asarray(xyz, dtype=float)
    x, y, z = xyz[..., 0], xyz[..., 1], xyz[..., 2]
    lon = np.arctan2(y, x)
    p = np.hypot(x, y)
    lat = np.arctan2(z, p * (1 - E2))
    for _ in range(6):
        n = A / np.sqrt(1 - E2 * np.sin(lat) ** 2)
        h = p / np.cos(lat) - n
        lat = np.arctan2(z, p * (1 - E2 * n / (n + h)))
    n = A / np.sqrt(1 - E2 * np.sin(lat) ** 2)
    h = p / np.cos(lat) - n
    return np.degrees(lat), np.degrees(lon), h


class EnuFrame(object):
    """Local tangent plane (x east, y north, z up) at (lat0, lon0, h0)."""

    def __init__(self, lat0, lon0, h0):
        self.lat0, self.lon0, self.h0 = float(lat0), float(lon0), float(h0)
        self.o = geodetic_to_ecef(self.lat0, self.lon0, self.h0)
        la, lo = math.radians(self.lat0), math.radians(self.lon0)
        # rows: east, north, up expressed in ECEF
        self.R = np.array([[-math.sin(lo), math.cos(lo), 0.0],
                           [-math.sin(la) * math.cos(lo), -math.sin(la) * math.sin(lo), math.cos(la)],
                           [math.cos(la) * math.cos(lo), math.cos(la) * math.sin(lo), math.sin(la)]])

    def to_enu(self, lat, lon, h):
        e = geodetic_to_ecef(np.asarray(lat, float), np.asarray(lon, float), np.asarray(h, float)) - self.o
        return e @ self.R.T

    def to_geodetic(self, enu):
        return ecef_to_geodetic(np.asarray(enu, float) @ self.R + self.o)

    def as_dict(self):
        return {"lat0_deg": self.lat0, "lon0_deg": self.lon0, "alt0_m": self.h0}

    @classmethod
    def from_dict(cls, d):
        return cls(d["lat0_deg"], d["lon0_deg"], d["alt0_m"])


def utm_zone(lon_deg):
    return int((lon_deg + 180) // 6) + 1


# ------------------------------------------------------------------------------------------------- UTM (ETRS89)
# Transverse Mercator by the Krueger series (GRS80 = WGS84 to < 0.1 mm here): the public reference data of the campus
# (PNOA orthophoto, aerial LiDAR DTM, Catastro) is in ETRS89 / UTM 30N (EPSG:25830).
_GRS80_F = 1 / 298.257222101
_N3 = _GRS80_F / (2 - _GRS80_F)
_AA = A / (1 + _N3) * (1 + _N3 ** 2 / 4 + _N3 ** 4 / 64)
_ALPHA = [_N3 / 2 - 2 * _N3 ** 2 / 3 + 5 * _N3 ** 3 / 16, 13 * _N3 ** 2 / 48 - 3 * _N3 ** 3 / 5, 61 * _N3 ** 3 / 240]
_BETA = [_N3 / 2 - 2 * _N3 ** 2 / 3 + 37 * _N3 ** 3 / 96, _N3 ** 2 / 48 + _N3 ** 3 / 15, 17 * _N3 ** 3 / 480]
_DELTA = [2 * _N3 - 2 * _N3 ** 2 / 3 - 2 * _N3 ** 3, 7 * _N3 ** 2 / 3 - 8 * _N3 ** 3 / 5, 56 * _N3 ** 3 / 15]
_K0, _FE = 0.9996, 500000.0


def ll_to_utm(lat_deg, lon_deg, zone=30):
    """(E, N) in UTM zone `zone` (northern hemisphere) of geodetic lat/lon (degrees)."""
    lat = np.radians(np.asarray(lat_deg, float))
    lon = np.radians(np.asarray(lon_deg, float) - (6.0 * zone - 183.0))
    e = math.sqrt(_GRS80_F * (2 - _GRS80_F))
    t = np.sinh(np.arctanh(np.sin(lat)) - e * np.arctanh(e * np.sin(lat)))
    xi = np.arctan2(t, np.cos(lon))
    eta = np.arctanh(np.sin(lon) / np.sqrt(1 + t ** 2))
    E, N = eta.copy(), xi.copy()
    for j, a in enumerate(_ALPHA, 1):
        E = E + a * np.cos(2 * j * xi) * np.sinh(2 * j * eta)
        N = N + a * np.sin(2 * j * xi) * np.cosh(2 * j * eta)
    return _FE + _K0 * _AA * E, _K0 * _AA * N


def utm_to_ll(E, N, zone=30):
    """Geodetic (lat, lon) in degrees of UTM (E, N) of zone `zone` (northern hemisphere)."""
    xi = np.asarray(N, float) / (_K0 * _AA)
    eta = (np.asarray(E, float) - _FE) / (_K0 * _AA)
    xp, ep = xi.copy(), eta.copy()
    for j, b in enumerate(_BETA, 1):
        xp = xp - b * np.sin(2 * j * xi) * np.cosh(2 * j * eta)
        ep = ep - b * np.cos(2 * j * xi) * np.sinh(2 * j * eta)
    chi = np.arcsin(np.sin(xp) / np.cosh(ep))
    lat = chi.copy()
    for j, d in enumerate(_DELTA, 1):
        lat = lat + d * np.sin(2 * j * chi)
    lon = math.radians(6.0 * zone - 183.0) + np.arctan2(np.sinh(ep), np.cos(xp))
    return np.degrees(lat), np.degrees(lon)


class MapUtm(object):
    """ENU plane of `enu` <-> UTM as a 2D similarity (meridian convergence + scale), fitted on a grid of exact
    conversions: E = a x - b y + tE, N = b x + a y + tN (< 2 mm over +-1 km of the origin). Horizontal only."""

    def __init__(self, enu, zone=None, half_extent_m=1000.0):
        self.zone = int(zone or utm_zone(enu.lon0))
        xs, ys = np.meshgrid(np.linspace(-half_extent_m, half_extent_m, 11), np.linspace(-half_extent_m, half_extent_m, 11))
        P = np.c_[xs.ravel(), ys.ravel(), np.zeros(xs.size)]
        lat, lon, _ = enu.to_geodetic(P)
        E, N = ll_to_utm(lat, lon, self.zone)
        M = np.r_[np.c_[P[:, 0], -P[:, 1], np.ones(len(P)), np.zeros(len(P))],
                  np.c_[P[:, 1], P[:, 0], np.zeros(len(P)), np.ones(len(P))]]
        sol = np.linalg.lstsq(M, np.r_[E, N], rcond=None)[0]
        self.a, self.b, self.tE, self.tN = [float(v) for v in sol]
        self.max_residual_m = float(np.abs(M @ sol - np.r_[E, N]).max())

    def map_to_utm(self, x, y):
        x, y = np.asarray(x, float), np.asarray(y, float)
        return self.a * x - self.b * y + self.tE, self.b * x + self.a * y + self.tN

    def utm_to_map(self, E, N):
        E, N = np.asarray(E, float) - self.tE, np.asarray(N, float) - self.tN
        d = self.a ** 2 + self.b ** 2
        return (self.a * E + self.b * N) / d, (-self.b * E + self.a * N) / d


# ------------------------------------------------------------------------------------------------- map georeference
class Georef(object):
    """Georeference of a map version (its georef.yaml).

    Two conversions, on purpose kept apart:
    - map-frame lat/lon (`map_to_latlon` / `latlon_to_map`, = EnuFrame of `enu_origin`): the frame every consumer has
      used since v0001 (GUI layers, path graph GeoJSON, annotations' lat/lon, routes). It inherits the GNSS errors of
      the sessions that anchored the map (metres). Unchanged API.
    - absolute ETRS89 / WGS84 (`map_to_etrs89` / `etrs89_to_map`): through `T_etrs89_map` (map -> the ENU plane of the
      same origin in ETRS89 coordinates, estimated from public reference data: PNOA orthophoto path contrast +
      aerial LiDAR DTM; see anchoring.py). Use it for anything that claims absolute coordinates or brings absolute data
      (OSM, cadastre, survey points) into the map. Identity when the version has no (accepted) estimate.
    Heights: map z + alt0 = the GNSS altitude system of the version (ellipsoidal WGS84 for the 2026 receiver; versions
    built with DTM-anchored GNSS biases are ellipsoidal ETRS89 to ~0.3 m); orthometric = ellipsoidal - geoid_undulation_m."""

    def __init__(self, geo):
        self.geo = dict(geo or {})
        self.enu = EnuFrame.from_dict(self.geo["enu_origin"])
        a = self.geo.get("T_etrs89_map") or {}
        self.T_etrs89_map = np.asarray(a.get("matrix"), float) if a.get("matrix") is not None and a.get("accepted") \
            else np.eye(4)
        self.anchored = bool(a.get("accepted"))

    @classmethod
    def load(cls, vdir):
        import yaml
        import os
        with open(os.path.join(vdir, "georef.yaml")) as f:
            return cls(yaml.safe_load(f))

    def map_to_latlon(self, P):
        return self.enu.to_geodetic(np.asarray(P, float))

    def latlon_to_map(self, lat, lon, h=None):
        lat = np.asarray(lat, float)
        return self.enu.to_enu(lat, np.asarray(lon, float), np.full(lat.shape, self.enu.h0) if h is None else h)

    def map_to_etrs89(self, P):
        P = np.atleast_2d(np.asarray(P, float))
        return self.enu.to_geodetic(P @ self.T_etrs89_map[:3, :3].T + self.T_etrs89_map[:3, 3])

    def etrs89_to_map(self, lat, lon, h=None):
        """Map coordinates of absolute (ETRS89 / WGS84) points; h None: the map's ground plane (z of the origin)."""
        lat = np.atleast_1d(np.asarray(lat, float))
        e = self.enu.to_enu(lat, np.atleast_1d(np.asarray(lon, float)), np.full(lat.shape, self.enu.h0) if h is None else h)
        Ti = np.linalg.inv(self.T_etrs89_map)
        q = np.atleast_2d(e) @ Ti[:3, :3].T + Ti[:3, 3]
        if h is None:
            q[:, 2] = 0.0
        return q
