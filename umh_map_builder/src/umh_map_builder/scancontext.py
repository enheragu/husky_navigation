"""Scan Context place descriptor (Kim & Kim, IROS 2018) on gravity-levelled scans, with ring-key retrieval and
yaw estimation by column shift (works for revisits in the opposite direction)."""
import numpy as np


class ScanContext(object):
    def __init__(self, rings=20, sectors=60, max_radius=60.0, z_offset=2.5, min_points=100):
        self.rings, self.sectors = int(rings), int(sectors)
        self.max_radius = float(max_radius)
        self.z_offset = float(z_offset)
        self.min_points = int(min_points)

    def describe(self, pts_level):
        """pts_level: (N,3) points in a gravity-levelled frame centred on the sensor. Returns (rings, sectors) float32
        of max height (+z_offset, 0 = empty) or None if too few points."""
        p = np.asarray(pts_level, dtype=np.float64)
        r = np.hypot(p[:, 0], p[:, 1])
        m = (r < self.max_radius) & (r > 0.5)
        if m.sum() < self.min_points:
            return None
        p, r = p[m], r[m]
        ring = np.minimum((r / self.max_radius * self.rings).astype(np.int64), self.rings - 1)
        ang = np.arctan2(p[:, 1], p[:, 0]) + np.pi
        sec = np.minimum((ang / (2 * np.pi) * self.sectors).astype(np.int64), self.sectors - 1)
        z = np.maximum(p[:, 2] + self.z_offset, 0.0)
        d = np.zeros(self.rings * self.sectors)
        np.maximum.at(d, ring * self.sectors + sec, z)
        return d.reshape(self.rings, self.sectors).astype(np.float32)

    @staticmethod
    def ring_key(desc):
        return (desc > 0).mean(axis=1).astype(np.float32)

    def distance(self, a, b):
        """(distance in [0, 1], shift) with shift = number of sectors b must be rolled to match a
        (see yaw_from_shift)."""
        na = np.linalg.norm(a, axis=0)
        best = (2.0, 0)
        for s in range(self.sectors):
            bs = np.roll(b, s, axis=1)
            nb = np.linalg.norm(bs, axis=0)
            m = (na > 0) & (nb > 0)
            if m.sum() < 3:
                continue
            cos = (a[:, m] * bs[:, m]).sum(0) / (na[m] * nb[m])
            d = 1.0 - float(cos.mean())
            if d < best[0]:
                best = (d, s)
        return best

    def yaw_from_shift(self, shift):
        """Yaw such that p_b = Rz(yaw) p_a for the same world point (a, b as passed to distance())."""
        y = -shift * 2 * np.pi / self.sectors
        return (y + np.pi) % (2 * np.pi) - np.pi


def level_rotation(R_map_scan):
    """Rotation that removes roll/pitch: L = Rz(-yaw) R_map_scan, so L p is the point in a levelled frame
    sharing the scan's heading."""
    yaw = np.arctan2(R_map_scan[1, 0], R_map_scan[0, 0])
    c, s = np.cos(-yaw), np.sin(-yaw)
    Rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return Rz @ R_map_scan
