"""Synthetic campus for builder tests: ray-cast LiDAR in a box world, drifting odometry, biased GNSS, accelerometer,
and dynamic objects present in one session only. Sessions are written with the real SessionRecorder."""
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src"))
sys.path.insert(0, os.path.join(HERE, "..", "..", "map_session_logger", "src"))

from map_session_logger.geometry import inv, pose_matrix, rot_z, so3_exp  # noqa: E402
from map_session_logger.keyframes import GnssFix  # noqa: E402
from map_session_logger.recorder import SessionRecorder  # noqa: E402
from umh_map_builder.geodesy import EnuFrame  # noqa: E402

ORIGIN = (38.2765, -0.6880, 100.0)
SENSOR_H = 0.83
LEVER_BASE = np.array([0.52, 0.0, 0.49])   # antenna in base_link
T_BASE_SCAN = pose_matrix(np.array([0.0, 0.0, SENSOR_H]), np.array([0, 0, 0, 1.0]))


def make_world(seed=0, other_place=False):
    """Boxes (lo, hi) around a 100 x 60 m block with a path around it. other_place=True builds a different site
    with the same path (for sessions that must NOT align)."""
    rng = np.random.default_rng(seed)
    boxes = []
    if other_place:
        for _ in range(60):
            c = rng.uniform([-20, -20], [120, 80])
            if -8 < c[1] < 8 or 52 < c[1] < 68 or -8 < c[0] < 8 or 92 < c[0] < 108:
                continue
            w = rng.uniform(1, 15, 2)
            boxes.append(([c[0] - w[0] / 2, c[1] - w[1] / 2, 0.0], [c[0] + w[0] / 2, c[1] + w[1] / 2, rng.uniform(1, 10)]))
        return [(np.array(a, float), np.array(b, float)) for a, b in boxes]
    # central building block (the path goes around it at ~6 m)
    boxes.append(([6.0, 6.0, 0.0], [94.0, 54.0, 12.0]))
    # outer buildings with gaps
    for x0 in range(-20, 120, 18):
        boxes.append(([x0, -22.0, 0.0], [x0 + 12 + rng.uniform(-2, 2), -14.0, rng.uniform(5, 15)]))
        boxes.append(([x0, 74.0, 0.0], [x0 + 12 + rng.uniform(-2, 2), 82.0, rng.uniform(5, 15)]))
    for y0 in range(-10, 75, 16):
        boxes.append(([-24.0, y0, 0.0], [-16.0, y0 + 10 + rng.uniform(-2, 2), rng.uniform(5, 12)]))
        boxes.append(([116.0, y0, 0.0], [124.0, y0 + 10 + rng.uniform(-2, 2), rng.uniform(5, 12)]))
    # poles / trunks / benches along the path
    for _ in range(70):
        side = rng.integers(4)
        t = rng.uniform(0, 1)
        if side == 0:
            c = (t * 100, rng.choice([-6.0, 4.5]))
        elif side == 1:
            c = (t * 100, rng.choice([55.5, 66.0]))
        elif side == 2:
            c = (rng.choice([-6.0, 4.5]), t * 60)
        else:
            c = (rng.choice([95.5, 106.0]), t * 60)
        w = rng.choice([0.3, 0.5, 1.5])
        h = rng.uniform(0.6, 5.0)
        boxes.append(([c[0] - w / 2, c[1] - w / 2, 0.0], [c[0] + w / 2, c[1] + w / 2, h]))
    return [(np.array(a, float), np.array(b, float)) for a, b in boxes]


def ray_cast(origin, dirs, boxes, max_range=60.0):
    """Ranges of rays (M,3 unit) from origin against boxes and the ground plane z=0 (inf = no hit)."""
    r = np.full(len(dirs), np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        tg = -origin[2] / dirs[:, 2]
    r = np.where((dirs[:, 2] < -1e-6) & (tg > 0), tg, r)
    inv_d = 1.0 / np.where(np.abs(dirs) < 1e-12, 1e-12, dirs)
    for lo, hi in boxes:
        t1 = (lo - origin) * inv_d
        t2 = (hi - origin) * inv_d
        tmin = np.max(np.minimum(t1, t2), axis=1)
        tmax = np.min(np.maximum(t1, t2), axis=1)
        hit = (tmax >= np.maximum(tmin, 0)) & (tmin > 0)
        r = np.where(hit & (tmin < r), tmin, r)
    r[r > max_range] = np.inf
    return r


def beam_dirs(n_el=32, n_az=360, el_min=-22.5, el_max=22.5):
    el = np.radians(np.linspace(el_min, el_max, n_el))
    az = np.radians(np.arange(n_az) * 360.0 / n_az)
    E, A = np.meshgrid(el, az, indexing="ij")
    return np.stack([np.cos(E) * np.cos(A), np.cos(E) * np.sin(A), np.sin(E)], -1).reshape(-1, 3)


def loop_path(direction=1, laps=1.15, start=(0.0, 0.0)):
    """Waypoints around the block (rectangle 0..100 x 0..60) counter-clockwise (1) or clockwise (-1)."""
    pts = [(0, 0), (100, 0), (100, 60), (0, 60)]
    if direction < 0:
        pts = [(0, 0), (0, 60), (100, 60), (100, 0)]
    wp = []
    total = 320.0 * laps
    d = 0.0
    seg = 0
    while d < total:
        a, b = np.array(pts[seg % 4], float), np.array(pts[(seg + 1) % 4], float)
        L = np.linalg.norm(b - a)
        wp.append((a, b, L))
        d += L
        seg += 1
    return wp, total


def gt_trajectory(direction, speed=1.0, rate=10.0, laps=1.15, wobble=0.3, seed=0, stop_at=None):
    """Ground-truth base poses (N,4,4) at `rate` Hz driving around the block; smooth turns via yaw low-pass."""
    rng = np.random.default_rng(seed)
    wp, total = loop_path(direction, laps)
    dt = 1.0 / rate
    pos, yaws = [], []
    s = 0.0
    seg_start = 0.0
    for a, b, L in wp:
        n = int(L / (speed * dt))
        for k in range(n):
            p = a + (b - a) * (k / n)
            pos.append(p)
            yaws.append(np.arctan2(*(b - a)[::-1]))
            s += speed * dt
            if s >= total:
                break
        seg_start += L
        if s >= total:
            break
    pos = np.array(pos)
    yaw = np.unwrap(np.array(yaws))
    # smooth the corners and add a lateral wobble
    kern = np.ones(31) / 31
    yaw_s = np.convolve(np.r_[[yaw[0]] * 15, yaw, [yaw[-1]] * 15], kern, mode="valid")
    lat = wobble * np.sin(np.arange(len(pos)) * dt * 0.2 + rng.uniform(0, 6))
    nrm = np.c_[-np.sin(yaw_s), np.cos(yaw_s)]
    xy = pos + nrm * lat[:, None]
    for _ in range(3):
        xy = np.r_[xy[:1], (xy[:-2] + xy[1:-1] + xy[2:]) / 3, xy[-1:]]
    T = np.zeros((len(xy), 4, 4))
    for k in range(len(xy)):
        T[k] = np.eye(4)
        T[k, :3, :3] = rot_z(yaw_s[k])
        T[k, :2, 3] = xy[k]
    if stop_at is not None:
        T = T[:int(stop_at * rate)]
    return T


def drift_odometry(T_gt, seed=0, yaw_rate_drift_deg_per_m=0.01, scale=1.01, pitch_drift_deg_per_m=0.005):
    rng = np.random.default_rng(seed)
    out = [T_gt[0].copy()]
    dyaw = rng.normal(0, 1) * np.radians(yaw_rate_drift_deg_per_m)
    dpitch = rng.normal(0, 1) * np.radians(pitch_drift_deg_per_m)
    for k in range(1, len(T_gt)):
        D = inv(T_gt[k - 1]) @ T_gt[k]
        d = np.linalg.norm(D[:3, 3])
        D[:3, 3] *= scale
        E = np.eye(4)
        E[:3, :3] = so3_exp(np.array([0.0, dpitch * d, dyaw * d]) + rng.normal(0, 1e-4, 3))
        out.append(out[-1] @ D @ E)
    # odometry starts at identity (its own frame)
    T0i = inv(out[0])
    return np.array([T0i @ T for T in out])


def gnss_track(T_gt_base, stamps, seed=0, sigma=3.0, bias_sigma=2.0, corr_s=40.0, bias_offset=(0.0, 0.0), noise=1.0,
               noise_v=3.0, status=0, warp=None):
    """Fixes every 10 samples: truth + correlated bias (bias_sigma, corr_s) + white noise + bias_offset (E, N[, U]).
    RTK-like: sigma 0.02, bias_sigma 0, noise 0.01, status 2. warp: (scale, rotation deg) of the track about its first
    point (a GNSS whose shape disagrees with the run)."""
    rng = np.random.default_rng(seed)
    enu = EnuFrame(*ORIGIN)
    fixes = []
    b = np.zeros(2)
    a = np.exp(-1.0 / corr_s)
    off = np.r_[np.asarray(bias_offset, float), [0.0] * (3 - len(bias_offset))]
    p0 = (T_gt_base[0] @ np.r_[LEVER_BASE, 1.0])[:3]
    for k in range(0, len(stamps), 10):
        b = a * b + np.sqrt(1 - a * a) * rng.normal(0, bias_sigma, 2) if bias_sigma > 0 else b
        p = (T_gt_base[k] @ np.r_[LEVER_BASE, 1.0])[:3]
        if warp is not None:
            c, s_ = np.cos(np.radians(warp[1])), np.sin(np.radians(warp[1]))
            d = (p - p0)[:2] * warp[0]
            p = np.r_[p0[:2] + [c * d[0] - s_ * d[1], s_ * d[0] + c * d[1]], p[2]]
        noisy = p + np.r_[b + rng.normal(0, noise, 2), rng.normal(0, noise_v)] + off
        lat, lon, alt = enu.to_geodetic(noisy)
        fixes.append(GnssFix(stamps[k], stamps[k] + 0.05, status, 1, float(lat), float(lon), float(alt),
                             [sigma ** 2, 0, 0, 0, sigma ** 2, 0, 0, 0, (2 * sigma) ** 2], 2))
    return fixes


def write_session(out_root, name, T_gt_base, boxes, t0, seed=0, dynamic=(), odom_kw=None, gnss_kw=None, dirs=None,
                  recorder_cfg=None, accel_bias=(0.25, 0.01, 0.0)):
    """Simulate one run and write it with SessionRecorder. dynamic: extra boxes present only in this session.
    accel_bias: constant accelerometer bias in the sensor frame (the real Ouster IMU shows ~(0.25, 0.01) m/s^2)."""
    rng = np.random.default_rng(seed)
    n = len(T_gt_base)
    stamps = t0 + np.arange(n) * 0.1
    T_gt_scan = T_gt_base @ T_BASE_SCAN
    T_odom_scan = drift_odometry(T_gt_scan, seed, **(odom_kw or {}))
    fixes = gnss_track(T_gt_base, stamps, seed, **(gnss_kw or {}))
    meta = {"robot": "sim", "frames": {"odom": "odom", "scan": "os_sensor", "base": "base_link"},
            "extrinsics": {"T_base_scan": [0, 0, SENSOR_H, 0, 0, 0, 1], "gnss_antenna_in_base": LEVER_BASE.tolist()},
            "source": {"kind": "simulation", "trajectory": {"name": "sim", "time_offset_s": 0.0}}}
    rec = SessionRecorder(out_root, meta, recorder_cfg or {}, name=name)
    dirs = beam_dirs() if dirs is None else dirs
    world = list(boxes) + list(dynamic)
    fi = 0
    for k in range(n):
        t = stamps[k]
        rec.add_odom(t, T_odom_scan[k])
        g_body = T_gt_scan[k][:3, :3].T @ np.array([0, 0, 9.81])
        for j in range(10):
            rec.add_imu(t + 0.01 * j - 0.1, g_body + np.asarray(accel_bias) + rng.normal(0, 0.05, 3))
        while fi < len(fixes) and fixes[fi].stamp <= t:
            rec.add_gnss(fixes[fi])
            fi += 1
        if rec.wants_keyframe(t, T_odom_scan[k]):
            o = T_gt_scan[k][:3, 3]
            dw = dirs @ T_gt_scan[k][:3, :3].T
            r = ray_cast(o, dw, world)
            ok = np.isfinite(r)
            pts = dirs[ok] * (r[ok] + rng.normal(0, 0.02, ok.sum()))[:, None]
            refl = 20 + 30 * (np.abs(dw[ok, 2]) < 0.3)
            rec.add_scan(t, T_odom_scan[k], pts, {"intensity": refl * 5, "reflectivity": refl})
    return rec.close(), T_gt_scan, stamps
