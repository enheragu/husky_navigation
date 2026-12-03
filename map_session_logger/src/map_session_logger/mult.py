"""Reader of the multispectral capture sessions (`DatasetUMH/<group>/mult_*`, multispectral_acquire) for map
sessions: per frame (~1 Hz, synchronised to the visible camera) the Ouster cloud cropped to the camera field of view
(64 x 79 points, ~36 x 22 deg, captured in ~8 ms of the sweep), the EKF odometry (`odom/`, `/odometry/combined`;
`odom_repaired/` where the left-encoder fault was repaired), the GNSS fix (`gnss/`) and, in recent sessions, the IMU
streams (`imu_ouster/samples.csv`, `imu_um7/samples.csv`). Read-only: nothing is ever written into a session.

Formats handled (from an audit of every capture session's files):
- `lidar_pointcloud/<frame>.bin`: Feb - 13 Nov 2026 every field packed as float32 in field order (36 B/point; the
  `.yaml` still says point_step 48); from 30 Nov 2026 the raw PointCloud2 data (48 B/point, offsets of the yaml);
- LiDAR `timestamp`: unix (PTP) in recent sessions, the sensor clock (s since boot) in some older ones; the odometry
  header stamp (host clock) pairs the frames, so it is the frame time unless the LiDAR clock is unix;
- the host clock was set to 2024 in 02-day/mult_10-02-2026_11h30m (stamps are consistent among themselves).
"""
import csv
import json
import os

import numpy as np
import yaml

try:
    _Loader = yaml.CSafeLoader
except AttributeError:  # pragma: no cover
    _Loader = yaml.SafeLoader

from .geometry import pose_matrix

CLOUD_FIELDS9 = ("x", "y", "z", "intensity", "t", "reflectivity", "ring", "ambient", "range")


def _load_yaml(path):
    with open(path) as f:
        d = yaml.load(f, Loader=_Loader)
    return _norm(d)


def _norm(d):
    """Some writers store genpy-style keys with a leading underscore (_header, _pose ...): strip it."""
    if isinstance(d, dict):
        return {(k[1:] if isinstance(k, str) and k.startswith("_") else k): _norm(v) for k, v in d.items()}
    if isinstance(d, list):
        return [_norm(v) for v in d]
    return d


def _frames(d, ext):
    if not os.path.isdir(d):
        return []
    return sorted(e.name[:-len(ext)] for e in os.scandir(d) if e.name.endswith(ext) and e.name[:-len(ext)].isdigit())


def yaw_of_quat(q):
    q = np.asarray(q, float)
    return np.arctan2(2 * (q[..., 3] * q[..., 2] + q[..., 0] * q[..., 1]), 1 - 2 * (q[..., 1] ** 2 + q[..., 2] ** 2))


def decode_cloud(raw, meta):
    """(xyz (N, 3) float64, attrs {'intensity', 'reflectivity'} float32, t (N,) ns within the scan, valid (N,)) of one
    stored cloud. meta: the frame's .yaml (fields, width, height, point_step)."""
    fl = meta.get("fields") or []
    names = [f["name"] for f in fl]
    w, h = int(meta.get("width", 0) or 0), int(meta.get("height", 0) or 0)
    n = w * h
    ps = int(meta.get("point_step", 48) or 48)
    if n and names and len(raw) == n * 4 * len(names) and len(raw) != n * ps:
        a = np.frombuffer(raw, dtype=np.float32).reshape(n, len(names))
        col = lambda k: a[:, names.index(k)] if k in names else np.zeros(n, np.float32)
        xyz = np.stack([col("x"), col("y"), col("z")], axis=1).astype(np.float64)
        inten, refl, t = col("intensity"), col("reflectivity"), col("t").astype(np.float64)
    else:
        n = len(raw) // ps
        b = np.frombuffer(raw[:n * ps], dtype=np.uint8).reshape(n, ps)
        off = {f["name"]: (int(f["offset"]), int(f["datatype"])) for f in fl}
        dt = {1: np.int8, 2: np.uint8, 3: np.int16, 4: np.uint16, 5: np.int32, 6: np.uint32, 7: np.float32,
              8: np.float64}

        def col(k, default=0.0):
            if k not in off:
                return np.full(n, default, np.float32)
            o, ty = off[k]
            d = np.dtype(dt[ty])
            return b[:, o:o + d.itemsize].copy().view(d).ravel().astype(np.float32 if ty != 8 else np.float64)
        xyz = np.stack([col("x"), col("y"), col("z")], axis=1).astype(np.float64)
        inten, refl, t = col("intensity"), col("reflectivity"), col("t").astype(np.float64)
    r = np.linalg.norm(xyz, axis=1)
    valid = np.isfinite(r) & (r > 0.3) & (r < 300.0)
    return xyz, {"intensity": inten.astype(np.float32), "reflectivity": refl.astype(np.float32)}, t, valid


class MultSession(object):
    """One capture session folder. Frames = the odometry frames (they pair every sensor by frame number)."""

    def __init__(self, path, odom="auto"):
        """odom: 'odom', 'odom_repaired' or 'auto' (odom_repaired/ when present)."""
        self.path = os.path.abspath(path)
        self.name = os.path.basename(self.path.rstrip("/"))
        self.group = os.path.basename(os.path.dirname(self.path))
        od = "odom_repaired" if odom == "auto" and os.path.isdir(os.path.join(path, "odom_repaired")) else \
            ("odom" if odom == "auto" else odom)
        self.odom_dir = od
        self._cloud_tmpl = None
        self._imu = {}
        self._read_odom()
        self._read_gnss()
        self.lidar_frames = set(_frames(os.path.join(path, "lidar_pointcloud"), ".bin"))
        self.info = self._yaml_or_none("session_info.yaml")
        self.metadata_text = self._text_or_none("ouster_metadata.json")
        self.tf_static = self._yaml_or_none("tf_static.yaml")

    # ------------------------------------------------------------------ small files
    def _yaml_or_none(self, name):
        p = os.path.join(self.path, name)
        if not os.path.exists(p):
            return None
        try:
            return _load_yaml(p)
        except Exception:
            return None

    def _text_or_none(self, name):
        p = os.path.join(self.path, name)
        if not os.path.exists(p):
            return None
        with open(p) as f:
            return f.read()

    def _read_odom(self):
        rows = []
        d = os.path.join(self.path, self.odom_dir)
        for f in _frames(d, ".yaml"):
            try:
                y = _load_yaml(os.path.join(d, f + ".yaml"))
                p = y["pose"]["pose"]
                tw = (y.get("twist") or {}).get("twist") or {}
                rows.append((int(f), int(y["header"]["stamp"]) * 1e-9, p["position"]["x"], p["position"]["y"],
                             p["position"]["z"], p["orientation"]["x"], p["orientation"]["y"], p["orientation"]["z"],
                             p["orientation"]["w"], float((tw.get("linear") or {}).get("x", np.nan))))
            except Exception:
                continue
        a = np.array(rows, dtype=np.float64).reshape(-1, 10)
        a = a[np.argsort(a[:, 0], kind="stable")]
        self.frames = a[:, 0].astype(np.int64)
        self.t_odom = a[:, 1]
        self.odom_xyz = a[:, 2:5]
        self.odom_q = a[:, 5:9]
        self.odom_vx = a[:, 9]
        self.odom_yaw = np.unwrap(yaw_of_quat(self.odom_q)) if len(a) else np.zeros(0)

    def _read_gnss(self):
        """Fixes (one per frame file): stamp, status, service, lat, lon, alt, covariance (9), cov type."""
        out = []
        d = os.path.join(self.path, "gnss")
        for f in _frames(d, ".yaml"):
            try:
                y = _load_yaml(os.path.join(d, f + ".yaml"))
                cov = y.get("position_covariance") or [np.nan] * 9
                st = y.get("status") or {}
                out.append({"frame": int(f), "stamp": int(y["header"]["stamp"]) * 1e-9,
                            "recv_stamp": int((y.get("sync") or {}).get("arrival_ns", y["header"]["stamp"])) * 1e-9,
                            "status": int(st.get("status", -1)), "service": int(st.get("service", 0)),
                            "lat": float(y.get("latitude", np.nan)), "lon": float(y.get("longitude", np.nan)),
                            "alt": float(y.get("altitude", np.nan)), "cov": [float(v) for v in cov][:9],
                            "cov_type": int(y.get("position_covariance_type", 0))})
            except Exception:
                continue
        # duplicate fixes (the same receiver message matched to consecutive frames) are kept once
        seen, uniq = set(), []
        for g in sorted(out, key=lambda r: r["stamp"]):
            k = round(g["stamp"], 6)
            if k in seen:
                continue
            seen.add(k)
            uniq.append(g)
        self.gnss = uniq

    # ------------------------------------------------------------------ IMU streams (recent sessions only)
    def imu_samples(self, which="imu_ouster"):
        """(stamps (N,), orientation xyzw (N, 4), gyro (N, 3), accel (N, 3)) from <which>/samples.csv, or None
        (read once per stream)."""
        if which not in self._imu:
            self._imu[which] = self._read_imu(which)
        return self._imu[which]

    def _read_imu(self, which):
        p = os.path.join(self.path, which, "samples.csv")
        if not os.path.exists(p):
            return None
        rows = []
        with open(p) as f:
            r = csv.reader(f)
            hdr = next(r)
            ix = [hdr.index(k) for k in ("header_stamp_ns", "orientation_x", "orientation_y", "orientation_z",
                                         "orientation_w", "angular_velocity_x", "angular_velocity_y",
                                         "angular_velocity_z", "linear_acceleration_x", "linear_acceleration_y",
                                         "linear_acceleration_z")]
            for s in r:
                try:
                    rows.append([float(s[i]) for i in ix])
                except (ValueError, IndexError):
                    continue
        if not rows:
            return None
        a = np.array(rows)
        a = a[np.argsort(a[:, 0], kind="stable")]
        return a[:, 0] * 1e-9, a[:, 1:5], a[:, 5:8], a[:, 8:11]

    # ------------------------------------------------------------------ clouds
    def has_cloud(self, frame):
        return "%07d" % frame in self.lidar_frames

    def cloud_meta(self, frame):
        p = os.path.join(self.path, "lidar_pointcloud", "%07d.yaml" % frame)
        return _load_yaml(p) if os.path.exists(p) else None

    def cloud(self, frame, full_meta=False):
        """(xyz, attrs, t_ns, valid, meta) of one frame; meta (the yaml) is read once and reused as a layout template
        unless full_meta (then also the per-frame timestamp / sync block)."""
        if full_meta or self._cloud_tmpl is None:
            meta = self.cloud_meta(frame) or {}
            if self._cloud_tmpl is None and meta.get("fields"):
                self._cloud_tmpl = {k: meta[k] for k in ("fields", "width", "height", "point_step") if k in meta}
        else:
            meta = self._cloud_tmpl
        with open(os.path.join(self.path, "lidar_pointcloud", "%07d.bin" % frame), "rb") as f:
            raw = f.read()
        xyz, attrs, t, valid = decode_cloud(raw, meta if meta.get("fields") else (self._cloud_tmpl or {}))
        return xyz, attrs, t, valid, meta

    def lidar_clock(self, sample=25):
        """'unix' if the LiDAR timestamps agree with the odometry stamps within 1 s on a sample of frames, else
        'sensor'. Returns (kind, median (lidar timestamp + median point time - odometry stamp) s)."""
        fr = [f for f in self.frames if self.has_cloud(f)]
        if not fr:
            return "none", float("nan")
        pick = [fr[int(i)] for i in np.linspace(0, len(fr) - 1, min(sample, len(fr)))]
        tod = dict(zip(self.frames.tolist(), self.t_odom.tolist()))
        d = []
        for f in pick:
            m = self.cloud_meta(f) or {}
            ts = int(m.get("timestamp", 0) or 0) * 1e-9
            sync = m.get("sync") or {}
            fov = 0.5 * (int(sync.get("fov_t_min_ns", 0) or 0) + int(sync.get("fov_t_max_ns", 0) or 0)) * 1e-9
            d.append(ts + fov - tod[f])
        med = float(np.median(d))
        return ("unix" if abs(med) < 1.0 else "sensor"), med

    # ------------------------------------------------------------------ extrinsics
    def extrinsics_from_tf(self):
        """(T_base_scan 4x4, antenna_in_base (3,)) from tf_static.yaml (base_link -> os_sensor / gps_link), or None."""
        if not self.tf_static:
            return None
        up = {}
        for t in self.tf_static.get("transforms", []):
            tr, ro = t["translation"], t["rotation"]
            up[t["child"]] = (t["parent"], pose_matrix(np.array([tr["x"], tr["y"], tr["z"]], float),
                                                       np.array([ro["x"], ro["y"], ro["z"], ro["w"]], float)))

        def chain(child):
            T, link = np.eye(4), child
            while link != "base_link":
                if link not in up:
                    return None
                p, Tj = up[link]
                T = Tj @ T
                link = p
            return T
        Ts, Tg = chain("os_sensor"), chain("gps_link")
        if Ts is None or Tg is None:
            return None
        return Ts, Tg[:3, 3]

    def recording_intervals(self, gap_s=10.0):
        """Index ranges [a, b) of the frames split at gaps > gap_s (recording paused)."""
        if len(self.t_odom) == 0:
            return []
        cuts = np.r_[0, np.where(np.diff(self.t_odom) > gap_s)[0] + 1, len(self.t_odom)]
        return [(int(a), int(b)) for a, b in zip(cuts[:-1], cuts[1:])]

    def describe(self):
        return {"path": self.path, "group": self.group, "frames": int(len(self.frames)), "odom": self.odom_dir,
                "gnss_fixes": len(self.gnss), "lidar_frames": len(self.lidar_frames),
                "imu_csv": [w for w in ("imu_ouster", "imu_um7")
                            if os.path.exists(os.path.join(self.path, w, "samples.csv"))],
                "ouster_metadata": self.metadata_text is not None, "tf_static": self.tf_static is not None}


def metadata_digest(text):
    from .sensor import ouster_metadata_digest
    return ouster_metadata_digest(text) if text else None


def dump_json(d):
    return json.dumps(d, sort_keys=True)


# ---------------------------------------------------------------------------------------------- map sessions
# Keyframe policy for ~1 Hz frames at <= 1 m/s: every moving frame is a keyframe (the defaults' 1 m would keep only
# every second frame of a forward-looking wedge).
MULT_RECORDER_CFG = {"kf_min_dist_m": 0.5, "kf_min_angle_deg": 5.0, "kf_max_interval_s": 10.0,
                     "kf_still_dist_m": 0.1, "kf_still_angle_deg": 2.0}
# Extrinsics of the Husky A200 (URDF of the 2026-11-30 bags; tf_static.yaml of the sessions that have it agrees)
DEFAULT_T_BASE_SCAN = [0.0062, 0.0, 0.825, 0.0, 0.0, 0.0, 1.0]
DEFAULT_ANTENNA_IN_BASE = [0.52487, 0.0, 0.49639]


def cloud_fov_deg(xyz):
    """[horizontal, vertical] field of view (deg) covered by a cloud in the sensor frame (0.5-99.5 % of the azimuths /
    elevations): ~[36, 22] for the camera-FOV crops; recorded as session.yaml sensor.lidar_fov_deg (the builder
    treats sessions under 180 deg as narrow-FOV)."""
    xyz = np.asarray(xyz, float)
    az = np.degrees(np.arctan2(xyz[:, 1], xyz[:, 0]))
    if np.ptp(az) > 180.0:                       # wrap around the back: measure around 180 deg
        az = np.mod(az, 360.0)
    el = np.degrees(np.arctan2(xyz[:, 2], np.hypot(xyz[:, 0], xyz[:, 1])))
    h = float(np.diff(np.percentile(az, [0.5, 99.5]))[0])
    v = float(np.diff(np.percentile(el, [0.5, 99.5]))[0])
    return [round(min(h, 360.0), 1), round(v, 1)]


def iso_session_stamp(name):
    """'mult_30-11-2026_16h37m' -> '2026-11-30_16h37m' (the map sessions' naming); other names unchanged."""
    s = name[5:] if name.startswith("mult_") else name
    p = s.split("_", 1)
    d = p[0].split("-")
    if len(d) == 3 and len(d[2]) == 4 and all(x.isdigit() for x in d):
        return "-".join((d[2], d[1], d[0])) + ("_" + p[1] if len(p) > 1 else "")
    return s


def _rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def motion_prior(ms, a, b, t, steps=None, yaw="auto", gyro_bias=None, log=None):
    """Per-frame motion prior over frames [a, b): (step_m (n,), dyaw (n,), yaw_sigma_deg (n,), info).
    Distance: increments of the session's odometry (odom/ or odom_repaired/), or `steps` {frame: (step_m, dyaw or
    None)} (e.g. the mult_audit LiDAR pair registrations) where given. Yaw: the Ouster gyro integrated (bias = median
    rate while standing still) when imu_ouster/samples.csv exists and yaw is 'auto' / 'gyro' (the EKF yaw of the
    sessions is held by the UM7 magnetometer and is disturbed near buildings), else the odometry yaw."""
    log = log or (lambda m: None)
    n = b - a
    P = ms.odom_xyz[a:b, :2]
    step = np.r_[0.0, np.linalg.norm(np.diff(P, axis=0), axis=1)]
    dyaw = np.r_[0.0, np.diff(ms.odom_yaw[a:b])]
    ysig = np.full(n, 2.0)
    info = {"distance": "odometry (%s)" % ms.odom_dir, "yaw": "odometry (%s)" % ms.odom_dir}
    if steps:
        k = 0
        for i in range(1, n):
            s = steps.get(int(ms.frames[a + i]))
            if s is not None and np.isfinite(s[0]):
                step[i] = s[0]
                k += 1
                if len(s) > 1 and s[1] is not None and np.isfinite(s[1]):
                    dyaw[i] = s[1]
        info["distance"] = "external steps on %d of %d frames, else odometry" % (k, n - 1)
    if yaw in ("auto", "gyro"):
        imu = ms.imu_samples("imu_ouster")
        if imu is not None and len(imu[0]) > 100:
            ti, gz = imu[0], imu[2][:, 2]
            if gyro_bias is None:
                still = np.interp(ti, t, (np.r_[0.0, step[1:]] < 0.02).astype(float)) > 0.5
                gyro_bias = float(np.median(gz[still])) if still.sum() > 500 else float(np.median(gz))
            yg = np.r_[0.0, np.cumsum(0.5 * (gz[1:] + gz[:-1] - 2 * gyro_bias) * np.diff(ti))]
            dyaw = np.r_[0.0, np.diff(np.interp(t, ti, yg))]
            ysig[:] = 0.5
            info["yaw"] = "Ouster gyro z integrated (bias %.5f rad/s)" % gyro_bias
        elif yaw == "gyro":
            log("warning: no imu_ouster/samples.csv: odometry yaw used")
    return step, dyaw, ysig, info


def frame_times(ms, a, b, clock=None):
    """Capture time of the cloud of frames [a, b): LiDAR timestamp + FOV time when the LiDAR clock is unix, else the
    odometry stamp (the cloud lies within ~0.1 s of it)."""
    clock = clock or ms.lidar_clock()
    t = ms.t_odom[a:b].copy()
    if clock[0] == "unix" and np.isfinite(clock[1]):
        t = t + clock[1]
    return t


def generate_session(ms, out_root, name=None, interval=None, robot="husky_a200", lo_params=None, steps=None,
                     yaw="auto", T_base_scan=None, antenna_in_base=None, extrinsics_note=None, max_frames=None,
                     cfg=None, log=None, progress_every=200):
    """One map session from one recording interval of a MultSession: LiDAR odometry over the camera-FOV clouds
    (sparse_lo.SparseLidarOdometry, seeded by motion_prior) -> SessionRecorder (same format and code as the robot).
    Returns (session path, stats)."""
    import time
    from .geometry import inv
    from .keyframes import GnssFix
    from .offline import software_info
    from .recorder import SessionRecorder, merged_config
    from .sensor import ouster_metadata_digest, tq_list, tq_matrix
    from .sparse_lo import SparseLidarOdometry

    log = log or (lambda m: print(m, flush=True))
    ivs = ms.recording_intervals()
    if interval is None:
        interval = int(np.argmax([b - a for a, b in ivs]))
    a, b = ivs[interval]
    if max_frames:
        b = min(b, a + int(max_frames))
    clock = ms.lidar_clock()
    t = frame_times(ms, a, b, clock)
    step, dyaw, ysig, pinfo = motion_prior(ms, a, b, t, steps=steps, yaw=yaw, log=log)
    tf = ms.extrinsics_from_tf()
    src = []
    if T_base_scan is not None:
        Tbs = tq_matrix(T_base_scan)
        src.append("T_base_scan given")
    elif tf is not None:
        Tbs = tf[0]
        src.append("tf_static.yaml base_link->os_sensor")
    else:
        Tbs = tq_matrix(DEFAULT_T_BASE_SCAN)
        src.append("default T_base_scan (2026-11-30 URDF)")
    if antenna_in_base is not None:
        ant = list(antenna_in_base)
        src.append("antenna_in_base given")
    elif tf is not None:
        ant = [float(v) for v in tf[1]]
        src.append("tf_static.yaml base_link->gps_link")
    else:
        ant = list(DEFAULT_ANTENNA_IN_BASE)
        src.append("default antenna (2026-11-30 URDF)")
    Tsb = inv(Tbs)
    extr = {"T_base_scan": tq_list(Tbs), "gnss_antenna_in_base": [round(float(v), 6) for v in ant],
            "source": ", ".join(src)}
    if extrinsics_note:
        extr["note"] = extrinsics_note
    lo = SparseLidarOdometry(lo_params)
    fov = None
    for f in ms.frames[a:b]:
        if ms.has_cloud(int(f)):
            xyz, _, _, valid, _ = ms.cloud(int(f))
            if valid.sum() >= 1000:
                fov = cloud_fov_deg(xyz[valid])
                break
    sensor = {"lidar_fov_deg": fov,
              "lidar": ouster_metadata_digest(ms.metadata_text) if ms.metadata_text else
              {"note": "no ouster_metadata.json in the capture session (same robot / sensor assumed)"},
              "input": "camera-FOV crop of /ouster/points per camera frame (~1 Hz, 64 x 79 points)",
              "imu": "imu_ouster/samples.csv (os_imu, axes = os_sensor)" if ms.imu_samples("imu_ouster") is not None
              else "none"}
    meta = {"robot": robot,
            "source": {"kind": "offline", "generator": "session_from_mult.py", "mult_session": ms.path,
                       "mult_group": ms.group, "interval": [int(interval), int(a), int(b)], "odom_dir": ms.odom_dir,
                       "lidar_clock": {"kind": clock[0], "median_offset_s": round(float(clock[1]), 4)},
                       "frame_time": "LiDAR timestamp + camera-FOV time" if clock[0] == "unix" else "odometry stamp",
                       "trajectory": {"name": "sparse_lo", "kind": "lidar odometry of the camera-FOV clouds "
                                      "(scan-to-local-map point-to-plane ICP with an odometry prior)",
                                      "prior": pinfo,
                                      "params": {k: list(v) if isinstance(v, tuple) else v for k, v in lo.p.items()}},
                       "deskew": "none (the cropped cloud spans ~8 ms of the sweep: < 1 cm at 1 m/s)"},
            "sensor": sensor, "frames": {"odom": "sparse_lo_odom", "scan": "os_sensor", "base": "base_link"},
            "extrinsics": extr, "software": software_info()}
    if name is None:
        name = "%s_%s_mult" % (robot, iso_session_stamp(ms.name))
        if len(ivs) > 1:
            name += "_%d" % interval
    rc = merged_config(dict(MULT_RECORDER_CFG, **(cfg or {})))
    rec = SessionRecorder(out_root, meta, rc, name=name, log=log)
    imu = ms.imu_samples("imu_ouster")
    gn = [g for g in ms.gnss if t[0] - 5.0 <= g["stamp"] <= t[-1] + 5.0]
    gi = 0
    ii = 0
    T = np.zeros((b - a, 4, 4))
    used = {"icp": 0, "prior": 0, "gated": 0}
    inl = []
    tic = time.time()
    for i in range(b - a):
        f = int(ms.frames[a + i])
        # streams up to this frame
        while gi < len(gn) and gn[gi]["stamp"] <= t[i]:
            g = gn[gi]
            rec.add_gnss(GnssFix(g["stamp"], g["recv_stamp"], g["status"], g["service"], g["lat"], g["lon"], g["alt"],
                                 g["cov"], g["cov_type"]))
            gi += 1
        if imu is not None:
            while ii < len(imu[0]) and imu[0][ii] <= t[i]:
                rec.add_imu(imu[0][ii], imu[3][ii])
                ii += 1
        if ms.has_cloud(f):
            xyz, attrs, _, valid, _ = ms.cloud(f)
            xyz, attrs = xyz[valid], {k: v[valid] for k, v in attrs.items()}
        else:
            xyz = np.zeros((0, 3))
            attrs = {"intensity": np.zeros(0, np.float32), "reflectivity": np.zeros(0, np.float32)}
        if i == 0:
            T_pred = Tbs.copy()
        else:
            D = np.eye(4)
            D[:3, :3] = _rot_z(dyaw[i])
            D[:3, 3] = [step[i] * np.cos(dyaw[i] / 2), step[i] * np.sin(dyaw[i] / 2), 0.0]
            T_pred = T[i - 1] @ Tsb @ D @ Tbs
        T[i], li = lo.step(xyz, T_pred, step[i], dyaw[i], ysig[i])
        used[li.get("used", "prior")] = used.get(li.get("used", "prior"), 0) + 1
        if "inlier_frac" in li:
            inl.append(li["inlier_frac"])
        rec.add_odom(t[i], T[i])
        wy = ms.odom_yaw[a + i]
        rec.add_wheel(t[i], ms.odom_xyz[a + i, 0], ms.odom_xyz[a + i, 1], wy)
        if len(xyz) >= 100:
            rec.add_scan(t[i], T[i], xyz, attrs)
        else:
            rec.poll(t[i])
        if progress_every and (i + 1) % progress_every == 0:
            log("  %d/%d frames  %.0f s" % (i + 1, b - a, time.time() - tic))
    while gi < len(gn):
        g = gn[gi]
        rec.add_gnss(GnssFix(g["stamp"], g["recv_stamp"], g["status"], g["service"], g["lat"], g["lon"], g["alt"],
                             g["cov"], g["cov_type"]))
        gi += 1
    stats = {"frames": int(b - a), "lo_icp": used.get("icp", 0), "lo_prior": used.get("prior", 0),
             "lo_gated": used.get("gated", 0), "lo_inlier_median": round(float(np.median(inl)), 3) if inl else None,
             "wall_s": round(time.time() - tic, 1)}
    path = rec.close({"stats": stats})
    return path, {"stats": stats, "t": t, "T": T, "frames": ms.frames[a:b]}
