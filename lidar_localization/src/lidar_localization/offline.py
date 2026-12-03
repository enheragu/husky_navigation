"""Offline driver of the Localizer (no ROS): replays a FAST-LIO recording (tools/record_fastlio.py) plus the light
topics of the bag (a `small.npz` extract of the bag's light topics) through the same core as the node, in time order, with
optional fault injection. Used by tools/eval_offline.py and the tests.

small.npz columns: ouster__imu / imu__data [t_bag, t_hdr, wx, wy, wz, ax, ay, az, qx, qy, qz, qw], joint_states
[t, pos x4, vel x4 (FL, FR, RL, RR)], gnss__fix [t, status, lat, lon, alt, var_e], odometry__dead_reckoning
[t, x, y, z, qx, qy, qz, qw, vx, wz] (the robot's ekf_se_odom = TF odom -> base_link)."""
import bisect
import glob
import math
import os
import time

import numpy as np

from map_session_logger.geometry import inv, pose_matrix, rot_z

WHEEL_RADIUS, SPEED_SCALE = 0.1651, 0.944


class Recording(object):
    def __init__(self, rec_dir, small_npz):
        self.dir = rec_dir
        st, tt, qq = [], [], []
        for f in sorted(glob.glob(os.path.join(rec_dir, "odom_*.npz"))):
            z = np.load(f)
            st.append(z["stamp"]), tt.append(z["t"]), qq.append(z["q"])
        st, tt, qq = np.concatenate(st), np.concatenate(tt), np.concatenate(qq)
        o = np.argsort(st, kind="stable")
        keep = np.r_[True, np.diff(st[o]) > 0]
        self.odom_t = st[o][keep]
        self.odom_T = pose_matrix(tt[o][keep], qq[o][keep])
        self.scan_files = sorted(glob.glob(os.path.join(rec_dir, "scans_*.npz")))
        self.scan_t = []
        for f in self.scan_files:
            with np.load(f) as z:
                self.scan_t.append(z["stamp"])
        d = np.load(small_npz, allow_pickle=True)
        self.imu = d["ouster__imu"]
        self.js = d["joint_states"]
        self.gnss = d["gnss__fix"]
        self.ekf = d["odometry__dead_reckoning"]
        self.ekf_T = pose_matrix(self.ekf[:, 1:4], self.ekf[:, 4:8])
        self.t0 = float(self.odom_t[0])

    def scans(self, t_from=-1e18, t_to=1e18):
        """(t, xyz float32 body frame) in time order."""
        for f, ts in zip(self.scan_files, self.scan_t):
            if ts[-1] < t_from or ts[0] > t_to:
                continue
            with np.load(f) as z:
                n, xyz = z["n"], z["xyz"]
            off = np.r_[0, np.cumsum(n)]
            for k, t in enumerate(ts):
                if t_from <= t <= t_to:
                    yield float(t), xyz[off[k]:off[k + 1]].astype(np.float32) * 0.01

    def ekf_lookup(self, t):
        """T_odom_base at t (interpolated in xy / yaw; the EKF runs in 2D mode), or None."""
        ts = self.ekf[:, 0]
        j = bisect.bisect_left(ts, t)
        if j <= 0 or j >= len(ts) or ts[j] - ts[j - 1] > 0.5:
            return None
        a = (t - ts[j - 1]) / (ts[j] - ts[j - 1])
        A, B = self.ekf_T[j - 1], self.ekf_T[j]
        ya, yb = math.atan2(A[1, 0], A[0, 0]), math.atan2(B[1, 0], B[0, 0])
        dy = (yb - ya + math.pi) % (2 * math.pi) - math.pi
        T = np.eye(4)
        T[:3, :3] = rot_z(ya + a * dy)
        T[:3, 3] = A[:3, 3] + a * (B[:3, 3] - A[:3, 3])
        return T

    def wheel_speed(self):
        """(t, v) from the joint velocities like wheel_odom_fix (speed scale 0.944)."""
        v = SPEED_SCALE * WHEEL_RADIUS * 0.25 * self.js[:, 5:9].sum(axis=1)
        return self.js[:, 0], v


def load_odometry_bag(path, topic="/Odometry"):
    """(stamps (N,), T (N,4,4)) of a nav_msgs/Odometry topic in a ROS1 bag (rosbags, no ROS needed)."""
    from rosbags.rosbag1 import Reader
    from rosbags.typesys import Stores, get_typestore
    ts = get_typestore(Stores.ROS1_NOETIC)
    st, tq = [], []
    with Reader(path) as r:
        conns = [c for c in r.connections if c.topic == topic]
        for c, _, raw in r.messages(connections=conns):
            m = ts.deserialize_ros1(raw, c.msgtype)
            p, q = m.pose.pose.position, m.pose.pose.orientation
            st.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
            tq.append((p.x, p.y, p.z, q.x, q.y, q.z, q.w))
    tq = np.array(tq)
    return np.array(st), pose_matrix(tq[:, :3], tq[:, 3:])


class Faults(object):
    """Fault injection on the odometry stream.
      diverge:<t>[:<accel>]   FAST-LIO diverges from bag time t (s from the start): accelerating drift down and
                              sideways (accel m/s^2, default 1.0) until a restart is requested, which takes
                              restart_delay s; then the recorded odometry resumes in a new camera_init frame.
      jump:<t>:<dx>:<dy>:<dyaw_deg>   a one-off discontinuity (the odometry continues consistently afterwards)
      gap:<t>:<dur>           no IMU / odometry / scans for dur s (FAST-LIO waiting for IMU), then resumes
    replacement=(stamps, T): another FAST-LIO run of the same bag (e.g. the robot's run that really diverged) is used
    as the odometry until a restart is requested; the restarted FAST-LIO is the recording, re-based.
    """

    def __init__(self, specs, t0, restart_delay=4.0, replacement=None):
        self.items = []
        for s in specs or []:
            f = s.split(":")
            self.items.append((f[0], float(f[1]) + t0, [float(x) for x in f[2:]]))
        self.restart_delay = restart_delay
        self.restart_at = None         # time the restarted FAST-LIO resumes
        self.rebase = None             # T_ci_body(t_restart) of the recorded run
        self.diverging = False
        self.rep = None
        if replacement is not None:
            self.rep = (np.asarray(replacement[0], float), replacement[1])
        self.rep_base = None

    def request_restart(self, t):
        if self.restart_at is None or t > self.restart_at:
            self.restart_at = t + self.restart_delay
            self.diverging = False

    def replacing(self, t):
        """The replacement run is the odometry until a restart is requested (then nothing until the restart)."""
        return self.rep is not None and self.restart_at is None

    def replacement_odom(self, k):
        Tr = self.rep[1][k]
        if self.rep_base is None:
            self.rep_base = inv(Tr)
        return self.rep_base @ Tr

    def gap(self, t):
        for k, t0, a in self.items:
            if k == "gap" and t0 <= t < t0 + a[0]:
                return True
        if self.restart_at is not None and self.rebase is None and t < self.restart_at:
            return True
        return False

    def odom(self, t, T):
        """Faulty version of the recorded pose T at t (None = not published)."""
        if self.gap(t):
            return None
        if self.restart_at is not None and t >= self.restart_at:
            if self.rebase is None:
                self.rebase = inv(T)
            return self.rebase @ T
        if self.replacing(t):
            return None                # the replacement run publishes instead (replacement_odom)
        for k, t0, a in self.items:
            if k == "jump" and t >= t0:
                J = np.eye(4)
                J[:3, :3] = rot_z(math.radians(a[2]))
                J[:3, 3] = [a[0], a[1], 0.0]
                T = J @ T
            if k == "diverge" and t >= t0 and self.restart_at is None:
                acc = a[0] if a else 1.0
                dt = t - t0
                D = np.eye(4)
                D[:3, 3] = [0.3 * acc * dt * dt, 0.2 * acc * dt * dt, -0.5 * acc * dt * dt]
                D[:3, :3] = rot_z(math.radians(2.0 * dt * dt))
                T = D @ T
        return T


def run(loc, rec, t_from=None, t_to=None, faults=None, gnss=True, gnss_offset=(0.0, 0.0), priors=(), step_dt=0.1,
        imu_decimate=2, rebase_start=True, progress=None):
    """Feeds the recording to `loc` between bag times t_from / t_to (absolute stamps; None = all). The FAST-LIO
    odometry is re-based at t_from (identity there, like a FAST-LIO started at t_from). priors: [(t, T_map_base,
    sigma_xy, sigma_yaw)] operator priors. Returns a dict of arrays sampled at every odometry message."""
    t_from = rec.odom_t[0] if t_from is None else t_from
    t_to = rec.odom_t[-1] if t_to is None else t_to
    faults = faults or Faults([], rec.t0)
    if loc.restart_cb is None:
        loc.restart_cb = lambda reason: faults.request_restart(loc.now)
    i0 = int(np.searchsorted(rec.odom_t, t_from))
    base = inv(rec.odom_T[i0]) if rebase_start else np.eye(4)
    ev = []
    for i in range(i0, len(rec.odom_t)):
        if rec.odom_t[i] > t_to:
            break
        ev.append((rec.odom_t[i], 1, i))
    imu = rec.imu[(rec.imu[:, 1] >= t_from) & (rec.imu[:, 1] <= t_to)][::imu_decimate]
    ev += [(r[1], 0, k) for k, r in enumerate(imu)]
    wt, wv = rec.wheel_speed()
    m = (wt >= t_from) & (wt <= t_to)
    ev += [(t, 3, v) for t, v in zip(wt[m], wv[m])]
    if gnss:
        g = rec.gnss[(rec.gnss[:, 0] >= t_from) & (rec.gnss[:, 0] <= t_to)]
        ev += [(r[0], 4, k) for k, r in enumerate(g)]
    else:
        g = None
    ev += [(t, 5, k) for k, (t, _, _, _) in enumerate(priors) if t_from <= t <= t_to]
    if faults.rep is not None:
        ev += [(t, 6, k) for k, t in enumerate(faults.rep[0]) if t_from <= t <= t_to]
    ev.sort(key=lambda e: (e[0], 0.9 if e[1] == 6 else e[1]))   # a replacement odometry precedes the scan it carries
    scan_it = rec.scans(t_from, t_to)
    nxt = next(scan_it, None)
    out = {"t": [], "status": [], "lock": [], "T": [], "sxy": [], "syaw": [], "Tmo": [], "segment": []}
    next_step = t_from
    cpu0 = time.process_time()
    work_cpu = {"track": 0.0, "reloc": 0.0, None: 0.0}
    n_done = 0
    for t, kind, i in ev:
        if kind not in (1, 6) and loc.now is not None and t >= next_step:
            loc.step(t)                    # the clock runs on during data outages
            next_step = t + step_dt
        if kind == 0:
            if not faults.gap(t):
                loc.on_imu(t, imu[i, 5:8])
        elif kind == 3:
            loc.on_wheel(t, i)
        elif kind == 4:
            r = g[i]
            if r[1] >= 0 and np.isfinite(r[2]):
                lat, lon = r[2], r[3]
                if gnss_offset[0] or gnss_offset[1]:
                    e = loc.map.enu.to_enu(lat, lon, loc.map.enu.h0) + np.array([gnss_offset[0], gnss_offset[1], 0.0])
                    lat, lon, _ = loc.map.enu.to_geodetic(e)
                loc.on_gnss(t, float(lat), float(lon), int(r[1]), float(r[5]), float(r[5]))
        elif kind == 5:
            pt = priors[i]
            loc.set_prior(pt[0], pt[1], pt[2], pt[3])
        elif kind in (1, 6):
            if kind == 6:
                if not faults.replacing(t):
                    continue
                T = faults.replacement_odom(i)
                loc.on_odometry(t, T)
            else:
                T = faults.odom(t, base @ rec.odom_T[i])
                # scans with this stamp (FAST-LIO publishes the scan with the odometry stamp)
                while nxt is not None and nxt[0] < t - 1e-6:
                    nxt = next(scan_it, None)
                scan = nxt[1] if nxt is not None and abs(nxt[0] - t) < 1e-6 else None
                if scan is not None:
                    nxt = next(scan_it, None)
                if faults.replacing(t) and scan is not None and not faults.gap(t):
                    loc.on_scan(t, scan)       # pose interpolated from the replacement odometry
                    continue
                if T is None:
                    continue
                loc.on_odometry(t, T)
                if scan is not None:
                    loc.on_scan(t, scan)
            if t >= next_step:
                c0 = time.process_time()
                w = loc.step(t)
                work_cpu[w] += time.process_time() - c0
                next_step = t + step_dt
            Tb = loc.T_map_body(t)
            out["t"].append(t)
            out["status"].append(loc.status)
            out["lock"].append(loc.lock or "none")
            out["segment"].append(loc.segment)
            out["T"].append(Tb if Tb is not None else np.full((4, 4), np.nan))
            sxy, _, syaw = loc.filter.sigmas() if (loc.lock and loc.filter.initialised) else (np.nan, np.nan, np.nan)
            out["sxy"].append(sxy)
            out["syaw"].append(syaw)
            Tmo = loc.T_map_odom(t)
            out["Tmo"].append(Tmo if Tmo is not None else np.full((4, 4), np.nan))
            n_done += 1
            if progress and n_done % 3000 == 0:
                progress(t, loc)
    res = {k: np.array(v) for k, v in out.items()}
    res["cpu_s"] = time.process_time() - cpu0
    res["work_cpu_s"] = {str(k): v for k, v in work_cpu.items()}
    res["sim_s"] = float(t_to - t_from) if len(out["t"]) == 0 else float(out["t"][-1] - out["t"][0])
    res["events"] = list(loc.events)
    res["registrations"] = list(loc.registrations)
    return res
