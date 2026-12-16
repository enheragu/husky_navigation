"""Divergence guard of the LiDAR odometry (no ROS): FAST-LIO pose jumps, impossible speeds (absolute and against
the wheel odometry), vertical runaway, IMU / odometry gaps, and FAST-LIO restarts (a new camera_init frame).

health(): "ok", "warn" (degraded: short gaps, wheel / LiDAR speed disagreement that may be wheel slip) or "fail"
(the odometry cannot be trusted any more: it latches until reset(), i.e. until a new odometry segment starts).
`onset` is the stamp where the failing condition started (the last trustworthy odometry is before it).
clean_for(now): time since any failure condition last held (a new segment may start once it is long enough)."""
import collections
import math

import numpy as np

from map_session_logger.geometry import inv, is_odometry_restart, rot_angle

GUARD_DEFAULTS = {
    "max_speed_mps": 2.5,          # Husky A200 tops at ~1 m/s: faster LiDAR odometry is a failure
    "max_rate_dps": 150.0,         # turn rate between consecutive odometry messages
    "jump_tol_m": 0.3,             # extra displacement tolerated between two odometry messages
    "window_s": 0.5,               # speed estimation window
    "speed_fail_s": 0.3,           # sustained this long -> fail
    "max_vz_mps": 0.5,             # vertical speed (ramps on campus < 0.15 m/s)
    "warn_vz_mps": 0.25,           # vertical speed above this: warning (DEGRADED) before it becomes a failure
    "wheel_ratio": 1.6,            # LiDAR speed > ratio * wheel speed + margin, sustained -> fail
    "wheel_margin_mps": 0.6,
    "wheel_fail_s": 1.5,
    "wheel_timeout_s": 1.0,        # no wheel odometry newer than this: wheel check skipped
    "still_mismatch_s": 5.0,       # wheels moving (> 0.3 m/s), LiDAR still (< 0.05 m/s) this long -> warn
    "imu_gap_warn_s": 0.25,
    "imu_gap_fail_s": 1.0,         # between the stamps of two messages: data were lost
    "odom_gap_warn_s": 0.35,
    "odom_gap_fail_s": 2.0,        # (same)
    "silence_fail_s": 4.0,         # nothing received for this long, on the clock: late data are not lost data
    "reset_dist_m": 0.5,           # a new FAST-LIO run starts at the origin of a new camera_init frame
}


class OdomGuard(object):
    def __init__(self, params=None):
        self.p = dict(GUARD_DEFAULTS)
        self.p.update(params or {})
        self.reset()
        self.last_imu = None
        self.wheel = collections.deque(maxlen=400)   # (t, v)

    def reset(self):
        """Start a new odometry segment (after a restart / once the old segment was abandoned)."""
        self.hist = collections.deque()              # (t, p (3,))
        self.last_T = None
        self.last_t = None
        self.failed = None                           # (reason, onset) once latched
        self.warn = {}
        self._since = {}                             # condition -> first time it held
        self.anomaly_t = None                        # last time a failure condition held
        self.v_lidar = None

    # ------------------------------------------------------------------ inputs
    def on_imu(self, t):
        if self.last_imu is not None and t - self.last_imu > self.p["imu_gap_fail_s"] and self.last_t is not None:
            self._fail("imu_gap %.1f s" % (t - self.last_imu), self.last_imu)
        self.last_imu = float(t)

    def on_wheel(self, t, v):
        self.wheel.append((float(t), float(v)))

    def on_odometry(self, t, T):
        """Returns 'reset' when this message starts a new FAST-LIO run (new camera_init), else None."""
        t = float(t)
        p = self.p
        ev = None
        if self.last_T is not None:
            dt = t - self.last_t
            Trel = inv(self.last_T) @ T
            d = float(np.linalg.norm(Trel[:3, 3]))
            a = float(rot_angle(Trel[:3, :3]))
            if is_odometry_restart(self.last_T, T, p["reset_dist_m"]):
                ev = "reset"
            elif dt <= 0:
                pass
            elif d > p["max_speed_mps"] * dt + p["jump_tol_m"]:
                self._fail("jump %.2f m in %.2f s" % (d, dt), self.last_t)
            elif math.degrees(a) > p["max_rate_dps"] * dt + 5.0:
                self._fail("rotation jump %.0f deg in %.2f s" % (math.degrees(a), dt), self.last_t)
            if dt > p["odom_gap_fail_s"] and ev is None:
                self._fail("odometry gap %.1f s" % dt, self.last_t)
        if ev == "reset":
            self.reset()
        self.last_T = np.array(T, dtype=float)
        self.last_t = t
        self.hist.append((t, self.last_T[:3, 3].copy()))
        while self.hist and t - self.hist[0][0] > 3.0 * p["window_s"]:
            self.hist.popleft()
        self._check_speeds(t)
        return ev

    # ------------------------------------------------------------------ checks
    def _hold(self, name, cond, t, need, anomaly=True):
        """True when cond has held for `need` seconds (onset kept in self._since)."""
        if not cond:
            self._since.pop(name, None)
            return False
        if anomaly:
            self.anomaly_t = t
        t0 = self._since.setdefault(name, t)
        return t - t0 >= need

    def _check_speeds(self, t):
        p = self.p
        w = p["window_s"]
        old = None
        for tt, pp in self.hist:
            if t - tt <= w:
                old = (tt, pp)
                break
        if old is None or t - old[0] < 0.5 * w:
            return
        dt = t - old[0]
        dp = self.hist[-1][1] - old[1]
        vh = float(np.hypot(dp[0], dp[1]) / dt)
        vz = float(abs(dp[2]) / dt)
        self.v_lidar = vh
        if self._hold("speed", vh > p["max_speed_mps"], t, p["speed_fail_s"]):
            self._fail("speed %.1f m/s" % vh, self._since["speed"] - w)
        if self._hold("vz", vz > p["max_vz_mps"], t, p["speed_fail_s"]):
            self._fail("vertical speed %.2f m/s" % vz, self._since["vz"] - w)
        if vz > p["warn_vz_mps"]:
            self.warn["vz"] = "vertical speed %.2f m/s" % vz
        else:
            self.warn.pop("vz", None)
        vw = self.wheel_speed(t - w, t)
        if vw is not None:
            lim = p["wheel_ratio"] * vw + p["wheel_margin_mps"]
            if self._hold("wheel", vh > lim, t, p["wheel_fail_s"]):
                self._fail("LiDAR speed %.1f m/s vs wheels %.1f m/s" % (vh, vw), self._since["wheel"] - w)
            if self._hold("still", vw > 0.3 and vh < 0.05, t, p["still_mismatch_s"], anomaly=False):
                self.warn["still"] = "wheels %.1f m/s, LiDAR still" % vw
            else:
                self.warn.pop("still", None)

    def wheel_speed(self, t0, t1):
        """Mean |v| of the wheel odometry in [t0, t1], or None if stale."""
        if not self.wheel or self.wheel[-1][0] < t1 - self.p["wheel_timeout_s"]:
            return None
        v = [abs(vv) for tt, vv in self.wheel if t0 <= tt <= t1]
        return float(np.mean(v)) if v else None

    def _fail(self, reason, onset):
        self.anomaly_t = max(self.anomaly_t or -1e18, self.last_t if self.last_t is not None else onset)
        if self.failed is None:
            self.failed = (reason, float(onset))

    def clean_for(self, now):
        return float("inf") if self.anomaly_t is None else now - self.anomaly_t

    def health(self, now, clock=True, idle_since=None):
        """('ok' | 'warn' | 'fail', reasons list, onset or None). clock=False skips the silence checks against `now`
        (the caller was busy: its message callbacks may simply not have run yet). idle_since: end of the caller's last
        heavy work; a silence counts from there at the earliest."""
        if self.failed is not None:
            return "fail", [self.failed[0]], self.failed[1]
        reasons = list(self.warn.values())
        p = self.p
        if not clock:
            return ("warn" if reasons else "ok"), reasons, None
        for last, name, label in ((self.last_imu, "imu", "imu"), (self.last_t, "odom", "odometry")):
            if last is None:
                continue
            silence = now - (last if idle_since is None else max(last, idle_since))
            if silence > p[name + "_gap_warn_s"]:
                reasons.append("%s silent for %.2f s" % (label, silence))
                if silence > p["silence_fail_s"] and self.last_t is not None:
                    self._fail("%s silent for %.1f s" % (label, now - last), last)
                    return "fail", [self.failed[0]], self.failed[1]
        return ("warn" if reasons else "ok"), reasons, None
