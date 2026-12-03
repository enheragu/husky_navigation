"""Wheel odometry that does not depend on the wheel encoder POSITIONS (pure Python, no ROS; Python 3.8+).

Why: at ~1 m/s husky_base intermittently drops the left encoder position (per-cycle delta > 1 rad is treated as an
overflow), so /husky_velocity_controller/odom shows ~half speed and a fake yaw rate. The /joint_states wheel
VELOCITIES stay correct. This estimator uses
  forward speed  v  = speed_scale * wheel_radius * mean(left, right wheel angular velocity)
  heading        yaw = integrated UM7 gyro z, pulled towards the UM7 absolute yaw (magnetometer) by a PI
                       complementary filter that also tracks the gyro bias                    yaw_source "fused"
                     or the UM7 absolute yaw as is (/imu/data orientation)                     yaw_source "um7"
                     or integrated UM7 gyro z, bias re-estimated only at standstill           yaw_source "gyro"
  yaw rate       wz = UM7 gyro z minus the current bias estimate
and dead-reckons x, y with the mid-interval heading. Stale or missing inputs are handled explicitly (see Config).
"""
import math
from collections import deque


def yaw_from_quaternion(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Config(object):
    """All parameters (ROS private params of the node have the same names)."""

    def __init__(self, **kw):
        self.wheel_radius = 0.1651          # m, Husky A200 (husky_control default)
        self.speed_scale = 1.0              # multiplies the wheel speed (config: 0.944, the wheels over-read ~6 %)
        self.yaw_source = "um7"             # "um7" (absolute orientation) | "fused" (gyro + UM7 yaw) | "gyro"
        self.fused_tau = 60.0               # s: time constant of the pull towards the UM7 yaw ("fused")
        self.fused_gate = 0.6               # rad: larger UM7-vs-filter disagreements are not used ("fused")...
        self.fused_reset_after = 30.0       # s: ...unless they last this long: then restart on the UM7 yaw
        self.left_joints = ("front_left_wheel", "rear_left_wheel")
        self.right_joints = ("front_right_wheel", "rear_right_wheel")
        self.track_width_eff = 1.0          # m, skid-steer EFFECTIVE track: wz = (vr - vl) / track; IMU-stale fallback
        self.max_wheel_speed = 25.0         # rad/s (|v| ~ 4 m/s): larger readings are rejected as glitches
        self.max_dt = 0.5                   # s: never integrate across a larger gap between wheel samples
        self.imu_timeout = 0.5              # s: older IMU data -> heading from the wheel speed difference
        self.joint_timeout = 0.5            # s: (node) stop publishing when the wheels are older than this
        self.yaw_offset = 0.0               # rad added to the UM7 yaw (e.g. magnetic declination)
        self.zero_initial_yaw = False       # True: odom frame starts at yaw 0 instead of the absolute UM7 yaw
        self.gyro_bias = 0.0                # rad/s, initial gyro z bias
        self.gyro_scale = 1.0               # true rate = gyro_scale * (gyro z - bias); UM7 reads ~4 % low (1.04)
        self.zupt = True                    # re-estimate the gyro bias at standstill
        self.zupt_wheel_speed = 0.02        # rad/s: both sides below -> standstill
        self.zupt_min_time = 1.0            # s of continuous standstill before the bias is updated
        self.zupt_gain = 0.2                # weight of a new standstill mean in the bias (per update)
        self.gyro_yaw_drift = 0.003         # rad/s: yaw std growth used for the "gyro" yaw covariance
        self.um7_yaw_std = 0.12             # rad: yaw std reported for "um7"/"fused" (UM7 vs LiDAR: 6.5-7.6 deg)
        self.speed_std = (0.02, 0.03)       # m/s: v std = a + b * |v|
        self.wz_std = 0.02                  # rad/s
        self.xy_std_per_m = 0.03            # m of position std per metre travelled (+ 0.01 m)
        for k, v in kw.items():
            if not hasattr(self, k):
                raise ValueError("unknown parameter %s" % k)
            setattr(self, k, v)
        if self.yaw_source not in ("fused", "um7", "gyro"):
            raise ValueError("yaw_source must be 'fused', 'um7' or 'gyro'")


class State(object):
    """One output sample (what the node turns into a nav_msgs/Odometry)."""
    __slots__ = ("t", "x", "y", "yaw", "v", "wz", "distance", "yaw_var", "xy_var", "v_var", "wz_var",
                 "imu_stale", "status")

    def __init__(self, **kw):
        for k in self.__slots__:
            setattr(self, k, kw.get(k))


class WheelOdomFix(object):
    def __init__(self, cfg=None):
        self.cfg = cfg or Config()
        self.reset()

    def reset(self):
        self.x = self.y = 0.0
        self.yaw = None            # current heading estimate (odom frame)
        self.distance = 0.0
        self.t_joint = None        # time of the last integrated wheel sample
        self.v_last = 0.0
        self.vlr_last = (0.0, 0.0)
        self.imu_hist = deque(maxlen=64)  # (t, yaw_unwrapped, wz_corrected)
        self.t_imu = None
        self.yaw_unwrapped = None
        self.yaw0 = None           # UM7 yaw that maps to odom yaw 0 when zero_initial_yaw
        self.bias = self.cfg.gyro_bias
        self.still_since = None
        self.still_sum = 0.0
        self.still_n = 0
        self.t_start = None
        self.n_rejected = 0
        self.n_gaps = 0
        self.n_bias_updates = 0
        self.n_gated = 0
        self.n_resets = 0
        self.t_gated = None
        self.imu_stale = True

    # ---------------------------------------------------------------- IMU
    def on_imu(self, t, wz, q=None):
        """UM7 sample: t (s, header stamp), gyro z (rad/s, robot frame), orientation quaternion (x, y, z, w) or None."""
        cfg = self.cfg
        if self.t_imu is not None and t <= self.t_imu:
            return  # out of order / duplicate
        self._zupt_gyro(t, wz)
        wzc = cfg.gyro_scale * (wz - self.bias)
        meas = None
        if q is not None and all(map(math.isfinite, q)) and sum(c * c for c in q) > 0.5:
            meas = yaw_from_quaternion(*q) + cfg.yaw_offset
            if self.yaw0 is None:
                self.yaw0 = meas if cfg.zero_initial_yaw else 0.0
            meas -= self.yaw0
        if cfg.yaw_source == "um7":
            if meas is None:
                return
            if self.yaw_unwrapped is None:
                self.yaw_unwrapped = meas
            else:
                self.yaw_unwrapped += wrap(meas - self.yaw_unwrapped)
        else:
            if self.yaw_unwrapped is None:
                if cfg.yaw_source == "fused" and meas is None:
                    return  # the fused filter starts on the first absolute yaw
                self.yaw_unwrapped = meas if meas is not None else 0.0
            elif t - self.t_imu <= cfg.max_dt:
                dt = t - self.t_imu
                prev_wz = self.imu_hist[-1][2] if self.imu_hist else wzc
                self.yaw_unwrapped += 0.5 * (prev_wz + wzc) * dt
                if cfg.yaw_source == "fused" and meas is not None:
                    e = wrap(meas - self.yaw_unwrapped)
                    if abs(e) < cfg.fused_gate:
                        kp = 1.0 / cfg.fused_tau
                        ki = kp * kp / 4.0  # critically damped PI
                        self.yaw_unwrapped += kp * e * dt
                        self.bias -= ki * e * dt / cfg.gyro_scale
                        self.t_gated = None
                    else:
                        self.n_gated += 1
                        if self.t_gated is None:
                            self.t_gated = t
                        elif t - self.t_gated > cfg.fused_reset_after:
                            self.yaw_unwrapped += e
                            self.t_gated = None
                            self.n_resets += 1
            else:
                # gap in the IMU stream: carry the wheel-propagated heading over it
                if self.yaw is not None:
                    self.yaw_unwrapped = self.yaw
        self.t_imu = t
        self.imu_hist.append((t, self.yaw_unwrapped, wzc))

    def _zupt_gyro(self, t, wz):
        """Accumulate gyro z while both wheel sides are still; fold the mean into the bias after zupt_min_time."""
        cfg = self.cfg
        vl, vr = self.vlr_last
        still = (self.t_joint is not None and t - self.t_joint < cfg.joint_timeout
                 and abs(vl) < cfg.zupt_wheel_speed and abs(vr) < cfg.zupt_wheel_speed)
        if not (cfg.zupt and still):
            self.still_since, self.still_sum, self.still_n = None, 0.0, 0
            return
        if self.still_since is None:
            self.still_since, self.still_sum, self.still_n = t, 0.0, 0
            return  # skip the first sample (deceleration tail)
        self.still_sum += wz
        self.still_n += 1
        if t - self.still_since >= cfg.zupt_min_time and self.still_n >= 5:
            mean = self.still_sum / self.still_n
            self.bias += cfg.zupt_gain * (mean - self.bias)
            self.n_bias_updates += 1
            self.still_since, self.still_sum, self.still_n = t, 0.0, 0

    def _imu_yaw_at(self, t):
        """Heading at time t from the IMU history: interpolated, or extrapolated with the last rate (<= timeout)."""
        h = self.imu_hist
        if not h or t - h[-1][0] > self.cfg.imu_timeout:
            return None
        if t >= h[-1][0]:
            return h[-1][1] + h[-1][2] * (t - h[-1][0])
        for i in range(len(h) - 1, 0, -1):
            t0, y0, _ = h[i - 1]
            t1, y1, _ = h[i]
            if t0 <= t <= t1:
                return y0 + (y1 - y0) * (t - t0) / (t1 - t0)
        return h[0][1]

    def _wz_at(self, t):
        h = self.imu_hist
        if not h or t - h[-1][0] > self.cfg.imu_timeout:
            return None
        return h[-1][2]

    # ---------------------------------------------------------------- wheels
    def on_joints(self, t, names, velocities):
        """/joint_states sample. Returns a State, or None if nothing can be output yet / the sample is rejected."""
        cfg = self.cfg
        idx = dict((n, i) for i, n in enumerate(names))
        try:
            wl = [velocities[idx[n]] for n in cfg.left_joints]
            wr = [velocities[idx[n]] for n in cfg.right_joints]
        except (KeyError, IndexError):
            self.n_rejected += 1
            return None
        if not all(math.isfinite(w) and abs(w) <= cfg.max_wheel_speed for w in wl + wr):
            self.n_rejected += 1
            return None
        k = cfg.speed_scale * cfg.wheel_radius
        vl, vr = k * sum(wl) / len(wl), k * sum(wr) / len(wr)
        wl_mean, wr_mean = sum(wl) / len(wl), sum(wr) / len(wr)
        v = 0.5 * (vl + vr)
        if self.t_joint is not None and t <= self.t_joint:
            self.n_rejected += 1
            return None
        if self.t_start is None:
            self.t_start = t
        first = self.t_joint is None
        gap = (not first) and (t - self.t_joint > cfg.max_dt)
        if gap:
            self.n_gaps += 1
        dt = 0.0 if (first or gap) else t - self.t_joint

        yaw_imu = self._imu_yaw_at(t)
        self.imu_stale = yaw_imu is None
        if self.yaw is None:
            if yaw_imu is None:
                # wait for a heading unless the IMU is absent for good: start at 0 after imu_timeout
                if self.t_imu is None and t - self.t_start < cfg.imu_timeout:
                    self.vlr_last = (wl_mean, wr_mean)
                    self.t_joint = t
                    return None
                yaw_imu = 0.0
            self.yaw = yaw_imu
            yaw_prev = self.yaw
        else:
            yaw_prev = self.yaw
            if yaw_imu is None:  # IMU stale: skid-steer heading from the wheel speed difference
                self.yaw = yaw_prev + (vr - vl) / cfg.track_width_eff * dt
            else:
                self.yaw = yaw_imu
        if dt > 0.0:
            # trapezoid in speed, mid-interval heading
            vm = 0.5 * (v + self.v_last)
            ym = 0.5 * (yaw_prev + self.yaw)
            self.x += vm * dt * math.cos(ym)
            self.y += vm * dt * math.sin(ym)
            self.distance += abs(vm) * dt
        self.v_last = v
        self.vlr_last = (wl_mean, wr_mean)
        self.t_joint = t
        wz = self._wz_at(t)
        if wz is None:
            wz = (vr - vl) / cfg.track_width_eff
        return self._state(t, v, wz)

    def _state(self, t, v, wz):
        cfg = self.cfg
        if self.imu_stale:
            yaw_std = math.pi  # unknown drift of the wheel-difference heading
            status = "imu_stale"
        elif cfg.yaw_source in ("um7", "fused"):
            yaw_std = cfg.um7_yaw_std
            status = "ok"
        else:
            yaw_std = 0.01 + cfg.gyro_yaw_drift * (t - self.t_start)
            status = "ok"
        v_std = cfg.speed_std[0] + cfg.speed_std[1] * abs(v)
        xy_std = 0.01 + cfg.xy_std_per_m * self.distance
        return State(t=t, x=self.x, y=self.y, yaw=wrap(self.yaw), v=v, wz=wz, distance=self.distance,
                     yaw_var=min(yaw_std, math.pi) ** 2, xy_var=xy_std ** 2, v_var=v_std ** 2,
                     wz_var=cfg.wz_std ** 2 if not self.imu_stale else (5 * cfg.wz_std) ** 2,
                     imu_stale=self.imu_stale, status=status)


def encoder_windows(samples, window_s=10.0, moving=2.0):
    """Left-encoder fault check (tools/encoder_check.py): per time window and wheel side, the advance of the joint
    POSITION against the integral of the joint VELOCITY. husky_base drops left position increments at ~1 m/s while the
    velocity stays right, so a healthy side has ratio ~1 and no frozen samples.
    samples: time-ordered (t, pos_left, pos_right, vel_left, vel_right) in s, rad, rad/s.
    Returns one dict per window: t0, t1, n, vel (mean |velocity| per side, rad/s), dpos, ivel (rad per side), ratio
    (dpos / ivel per side, None while |ivel| < 1 rad) and frozen (samples whose position did not change while
    |velocity| > moving rad/s, per side)."""
    out, cur, prev = [], None, None
    for s in samples:
        t = float(s[0])
        if prev is not None and t > prev[0]:
            dt = t - prev[0]
            if cur is None or t > cur["t0"] + window_s:
                if cur is not None:
                    out.append(cur)
                cur = {"t0": prev[0], "t1": t, "n": 0, "vel": [0.0, 0.0], "dpos": [0.0, 0.0], "ivel": [0.0, 0.0],
                       "frozen": [0, 0]}
            cur["t1"] = t
            cur["n"] += 1
            for k in (0, 1):
                dp = s[1 + k] - prev[1 + k]
                cur["dpos"][k] += dp
                cur["ivel"][k] += 0.5 * (s[3 + k] + prev[3 + k]) * dt
                cur["vel"][k] += abs(s[3 + k])
                if dp == 0.0 and abs(s[3 + k]) > moving:
                    cur["frozen"][k] += 1
        prev = (t, s[1], s[2], s[3], s[4])
    if cur is not None:
        out.append(cur)
    for w in out:
        w["vel"] = [v / max(w["n"], 1) for v in w["vel"]]
        w["ratio"] = [w["dpos"][k] / w["ivel"][k] if abs(w["ivel"][k]) >= 1.0 else None for k in (0, 1)]
    return out
