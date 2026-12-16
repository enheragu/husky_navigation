"""Wheel odometry that survives a faulty wheel encoder (pure Python, no ROS; Python 3.8+).

Why: both encoders lose counts above ~0.7 m/s once their motor is warm (left from ~31 C, right from ~48 C), so
/husky_velocity_controller/odom shows ~half speed and a fake yaw rate. The /joint_states POSITIONS are the encoders; the
VELOCITIES are not a measurement but the command, echoed by the robot's controller board. This estimator uses
  forward speed  v  the encoders up to trust_speed, where they never failed, and the command above it, where the motors
                    follow it within 1 % (class WheelSpeed)
  heading        yaw = integrated UM7 gyro z minus its bias (class Heading). The bias comes from the standstills
                       and from the slow drift against the UM7 yaw, which is never used as a direction: its
                       magnetometer turns tens of degrees near buildings                       yaw_source "fused"
                     or the same without the UM7 yaw                                          yaw_source "gyro"
                     or the UM7 yaw as is (/imu/data orientation)                             yaw_source "um7"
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
        self.yaw_source = "fused"           # "fused" (gyro, bias also from the UM7 yaw) | "gyro" | "um7" (its yaw as is)
        self.bias_walk = 3e-5               # rad/s per sqrt(s): how fast the gyro bias changes (it warms up)
        self.gyro_noise = 0.004             # rad/s: one gyro sample at standstill
        self.um7_yaw_noise = 0.035          # rad: one UM7 yaw (one per second is used)
        self.um7_yaw_walk = 0.0068          # rad per sqrt(s): how the magnetic field around turns it (3 deg in a minute)
        self.left_joints = ("front_left_wheel", "rear_left_wheel")
        self.right_joints = ("front_right_wheel", "rear_right_wheel")
        self.track_width_eff = 1.0          # m, skid-steer EFFECTIVE track: wz = (vr - vl) / track; IMU-stale fallback
        self.trust_speed = 0.6              # m/s commanded: faster, the command is used instead of the encoders
        self.low_check_m = 5.0              # m: ... and every this far each encoder is compared with it (status only)
        self.low_ratio = 0.97               # encoder / command below this: "left_encoder_low", "right_encoder_low"
        self.check_window = 2.0             # s over which the two encoders are compared (up to trust_speed)
        self.check_tol = (0.06, 0.05, 0.35) # m: a + b * distance; + c * |turn in rad| against the IMU (skid-steer)
        self.trust_after_m = 20.0           # m the encoders must agree again before a rejected one is used
        self.speed_window = 0.5             # s: the commanded speed is corrected with the encoders' over this time
        self.max_wheel_speed = 25.0         # rad/s (|v| ~ 4 m/s): larger readings are rejected as glitches
        self.max_dt = 0.5                   # s: never integrate across a larger gap between wheel samples
        self.imu_timeout = 0.5              # s: older IMU data -> heading from the wheel speed difference
        self.joint_timeout = 0.5            # s: (node) stop publishing when the wheels are older than this
        self.yaw_offset = 0.0               # rad added to the UM7 yaw ("um7")
        self.zero_initial_yaw = False       # True: start at yaw 0 also with "um7" (the others always do)
        self.gyro_bias = 0.0                # rad/s, initial gyro z bias
        self.gyro_scale = 1.0               # true rate = gyro_scale * (gyro z - bias)
        self.zupt = True                    # estimate the gyro bias at standstill
        self.zupt_wheel_speed = 0.02        # rad/s: both sides below -> standstill
        self.zupt_min_time = 0.3            # s of continuous standstill before it is used
        self.zupt_max_rate = 0.02           # rad/s: more than this off the bias is a turn (being pushed, still coasting)
        self.um7_yaw_std = 0.12             # rad: yaw std reported for "um7" (UM7 vs LiDAR: 6.5-8.6 deg)
        self.speed_std = (0.02, 0.03)       # m/s: v std = a + b * |v|
        self.wz_std = 0.02                  # rad/s
        self.xy_std_per_m = 0.03            # m of position std per metre travelled (+ 0.01 m)
        for k, v in kw.items():
            if not hasattr(self, k):
                raise ValueError("unknown parameter %s" % k)
            setattr(self, k, v)
        if self.yaw_source not in ("fused", "um7", "gyro"):
            raise ValueError("yaw_source must be 'fused', 'um7' or 'gyro'")


class Heading(object):
    """Kalman filter of the heading: [yaw, gyro bias, UM7 yaw - yaw]. The last one wanders, because the magnetic field
    does: the UM7 yaw says nothing about the direction, only that over minutes the gyro should not turn away from it."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.x = [0.0, cfg.gyro_bias, 0.0]
        self.P = [[0.0] * 3 for _ in range(3)]
        self.P[1][1] = 0.002 ** 2
        self.started = False                # the first UM7 yaw sets the third state

    def predict(self, dtheta, dt):
        """dtheta: turn of the gyro in rad, bias included."""
        c, P = self.cfg, self.P
        k = c.gyro_scale * dt
        self.x[0] += c.gyro_scale * dtheta - k * self.x[1]
        for j in range(3):                                  # F P F', F = I with F[0][1] = -k
            P[0][j] -= k * P[1][j]
        for i in range(3):
            P[i][0] -= k * P[i][1]
        P[0][0] += 1e-6 * dt
        P[1][1] += c.bias_walk ** 2 * dt
        P[2][2] += c.um7_yaw_walk ** 2 * dt

    def _update(self, h, e, r):
        P = self.P
        Ph = [sum(P[i][j] * h[j] for j in range(3)) for i in range(3)]
        S = sum(h[i] * Ph[i] for i in range(3)) + r
        self.x = [self.x[i] + Ph[i] * e / S for i in range(3)]
        self.P = [[P[i][j] - Ph[i] * Ph[j] / S for j in range(3)] for i in range(3)]

    def still(self, wz):
        """Gyro sample with the robot at rest: all of it is bias."""
        self._update((0.0, 1.0, 0.0), wz - self.x[1], self.cfg.gyro_noise ** 2)

    def um7_yaw(self, yaw):
        r = self.cfg.um7_yaw_noise ** 2
        if not self.started:
            self.started = True
            self.x[2], self.P[2][2] = wrap(yaw - self.x[0]), 0.01
            return
        e = wrap(yaw - self.x[0] - self.x[2])
        if e * e > 9.0 * (self.P[0][0] + 2.0 * self.P[0][2] + self.P[2][2] + r):
            self.P[2][2] += 0.3 * e * e                     # the field jumped: the third state takes it
        self._update((1.0, 0.0, 1.0), e, r)


class State(object):
    """One output sample (what the node turns into a nav_msgs/Odometry)."""
    __slots__ = ("t", "x", "y", "yaw", "v", "wz", "distance", "yaw_var", "xy_var", "v_var", "wz_var",
                 "imu_stale", "source", "status")

    def __init__(self, **kw):
        for k in self.__slots__:
            setattr(self, k, kw.get(k))


class WheelSpeed(object):
    """Advance of the robot's centre per sample, and a smooth speed.

    Commanded speed above trust_speed (source "command"): the command. An encoder that counts less there is losing
    counts, not measuring a slower wheel; `low` says which ones do (left, right).
    Up to trust_speed: the credible encoders. Over check_window the difference between both sides must be the commanded one, or the one the IMU's turn needs (a
    wheel that is really blocked makes the robot turn). If it is neither, one encoder is wrong: the side that follows
    its own command is used alone (source "left" / "right"), with the commanded difference, until both have agreed for
    trust_after_m. If neither side follows its command, or a sample has no usable positions, the command is used
    (source "none"). Both encoders still while the command is not: the robot is stopped."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.reset()

    def reset(self):
        self.prev = None            # (t, positions, commands, turn) of the last sample, (left, right) in m and m/s
        self.hist = deque()         # (t, left, right, left command, right command, turn, |turn|, used): sums, m and rad
        self.sums = [0.0] * 7
        self.source = "both"
        self.agreed_m = 0.0
        self.low = (False, False)
        self.moved = 0.0            # m: the encoder that advanced most in the last sample
        self.fast = [0.0] * 4       # (left, right, left command, right command) in m since the last check of `low`

    def update(self, t, pos, cmd, yaw, dt):
        """pos: (left, right) wheel advance in m, None if unknown; cmd: their commanded speed in m/s; yaw: heading in
        rad, unwrapped; dt: s since the last sample, 0 after a gap. Returns (advance in m, speed in m/s)."""
        cfg = self.cfg
        prev, self.prev = self.prev, (t, pos, cmd, yaw)
        if prev is None or dt <= 0.0:
            self._restart(t)
            return 0.0, 0.5 * (cmd[0] + cmd[1])
        c = [0.5 * (cmd[k] + prev[2][k]) * dt for k in (0, 1)]
        dyaw = yaw - prev[3]
        if abs(dyaw) > 0.3 + 3.0 * dt:                      # the heading source changed: not a turn
            dyaw = 0.0
        d = None
        if pos is not None and prev[1] is not None:
            d = [pos[k] - prev[1][k] for k in (0, 1)]
            if max(map(abs, d)) > cfg.max_wheel_speed * cfg.wheel_radius * max(dt, 0.1):
                d = None                                    # husky_base restarted: its positions start at zero again
        known = d is not None
        self.moved = max(map(abs, d)) if known else 0.0
        if known and max(map(abs, cmd + prev[2])) > cfg.trust_speed * cfg.speed_scale:
            self._check_low(d, c)
            self.source, self.agreed_m = "command", 0.0
            self._restart(t)                                # the slow check starts again without these samples
            return 0.5 * (c[0] + c[1]), 0.5 * (cmd[0] + cmd[1])
        if self.source == "command":                        # slow again: the encoders count well at once
            self.source = "both"
        if not known:
            self._restart(t - dt)
            self.source, self.agreed_m = "none", 0.0
            d = c
        self.sums[:6] = [a + b for a, b in zip(self.sums, d + c + [dyaw, abs(dyaw)])]
        if known:
            self._choose(t, 0.5 * abs(c[0] + c[1]))
        half = 0.5 * (c[1] - c[0])
        used = {"both": 0.5 * (d[0] + d[1]), "left": d[0] + half, "right": d[1] - half,
                "none": 0.5 * (c[0] + c[1])}[self.source]
        self.sums[6] += used
        self.hist.append((t,) + tuple(self.sums))
        return used, self._speed(t, 0.5 * (cmd[0] + cmd[1]))

    def _check_low(self, d, c):
        self.fast = [a + b for a, b in zip(self.fast, d + c)]
        if max(map(abs, self.fast[2:])) >= self.cfg.low_check_m:
            self.low = tuple(abs(self.fast[k]) < self.cfg.low_ratio * abs(self.fast[k + 2]) for k in (0, 1))
            self.fast = [0.0] * 4

    def _restart(self, t):
        self.hist.clear()
        self.hist.append((t,) + tuple(self.sums))

    def _choose(self, t, step):
        cfg, h = self.cfg, self.hist
        while len(h) > 1 and h[1][0] <= t - cfg.check_window:
            h.popleft()
        left, right, cl, cr, turn, turned = (self.sums[k] - h[0][k + 1] for k in range(6))
        a, b, c = cfg.check_tol
        tol = a + b * max(abs(left), abs(right), abs(cl), abs(cr))
        diff = right - left
        if abs(diff - (cr - cl)) <= tol or abs(diff - cfg.track_width_eff * turn) <= tol + c * turned:
            self.agreed_m += step
            if self.source == "none" or self.agreed_m >= cfg.trust_after_m:
                self.source = "both"
            return
        self.agreed_m = 0.0
        err = {"left": abs(left - cl), "right": abs(right - cr)}
        best = min(err, key=err.get)
        if err[best] > 4 * a + 0.5 * max(abs(cl), abs(cr)):
            self.source = "none"                            # no way to tell which one is right
        elif self.source not in err or 2 * err[best] < err[self.source]:
            self.source = best

    def _speed(self, t, command):
        """Commanded speed plus the mean difference with the measured one over speed_window: the command has no noise,
        the encoders have the last word."""
        h = self.hist
        i = len(h) - 1
        while i > 0 and h[i][0] > t - self.cfg.speed_window + 1e-6:
            i -= 1
        span = t - h[i][0]
        if span <= 0.0:
            return command
        return command + ((h[-1][7] - h[i][7]) - 0.5 * (h[-1][3] + h[-1][4] - h[i][3] - h[i][4])) / span


class WheelOdomFix(object):
    def __init__(self, cfg=None):
        self.cfg = cfg or Config()
        self.wheels = WheelSpeed(self.cfg)
        self.reset()

    def reset(self):
        self.wheels.reset()
        self.x = self.y = 0.0
        self.yaw = None            # current heading estimate (odom frame)
        self.distance = 0.0
        self.t_joint = None        # time of the last integrated wheel sample
        self.v_last = 0.0
        self.vlr_last = (0.0, 0.0)
        self.imu_hist = deque(maxlen=64)  # (t, yaw_unwrapped, wz_corrected)
        self.t_imu = None
        self.yaw_unwrapped = None
        self.wz_raw = 0.0
        self.yaw0 = None           # UM7 yaw that maps to odom yaw 0 when zero_initial_yaw
        self.heading = Heading(self.cfg)
        self.t_um7 = None          # time of the last UM7 yaw given to the filter
        self.still_since = None
        self.t_start = None
        self.n_rejected = 0
        self.n_gaps = 0
        self.n_bias_updates = 0
        self.imu_stale = True
        self.motors_off = False    # emergency stop: the command moves nothing, only the encoders count

    # ---------------------------------------------------------------- IMU
    def on_imu(self, t, wz, q=None):
        """UM7 sample: t (s, header stamp), gyro z (rad/s, robot frame), orientation quaternion (x, y, z, w) or None."""
        cfg, f = self.cfg, self.heading
        if self.t_imu is not None and t <= self.t_imu:
            return  # out of order / duplicate
        if self.t_imu is not None:
            dt = t - self.t_imu
            if dt <= cfg.max_dt:
                f.predict(0.5 * (self.wz_raw + wz) * dt, dt)
            elif self.yaw is not None and cfg.yaw_source != "um7":
                f.x[0] = self.yaw          # gap in the IMU stream: carry the wheel-propagated heading over it
                f.P[0][0] += 0.01
        self.wz_raw = wz
        self._standstill(t, wz)
        meas = None
        if q is not None and all(map(math.isfinite, q)) and sum(c * c for c in q) > 0.5:
            meas = yaw_from_quaternion(*q) + cfg.yaw_offset
            if cfg.yaw_source != "gyro" and (self.t_um7 is None or t - self.t_um7 >= 1.0):
                self.t_um7 = t
                f.um7_yaw(meas)
        if cfg.yaw_source == "um7":
            if meas is None:
                return
            if self.yaw0 is None:
                self.yaw0 = meas if cfg.zero_initial_yaw else 0.0
            meas -= self.yaw0
            self.yaw_unwrapped = meas if self.yaw_unwrapped is None else \
                self.yaw_unwrapped + wrap(meas - self.yaw_unwrapped)
        else:
            self.yaw_unwrapped = f.x[0]
        self.t_imu = t
        self.imu_hist.append((t, self.yaw_unwrapped, cfg.gyro_scale * (wz - f.x[1])))

    def _standstill(self, t, wz):
        """After zupt_min_time with both wheel sides still, what the gyro reads is its bias."""
        cfg = self.cfg
        vl, vr = self.vlr_last
        if not (cfg.zupt and self.t_joint is not None and t - self.t_joint < cfg.joint_timeout
                and abs(vl) < cfg.zupt_wheel_speed and abs(vr) < cfg.zupt_wheel_speed):
            self.still_since = None
            return
        if self.still_since is None:
            self.still_since = t
        elif t - self.still_since >= cfg.zupt_min_time and abs(wz - self.heading.x[1]) < cfg.zupt_max_rate:
            self.heading.still(wz)
            self.n_bias_updates += 1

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
    def on_joints(self, t, names, velocities, positions=None):
        """/joint_states sample (positions: the encoders; velocities: the command). Returns a State, or None if nothing
        can be output yet / the sample is rejected."""
        cfg = self.cfg
        idx = dict((n, i) for i, n in enumerate(names))
        try:
            wl = [velocities[idx[n]] for n in cfg.left_joints]
            wr = [velocities[idx[n]] for n in cfg.right_joints]
            measured = positions is not None and len(positions) == len(names)
            pl = [positions[idx[n]] for n in cfg.left_joints] if measured else None
            pr = [positions[idx[n]] for n in cfg.right_joints] if measured else None
        except (KeyError, IndexError):
            self.n_rejected += 1
            return None
        if not all(math.isfinite(w) and abs(w) <= cfg.max_wheel_speed for w in wl + wr):
            self.n_rejected += 1
            return None
        if self.motors_off:
            wl, wr = [0.0] * len(wl), [0.0] * len(wr)
        k = cfg.speed_scale * cfg.wheel_radius
        vl, vr = k * sum(wl) / len(wl), k * sum(wr) / len(wr)
        wl_mean, wr_mean = sum(wl) / len(wl), sum(wr) / len(wr)
        pos = (k * sum(pl) / len(pl), k * sum(pr) / len(pr)) if pl and all(map(math.isfinite, pl + pr)) else None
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
        advance, v = self.wheels.update(t, pos, (vl, vr), self.yaw, dt)
        if dt > 0.0:
            ym = 0.5 * (yaw_prev + self.yaw)                    # mid-interval heading
            self.x += advance * math.cos(ym)
            self.y += advance * math.sin(ym)
            self.distance += abs(advance)
            if self.wheels.moved > 1e-4:                        # a wheel still turns: no standstill for the gyro
                wl_mean = wr_mean = max(abs(wl_mean), abs(wr_mean), self.wheels.moved / dt / cfg.wheel_radius)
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
        else:
            yaw_std = cfg.um7_yaw_std if cfg.yaw_source == "um7" else 0.01 + math.sqrt(self.heading.P[0][0])
            status = "ok"
        source, low = self.wheels.source, self.wheels.low
        s = {"both": None, "none": "no_encoder", "left": "left_encoder_only", "right": "right_encoder_only",
             "command": {(True, False): "left_encoder_low", (False, True): "right_encoder_low",
                         (True, True): "encoders_low"}.get(low)}[source]
        if s:
            status = s if status == "ok" else status + "+" + s
        v_std = cfg.speed_std[0] + cfg.speed_std[1] * abs(v)
        if source == "none":
            v_std += 0.1 + 0.3 * abs(v)                         # not measured
        xy_std = 0.01 + cfg.xy_std_per_m * self.distance
        return State(t=t, x=self.x, y=self.y, yaw=wrap(self.yaw), v=v, wz=wz, distance=self.distance,
                     yaw_var=min(yaw_std, math.pi) ** 2, xy_var=xy_std ** 2, v_var=v_std ** 2,
                     wz_var=cfg.wz_std ** 2 if not self.imu_stale else (5 * cfg.wz_std) ** 2,
                     imu_stale=self.imu_stale, source=source, status=status)


def encoder_windows(samples, window_s=10.0, moving=2.0):
    """Left-encoder fault check (tools/encoder_check.py): per time window and wheel side, the advance of the joint
    POSITION (encoder) against the integral of the joint VELOCITY (command). A healthy side has ratio ~1 and no frozen
    samples.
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
