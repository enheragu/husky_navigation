"""Unit tests of the pure-Python core (no ROS): python -m pytest test/  or  python -m unittest discover test"""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
from wheel_odom_fix.core import Config, WheelOdomFix, encoder_windows, wrap, yaw_from_quaternion  # noqa: E402

NAMES = ("front_left_wheel", "front_right_wheel", "rear_left_wheel", "rear_right_wheel")
R = 0.1651


def q_yaw(y):
    return (0.0, 0.0, math.sin(y / 2), math.cos(y / 2))


def drive(core, t0, t1, v, wz, yaw0=0.0, imu=True, track=None, gyro_bias=0.0, joint_hz=10.0, imu_hz=20.0,
          um7_yaw=None):
    """Simulate a unicycle: wheel speeds for (v, wz) with an effective track, UM7 yaw + gyro at imu_hz."""
    track = track or core.cfg.track_width_eff
    ev = []
    n = int(round((t1 - t0) * joint_hz))
    for i in range(1, n + 1):
        ev.append((t0 + i / joint_hz, 1))
    if imu:
        for i in range(0, int(round((t1 - t0) * imu_hz)) + 1):
            ev.append((t0 + i / imu_hz, 0))
    ev.sort()
    out = None
    for t, k in ev:
        yaw = yaw0 + wz * (t - t0)
        if k == 0:
            meas = yaw if um7_yaw is None else um7_yaw(t)
            core.on_imu(t, wz + gyro_bias, q_yaw(meas))
        else:
            vl, vr = v - wz * track / 2, v + wz * track / 2
            wl, wr = vl / (R * core.cfg.speed_scale), vr / (R * core.cfg.speed_scale)
            st = core.on_joints(t, NAMES, [wl, wr, wl, wr])
            out = st if st is not None else out
    return out


class TestHelpers(unittest.TestCase):
    def test_yaw_and_wrap(self):
        for y in (-3.0, -1.0, 0.0, 0.5, 3.1):
            self.assertAlmostEqual(yaw_from_quaternion(*q_yaw(y)), y, places=12)
        self.assertAlmostEqual(wrap(3 * math.pi), math.pi, places=12)
        self.assertAlmostEqual(wrap(-0.5), -0.5)

    def test_bad_config(self):
        with self.assertRaises(ValueError):
            Config(yaw_source="magic")
        with self.assertRaises(ValueError):
            Config(no_such_param=1)


class TestStraightAndArc(unittest.TestCase):
    def test_straight_line_with_scale(self):
        core = WheelOdomFix(Config(speed_scale=0.944))
        st = drive(core, 0.0, 10.0, 1.0, 0.0, yaw0=0.3)
        self.assertEqual(st.status, "ok")
        # first wheel sample at t=0.1 only initializes: 9.9 s of motion
        self.assertAlmostEqual(st.x, 9.9 * math.cos(0.3), places=6)
        self.assertAlmostEqual(st.y, 9.9 * math.sin(0.3), places=6)
        self.assertAlmostEqual(st.v, 1.0, places=9)
        self.assertAlmostEqual(st.yaw, 0.3, places=9)

    def test_joint_order_and_missing_joint(self):
        core = WheelOdomFix()
        core.on_imu(0.0, 0.0, q_yaw(0.0))
        perm = ("rear_right_wheel", "front_left_wheel", "rear_left_wheel", "front_right_wheel")
        core.on_joints(0.05, perm, [2.0, 1.0, 1.0, 2.0])
        st = core.on_joints(0.10, perm, [2.0, 1.0, 1.0, 2.0])
        self.assertAlmostEqual(st.v, R * 1.5)
        self.assertIsNone(core.on_joints(0.15, perm[:3], [1.0, 1.0, 1.0]))
        self.assertEqual(core.n_rejected, 1)

    def test_arc_follows_um7_heading(self):
        core = WheelOdomFix()
        v, wz, T = 1.0, 0.2, 10.0
        st = drive(core, 0.0, T, v, wz)
        # exact circle from t=0.1 (initialization sample) to T
        rad = v / wz
        y0, y1 = wz * 0.1, wz * T
        ex, ey = rad * (math.sin(y1) - math.sin(y0)), rad * (math.cos(y0) - math.cos(y1))
        self.assertLess(math.hypot(st.x - ex, st.y - ey), 0.005)
        self.assertAlmostEqual(st.wz, wz, places=9)

    def test_um7_wrap_across_pi(self):
        core = WheelOdomFix()
        st = drive(core, 0.0, 4.0, 1.0, 0.5, yaw0=math.pi - 1.0)  # crosses +pi -> -pi
        rad = 1.0 / 0.5
        y0, y1 = math.pi - 1.0 + 0.05, math.pi - 1.0 + 2.0
        ex, ey = rad * (math.sin(y1) - math.sin(y0)), rad * (math.cos(y0) - math.cos(y1))
        self.assertLess(math.hypot(st.x - ex, st.y - ey), 0.005)
        self.assertAlmostEqual(st.yaw, wrap(y1), places=6)

    def test_zero_initial_yaw(self):
        core = WheelOdomFix(Config(zero_initial_yaw=True))
        st = drive(core, 0.0, 2.0, 1.0, 0.0, yaw0=1.2)
        self.assertAlmostEqual(st.yaw, 0.0, places=9)
        self.assertAlmostEqual(st.y, 0.0, places=9)


class TestStaleInputs(unittest.TestCase):
    def test_imu_stale_falls_back_to_wheel_difference(self):
        core = WheelOdomFix(Config(track_width_eff=1.2, imu_timeout=0.5))
        st = drive(core, 0.0, 5.0, 1.0, 0.0)
        self.assertEqual(st.status, "ok")
        yaw_before = st.yaw
        st = drive(core, 5.0, 7.0, 0.0, 0.3, imu=False)  # turn in place, IMU silent
        self.assertEqual(st.status, "imu_stale")
        self.assertTrue(st.imu_stale)
        self.assertGreater(st.yaw_var, 1.0)
        # heading propagated with (vr - vl) / track: 0.3 rad/s for ~1.5 s after the timeout
        self.assertGreater(st.yaw - yaw_before, 0.3 * 1.4)
        st = drive(core, 7.0, 8.0, 0.0, 0.0, yaw0=0.0)  # IMU back (absolute yaw 0)
        self.assertEqual(st.status, "ok")
        self.assertAlmostEqual(st.yaw, 0.0, places=6)

    def test_no_imu_at_all_starts_at_zero(self):
        core = WheelOdomFix(Config(imu_timeout=0.3))
        st = drive(core, 0.0, 3.0, 1.0, 0.0, imu=False)
        self.assertIsNotNone(st)
        self.assertEqual(st.status, "imu_stale")
        self.assertAlmostEqual(st.yaw, 0.0)

    def test_gap_is_not_integrated(self):
        core = WheelOdomFix(Config(max_dt=0.5))
        st = drive(core, 0.0, 2.0, 1.0, 0.0)
        x_before = st.x
        core.on_imu(5.0, 0.0, q_yaw(0.0))
        st = core.on_joints(5.0, NAMES, [1 / R] * 4)  # 3 s gap at 1 m/s
        self.assertAlmostEqual(st.x, x_before)
        self.assertEqual(core.n_gaps, 1)

    def test_rejects_out_of_order_and_glitches(self):
        core = WheelOdomFix(Config(max_wheel_speed=25.0))
        drive(core, 0.0, 1.0, 1.0, 0.0)
        self.assertIsNone(core.on_joints(0.5, NAMES, [1.0] * 4))
        self.assertIsNone(core.on_joints(1.2, NAMES, [100.0, 1.0, 1.0, 1.0]))
        self.assertIsNone(core.on_joints(1.3, NAMES, [float("nan"), 1.0, 1.0, 1.0]))
        self.assertEqual(core.n_rejected, 3)


class TestGyroSources(unittest.TestCase):
    def test_standstill_bias_estimate(self):
        bias = 0.003
        core = WheelOdomFix(Config(yaw_source="gyro", zupt=True, zupt_gain=0.5))
        drive(core, 0.0, 20.0, 0.0, 0.0, gyro_bias=bias)  # standing still
        self.assertAlmostEqual(core.bias, bias, places=4)
        y0 = core.yaw
        st = drive(core, 20.0, 120.0, 1.0, 0.0, gyro_bias=bias)
        self.assertLess(abs(st.yaw - y0), 0.01)  # without the estimate: 0.3 rad

    def test_gyro_without_bias_update_drifts(self):
        core = WheelOdomFix(Config(yaw_source="gyro", zupt=False))
        drive(core, 0.0, 10.0, 0.0, 0.0, gyro_bias=0.003)
        st = drive(core, 10.0, 110.0, 1.0, 0.0, gyro_bias=0.003)
        self.assertAlmostEqual(st.yaw, 0.003 * 110, delta=0.01)

    def test_fused_tracks_um7_and_learns_bias(self):
        core = WheelOdomFix(Config(yaw_source="fused", fused_tau=10.0, zupt=False))
        st = drive(core, 0.0, 300.0, 1.0, 0.0, yaw0=0.4, gyro_bias=0.003)
        self.assertAlmostEqual(core.bias, 0.003, delta=2e-4)
        self.assertAlmostEqual(st.yaw, 0.4, delta=0.01)

    def test_fused_rejects_magnetic_spike(self):
        core = WheelOdomFix(Config(yaw_source="fused", fused_tau=20.0, fused_gate=0.3, zupt=False))
        drive(core, 0.0, 30.0, 1.0, 0.0)
        spike = lambda t: 1.0 if 30.0 < t < 35.0 else 0.0  # noqa: E731  5 s, 57 deg disturbance
        st = drive(core, 30.0, 40.0, 1.0, 0.0, um7_yaw=spike)
        self.assertLess(abs(st.yaw), 0.01)
        self.assertGreater(core.n_gated, 0)



class TestEncoderWindows(unittest.TestCase):
    def test_left_position_freezes(self):
        """Both sides at 6 rad/s (~1 m/s), 50 Hz; from t = 21 s the left position stops advancing every other sample."""
        S, pl, pr = [], 0.0, 0.0
        for k in range(50 * 40):
            t = k * 0.02
            if k:
                pr += 6.0 * 0.02
                if t < 21.0 or k % 2:
                    pl += 6.0 * 0.02
            S.append((t, pl, pr, 6.0, 6.0))
        W = encoder_windows(S, 10.0)
        self.assertEqual(len(W), 4)
        for w in W[:2]:
            self.assertAlmostEqual(w["ratio"][0], 1.0, places=2)
            self.assertEqual(w["frozen"], [0, 0])
        for w in W[2:]:
            self.assertAlmostEqual(w["ratio"][0], 0.5, delta=0.06)
            self.assertAlmostEqual(w["ratio"][1], 1.0, places=2)
            self.assertGreater(w["frozen"][0], 200)
        self.assertEqual(encoder_windows(S[:5], 10.0)[0]["ratio"], [None, None])     # < 1 rad: no ratio


if __name__ == "__main__":
    unittest.main()
