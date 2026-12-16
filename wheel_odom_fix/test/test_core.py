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
    pos = core.test_pos = getattr(core, "test_pos", [0.0, 0.0])      # encoders, rad: they go on between calls
    for t, k in ev:
        yaw = yaw0 + wz * (t - t0)
        if k == 0:
            meas = yaw if um7_yaw is None else um7_yaw(t)
            core.on_imu(t, wz + gyro_bias, q_yaw(meas))
        else:
            vl, vr = v - wz * track / 2, v + wz * track / 2
            wl, wr = vl / (R * core.cfg.speed_scale), vr / (R * core.cfg.speed_scale)
            pos[0] += wl / joint_hz
            pos[1] += wr / joint_hz
            st = core.on_joints(t, NAMES, [wl, wr, wl, wr], [pos[0], pos[1], pos[0], pos[1]])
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
        core = WheelOdomFix(Config(speed_scale=0.944, yaw_source="um7"))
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

    def test_arc(self):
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
        core = WheelOdomFix(Config(yaw_source="um7"))
        st = drive(core, 0.0, 4.0, 1.0, 0.5, yaw0=math.pi - 1.0)  # crosses +pi -> -pi
        rad = 1.0 / 0.5
        y0, y1 = math.pi - 1.0 + 0.05, math.pi - 1.0 + 2.0
        ex, ey = rad * (math.sin(y1) - math.sin(y0)), rad * (math.cos(y0) - math.cos(y1))
        self.assertLess(math.hypot(st.x - ex, st.y - ey), 0.005)
        self.assertAlmostEqual(st.yaw, wrap(y1), places=6)

    def test_zero_initial_yaw(self):
        core = WheelOdomFix(Config(yaw_source="um7", zero_initial_yaw=True))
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
        yaw_stale = st.yaw
        st = drive(core, 7.0, 12.0, 0.0, 0.0, yaw0=0.6)  # IMU back: on from the wheels' heading, towards the UM7 turn
        self.assertEqual(st.status, "ok")
        self.assertTrue(yaw_stale < st.yaw < 0.61, (yaw_stale, st.yaw))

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


class TestHeading(unittest.TestCase):
    def test_bias_from_a_short_stop(self):
        core = WheelOdomFix(Config(yaw_source="gyro"))
        drive(core, 0.0, 2.0, 0.0, 0.0, gyro_bias=0.003)
        self.assertAlmostEqual(core.heading.x[1], 0.003, delta=5e-4)
        st = drive(core, 2.0, 102.0, 1.0, 0.0, gyro_bias=0.003)
        self.assertLess(abs(st.yaw), 0.06)                                            # without the stop: 0.3 rad
        self.assertLess(abs(st.yaw), 3 * math.sqrt(st.yaw_var))

    def test_coasting_turn_is_not_a_standstill(self):
        """The command of a turn on the spot is already 0, the wheels still turn (opposite ways) and so does the robot."""
        core = WheelOdomFix(Config(yaw_source="gyro"))
        drive(core, 0.0, 5.0, 0.0, 0.0)
        pos = core.test_pos
        for i in range(1, 11):                                                        # 1 s at 0.3 rad/s, command 0
            t = 5.0 + 0.1 * i
            core.on_imu(t, 0.3, q_yaw(0.0))
            pos[0] -= 0.18 * 0.1 / R
            pos[1] += 0.18 * 0.1 / R
            core.on_joints(t, NAMES, [0.0] * 4, [pos[0], pos[1], pos[0], pos[1]])
        self.assertLess(abs(core.heading.x[1]), 1e-3)
        for i in range(1, 41):                                                        # turned by hand: no wheel moves
            core.on_imu(6.0 + 0.05 * i, 0.3, q_yaw(0.0))
            if i % 2 == 0:
                core.on_joints(6.0 + 0.05 * i, NAMES, [0.0] * 4, [pos[0], pos[1], pos[0], pos[1]])
        self.assertLess(abs(core.heading.x[1]), 1e-3)

    def test_gyro_without_bias_update_drifts(self):
        core = WheelOdomFix(Config(yaw_source="gyro", zupt=False))
        drive(core, 0.0, 10.0, 0.0, 0.0, gyro_bias=0.003)
        st = drive(core, 10.0, 110.0, 1.0, 0.0, gyro_bias=0.003)
        self.assertAlmostEqual(st.yaw, 0.003 * 110, delta=0.01)

    def test_um7_yaw_stops_the_drift_without_stops(self):
        out = {}
        for source in ("gyro", "fused"):
            core = WheelOdomFix(Config(yaw_source=source, zupt=False))
            out[source] = drive(core, 0.0, 600.0, 1.0, 0.0, gyro_bias=0.003)
        self.assertGreater(abs(out["gyro"].yaw), 1.7)
        self.assertLess(abs(out["fused"].yaw), 0.25)

    def test_um7_yaw_is_not_a_direction(self):
        """The UM7 yaw turns 60 deg in two minutes (leaving the laboratory) and stays there: the robot did not turn. The
        bias takes part of it, so it does reach the heading, but less than with the UM7 yaw as is."""
        core = WheelOdomFix(Config())
        drive(core, 0.0, 5.0, 0.0, 0.0)
        field = lambda t: 1.05 * min(1.0, max(0.0, (t - 30.0) / 120.0))               # noqa: E731
        st = drive(core, 5.0, 600.0, 1.0, 0.0, um7_yaw=field)
        self.assertLess(abs(st.yaw), 0.7)

    def test_magnetic_jump(self):
        core = WheelOdomFix(Config())
        drive(core, 0.0, 30.0, 1.0, 0.0)
        spike = lambda t: 1.0 if 30.0 < t < 35.0 else 0.0                              # noqa: E731
        st = drive(core, 30.0, 40.0, 1.0, 0.0, um7_yaw=spike)
        self.assertLess(abs(st.yaw), 0.03)


class TestEncoderFaults(unittest.TestCase):
    """The velocities of /joint_states are the command: only the positions tell what the wheels did."""

    def run_wheels(self, seconds, command, real, encoder=lambda t, l, r: (l, r), yaw=lambda t: 0.0, core=None, t0=0.0):
        """command, real: t -> (left, right) m/s; encoder: (t, left, right) increments in m -> what the board counts."""
        core = core or WheelOdomFix(Config())
        pos = core.test_pos = getattr(core, "test_pos", [0.0, 0.0])
        out = []
        for i in range(int(seconds * 10) + 1):
            t = t0 + 0.1 * i
            core.on_imu(t, (yaw(t) - yaw(t - 0.1)) / 0.1, q_yaw(yaw(t)))
            if i:
                d = encoder(t, *[x * 0.1 for x in real(t)])
                pos[0] += d[0] / R
                pos[1] += d[1] / R
            c = [x / R for x in command(t)]
            out.append(core.on_joints(t, NAMES, [c[0], c[1], c[0], c[1]], [pos[0], pos[1], pos[0], pos[1]]))
        return core, out

    def test_slow_left_encoder_dies(self):
        go = lambda t: (0.5, 0.5)                                                     # noqa: E731
        core, out = self.run_wheels(60, go, go, lambda t, l, r: (l if t < 20 else 0.0, r))
        self.assertEqual({s.source for s in out[:200]}, {"both"})
        self.assertEqual({s.source for s in out[215:]}, {"right"})
        self.assertEqual(out[-1].status, "right_encoder_only")
        self.assertAlmostEqual(out[-1].x, 30.0, delta=0.25)                           # lost only while noticing it
        self.assertAlmostEqual(out[-1].v, 0.5, delta=0.01)

    def test_fast_both_encoders_fade(self):
        """As on 2026-12-04: at 1 m/s the left count fades to none, then the right one, and the robot goes on."""
        go = lambda t: (1.0, 1.0)                                                     # noqa: E731
        fade = lambda t, a: min(1.0, max(0.0, 1.0 - (t - a) / 100.0))                 # noqa: E731
        core, out = self.run_wheels(400, go, go, lambda t, l, r: (l * fade(t, 60), r * fade(t, 200)))
        self.assertEqual({s.source for s in out[1:]}, {"command"})
        self.assertAlmostEqual(out[-1].x, 400.0, delta=0.2)
        self.assertAlmostEqual(min(s.v for s in out), 1.0, delta=0.001)
        self.assertEqual([out[k].status for k in (500, 1500, 3000)], ["ok", "left_encoder_low", "encoders_low"])

    def test_slowing_down_goes_back_to_the_encoders(self):
        """Fast with the left encoder dead, then slow: it counts well again, and it is used at once."""
        go = lambda t: (1.0, 1.0) if t < 30 else (0.5, 0.5)                           # noqa: E731
        core, out = self.run_wheels(60, go, go, lambda t, l, r: (0.0 if t < 30 else l, r))
        self.assertEqual({s.source for s in out[302:]}, {"both"})
        self.assertEqual(out[-1].status, "ok")
        self.assertAlmostEqual(out[-1].x, 45.0, delta=0.15)

    def test_emergency_stop_while_fast(self):
        """The command is still 1 m/s, but the motors are off: the encoders say that the robot stopped."""
        go = lambda t: (1.0, 1.0)                                                     # noqa: E731
        core, _ = self.run_wheels(10, go, go)
        core.motors_off = True
        core, out = self.run_wheels(10, go, lambda t: (0.0, 0.0), core=core, t0=10.1)
        self.assertAlmostEqual(out[-1].x, 10.0, delta=0.15)
        self.assertAlmostEqual(out[-1].v, 0.0, delta=0.001)

    def test_encoder_trusted_again_only_after_a_while(self):
        go = lambda t: (0.5, 0.5)                                                     # noqa: E731
        core, out = self.run_wheels(70, go, go, lambda t, l, r: (0.0 if 10 < t < 20 else l, r))
        back = next(s.t for s in out if s.t > 20 and s.source == "both")
        self.assertTrue(20 + 20.0 / 0.5 <= back <= 20 + 20.0 / 0.5 + 3, back)

    def test_robot_held_while_commanded(self):
        """Emergency stop or motors off: both encoders still, the command is not believed."""
        core, out = self.run_wheels(20, lambda t: (0.5, 0.5), lambda t: (0.5, 0.5) if t < 10 else (0.0, 0.0))
        self.assertEqual({s.source for s in out}, {"both"})
        self.assertAlmostEqual(out[-1].x, 5.0, delta=0.1)
        self.assertAlmostEqual(out[-1].v, 0.0, delta=0.01)

    def test_blocked_wheel_is_not_an_encoder_fault(self):
        """The left wheel really stops: the robot turns and the IMU sees it, so both encoders are right."""
        track = Config().track_width_eff
        core, out = self.run_wheels(6, lambda t: (0.5, 0.5), lambda t: (0.0, 0.5), yaw=lambda t: 0.5 / track * t)
        self.assertEqual({s.source for s in out}, {"both"})
        self.assertAlmostEqual(out[-1].distance, 1.5, delta=0.1)

    def test_both_encoders_wrong_or_missing(self):
        go = lambda t: (0.5, 0.5)                                                     # noqa: E731
        core, out = self.run_wheels(20, go, go, lambda t, l, r: (0.0, -r) if t > 5 else (l, r))
        self.assertEqual(out[-1].source, "none")
        self.assertEqual(out[-1].status, "no_encoder")
        self.assertGreater(out[-1].v_var, 10 * out[40].v_var)
        core = WheelOdomFix(Config())
        for i in range(101):
            core.on_imu(0.1 * i, 0.0, q_yaw(0.0))
            st = core.on_joints(0.1 * i, NAMES, [0.5 / R] * 4, ())                    # no positions in the message
        self.assertEqual(st.source, "none")
        self.assertAlmostEqual(st.x, 5.0, delta=0.06)

    def test_base_restart(self):
        """husky_base starts again: its positions jump to zero, and the odometry goes on."""
        go = lambda t: (0.5, 0.5)                                                     # noqa: E731
        core, out = self.run_wheels(30, go, go)
        core.test_pos[:] = [0.0, 0.0]
        core, out = self.run_wheels(30, go, go, core=core, t0=30.1)
        self.assertAlmostEqual(out[-1].x, 30.05, delta=0.2)
        self.assertEqual(out[-1].source, "both")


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
