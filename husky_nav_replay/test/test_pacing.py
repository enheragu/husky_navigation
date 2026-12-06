"""Unit tests of the paced replay bookkeeping and the odometry continuity check (no ROS):
python -m unittest discover test"""
import os
import sys
import threading
import time
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src"))
from husky_nav_replay.odomcheck import continuity  # noqa: E402
from husky_nav_replay.pacing import Pacer  # noqa: E402


class PacerTest(unittest.TestCase):
    def test_window_blocks_until_an_odometry_settles_the_oldest(self):
        p = Pacer(window=3)
        for k in range(3):
            self.assertTrue(p.wait_slot(0))
            p.on_sent(100.0 + 0.1 * k)
        self.assertFalse(p.wait_slot(0.05))          # full: the next cloud waits
        p.ack(100.0999)                              # FAST-LIO stamps the scan END of the first cloud
        self.assertEqual(p.pending, 2)
        self.assertTrue(p.wait_slot(0))
        self.assertEqual(p.max_pending, 3)

    def test_an_odometry_before_the_scan_end_settles_nothing(self):
        p = Pacer(window=1)
        p.on_sent(100.0)
        p.ack(100.02)                                # older than stamp + margin: another scan's
        self.assertEqual(p.pending, 1)

    def test_a_later_odometry_settles_clouds_the_consumer_skipped(self):
        p = Pacer(window=10)
        for k in range(5):
            p.on_sent(100.0 + 0.1 * k)               # FAST-LIO publishes nothing for its first scan
        p.ack(100.4999)
        self.assertEqual(p.pending, 0)
        self.assertTrue(p.wait_idle(0))

    def test_an_out_of_order_odometry_does_not_go_back(self):
        p = Pacer(window=5)
        p.on_sent(100.0)
        p.on_sent(100.1)
        p.ack(100.1999)
        p.ack(100.0999)
        self.assertEqual(p.pending, 0)
        self.assertEqual(p.acks, 2)

    def test_wait_slot_wakes_up_on_an_odometry_from_another_thread(self):
        p = Pacer(window=1)
        p.on_sent(100.0)
        threading.Timer(0.1, p.ack, args=(100.1,)).start()
        tic = time.time()
        self.assertTrue(p.wait_slot(5.0))
        self.assertLess(time.time() - tic, 2.0)

    def test_window_must_be_positive(self):
        with self.assertRaises(ValueError):
            Pacer(window=0)


class ContinuityTest(unittest.TestCase):
    def setUp(self):
        self.t = 1796385364.0 + np.arange(0, 60, 0.1)
        self.p = np.c_[np.arange(len(self.t)) * 0.1, np.zeros(len(self.t)), np.linspace(0, 3, len(self.t))]

    def test_a_continuous_10_hz_odometry_with_slow_drift_passes(self):
        r = continuity(self.t, self.p)
        self.assertTrue(r["ok"])
        self.assertAlmostEqual(r["rate_hz"], 10.0, places=2)
        self.assertEqual(r["z_max"], 3.0)            # slow vertical drift is reported, not a failure

    def test_a_gap_fails(self):
        keep = np.ones(len(self.t), bool)
        keep[100:106] = False                        # 0.7 s without scans
        r = continuity(self.t[keep], self.p[keep])
        self.assertFalse(r["ok"])
        self.assertEqual(r["n_gaps"], 1)
        self.assertEqual(r["gaps"][0], [9.9, 0.7])
        self.assertIn("gap 0.70 s at t = 9.9 s", r["reason"])

    def test_a_jump_fails(self):
        p = self.p.copy()
        p[300:, 2] -= 15.0                           # the free fall of a diverged FAST-LIO
        r = continuity(self.t, p)
        self.assertFalse(r["ok"])
        self.assertEqual(r["n_jumps"], 1)
        self.assertEqual(r["jumps"][0][0], 30.0)

    def test_input_order_does_not_matter(self):
        o = np.random.RandomState(0).permutation(len(self.t))
        self.assertTrue(continuity(self.t[o], self.p[o])["ok"])

    def test_bad_input(self):
        with self.assertRaises(ValueError):
            continuity(self.t, self.p[:-1])
        self.assertFalse(continuity(self.t[:1], self.p[:1])["ok"])


if __name__ == "__main__":
    unittest.main()
