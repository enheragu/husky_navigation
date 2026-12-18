"""Verification retried from a turned start (2026-12-18): from the lab's parking gap Scan Context found the right
place but its bird's-eye refinement started the ICP 0.85 m / 8 deg off, beyond its ~6 deg basin, and the lock was
refused at every attempt. Stubbed search / verification, no map: fast.

  python -m unittest discover -s lidar_localization/test -p test_retry.py
"""
import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim  # noqa: E402,F401  (sets sys.path)

from map_session_logger.geometry import rot_z  # noqa: E402
from lidar_localization.relocalization import Hypothesis, Prior, Query, Relocalizer  # noqa: E402


def pose(x, y, yaw_deg):
    T = np.eye(4)
    T[:3, :3] = rot_z(math.radians(yaw_deg))
    T[:2, 3] = x, y
    return T


GOOD = {"overlap": 1.0, "inlier_ratio": 0.97, "rmse": 0.06, "n_struct": 700, "overlap_struct": 1.0, "inlier_struct": 0.98,
        "score": 0.98, "min_eig_t": 0.26}
NEAR = dict(GOOD, inlier_ratio=0.63, inlier_struct=0.54, score=0.54)      # aligned halfway: overlaps, few inliers
FAR = dict(GOOD, overlap=0.1, overlap_struct=0.05, score=0.0)


def run(hyps, outcome, params=None, priors=()):
    """outcome(T_init) -> (T_end, ev, reason). Returns (search result, starts verified)."""
    r = Relocalizer(None, None, params, log=lambda s: None)
    r.hypotheses = lambda q, pri, use_sc=True: list(hyps)
    calls = []

    def verify(src, T_init):
        calls.append(np.array(T_init))
        return outcome(T_init)
    r.verify = verify
    return r.search(Query(0.0, np.zeros((10, 3)), np.array([0, 0, 1.0]), None), list(priors)), calls


def yaw(T):
    return math.degrees(math.atan2(T[1, 0], T[0, 0]))


class TestYawRetry(unittest.TestCase):
    TRUTH = pose(88.85, -61.59, 8.4)
    START = pose(87.99, -61.52, 0.2)                     # the lab's Scan Context start

    def lab(self, T_init):
        """ICP converges onto the truth from within 6 deg of its heading, stops halfway from farther."""
        if abs(yaw(T_init) - 8.4) <= 6.0 and np.hypot(*(T_init[:2, 3] - self.TRUTH[:2, 3])) < 1.0:
            return self.TRUTH, dict(GOOD), None
        return T_init, dict(NEAR), "structure_mismatch"

    def test_turned_start_locks(self):
        res, calls = run([Hypothesis(self.START, "scancontext", 0.97, {"sc_dist": 0.02})], self.lab)
        self.assertTrue(res["ok"], res["reason"])
        np.testing.assert_allclose(res["T"], self.TRUTH)
        self.assertEqual(res["n_retries"], 1)
        self.assertAlmostEqual(yaw(calls[1]), 6.2, places=6)          # turned about the hypothesis' own position
        np.testing.assert_allclose(calls[1][:3, 3], self.START[:3, 3])

    def test_no_retry_without_overlap(self):
        res, calls = run([Hypothesis(self.START, "scancontext", 0.97, {})], lambda T: (T, dict(FAR), "overlap"))
        self.assertFalse(res["ok"])
        self.assertEqual(len(calls), 1)

    def test_no_retry_for_prior_peaks(self):
        """Bird's-eye peaks of a prior already cover the yaw range at 2-3 deg steps (and the tracking's wide search
        must not get slower)."""
        for src in ("gnss", "operator", "bridge", "track"):
            pri = [Prior(self.START[:2, 3], 3.0, None, None, src)]
            res, calls = run([Hypothesis(self.START, src, 0.19, {"bev_peak_ratio": 1.2})], self.lab, priors=pri)
            self.assertFalse(res["ok"], src)
            self.assertEqual(len(calls), 1, src)

    def test_retries_are_bounded(self):
        hyps = [Hypothesis(pose(10.0 * k, 0.0, 0.0), "scancontext", 0.9, {}) for k in range(5)]
        res, calls = run(hyps, lambda T: (T, dict(NEAR), "inlier_ratio"))
        self.assertFalse(res["ok"])
        self.assertEqual(res["n_retries"], 4)
        self.assertEqual(len(calls), 5 + 4)
        self.assertEqual(res["rejected"], {"inlier_ratio": 5})          # retries are not counted as hypotheses

    def test_retry_fits_are_competitors(self):
        """A retry that fits at another place competes like any hypothesis: two distinct fits alike -> refused."""
        other = pose(20.0, 0.0, 0.0)

        def outcome(T):
            if np.allclose(T[:2, 3], other[:2, 3]):
                return other, dict(GOOD, score=0.95), None
            return self.lab(T)
        hyps = [Hypothesis(self.START, "scancontext", 0.97, {}), Hypothesis(other, "scancontext", 0.9, {})]
        res, _ = run(hyps, outcome)
        self.assertFalse(res["ok"])
        self.assertIn("ambiguous (2 distinct poses fit", res["reason"])


if __name__ == "__main__":
    unittest.main()
