"""The operator's relocalization requests (GUI «Relocalizar en el mapa» = /initialpose, «Relocalización global» =
~relocalize), 2026-12-18: in the lab's parking gap the right pose verified (score 0.97, the only one that fit) but was
refused for a flat bird's-eye peak (ratio 1.01-1.04 < 1.05: rows of tables 3 m apart), and a request did not bring the
next attempt forward with the robot still (30 s). Stubbed search / verification, no map: fast.

  python -m unittest discover -s lidar_localization/test -p test_operator.py
"""
import math
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim  # noqa: E402,F401  (sets sys.path)

from map_session_logger.geometry import pose_matrix, rot_z  # noqa: E402
from lidar_localization.localizer import Localizer  # noqa: E402
from lidar_localization.relocalization import Hypothesis, Prior, Query, Relocalizer, bev_search_multi  # noqa: E402


def pose(x, y, yaw_deg):
    T = np.eye(4)
    T[:3, :3] = rot_z(math.radians(yaw_deg))
    T[:2, 3] = x, y
    return T


GOOD = {"overlap": 1.0, "inlier_ratio": 0.96, "rmse": 0.06, "n_struct": 700, "overlap_struct": 1.0, "inlier_struct": 0.97,
        "score": 0.97, "min_eig_t": 0.26}
BAD = dict(GOOD, inlier_ratio=0.55, inlier_struct=0.45, score=0.45)


class Stub(object):
    """Relocalizer whose hypotheses and verification are given: verify(T_init) returns the outcome of the closest
    listed start (T_end, ev, reason); unlisted starts do not fit."""

    def __init__(self, hyps, outcomes, params=None):
        self.r = Relocalizer(None, None, params, log=lambda s: None)
        self.r.hypotheses = lambda q, priors, use_sc=True: list(hyps)
        self.calls = []

        def verify(src, T_init):
            self.calls.append(T_init[:2, 3].copy())
            for T0, out in outcomes:
                if np.allclose(T0, T_init, atol=1e-6):
                    return out
            return T_init, dict(BAD), "inlier_ratio"
        self.r.verify = verify

    def search(self, priors):
        return self.r.search(Query(0.0, np.zeros((10, 3)), np.array([0, 0, 1.0]), None), priors)


def window(peaks, xy=(0.0, 0.0), radius=9.0, yaw=0.0, half=60.0):
    return {"xy": np.array(xy, float), "radius_m": radius, "yaw": None if yaw is None else math.radians(yaw),
            "yaw_half_deg": half, "peaks": peaks}


class TestOperatorWindow(unittest.TestCase):
    OP = [Prior(np.zeros(2), 3.0, 0.0, math.radians(20), "operator")]

    def case(self, rivals, source="operator", win=True, rival_fits=(), extra_fit=None, params=None):
        """Winner at the origin (BEV score 0.19, ratio 1.03); rivals [(score, T)] as bird's-eye peaks of the window."""
        Tw = pose(0.0, 0.0, 0.0)
        info = {"bev_score": 0.19, "bev_peak_ratio": 1.03}
        if win:
            info["operator_window"] = window([(0.19, Tw)] + list(rivals))
        hyps = [Hypothesis(Tw, source, 0.19, info)]
        outcomes = [(Tw, (Tw, dict(GOOD), None))]
        for T in rival_fits:
            outcomes.append((T, (T, dict(GOOD, score=0.9), None)))
        if extra_fit is not None:
            hyps.append(Hypothesis(extra_fit, source, 0.18, {"bev_score": 0.18, "bev_peak_ratio": 1.03}))
            outcomes.append((extra_fit, (extra_fit, dict(GOOD, score=0.6), None)))
        s = Stub(hyps, outcomes, params)
        pri = self.OP if source == "operator" else [Prior(np.zeros(2), 3.0, None, None, source)]
        return s.search(pri), s

    def test_rivals_inside_the_window_rejected_by_verification(self):
        rivals = [(0.186, pose(-2.1, -0.5, 0.0)), (0.184, pose(-3.0, -1.5, 16.0))]
        res, s = self.case(rivals)
        self.assertTrue(res["ok"], res["reason"])
        self.assertIn("2 bird's-eye rivals", res["reason"])
        self.assertEqual(len(s.calls), 3)                      # the winner + both rivals

    def test_a_rival_inside_the_window_that_fits_refuses(self):
        R = pose(-3.0, 0.0, 0.0)
        res, _ = self.case([(0.186, R)], rival_fits=[R])
        self.assertFalse(res["ok"])
        self.assertIn("rival 3.0 m away fits", res["reason"])

    def test_rival_converging_onto_the_winner_does_not_count(self):
        R = pose(-2.5, 0.0, 0.0)
        res, s = self.case([(0.186, R)])
        s.r.verify = lambda src, T: (pose(0.05, 0.0, 0.3), dict(GOOD), None)      # ICP from the rival lands on the winner
        res = s.search(self.OP)
        self.assertTrue(res["ok"], res["reason"])

    def test_rivals_outside_the_window_are_ignored(self):
        far = pose(10.5, 0.0, 0.0)                              # 10.5 m > 3 x 3 m: the operator ruled it out
        res, s = self.case([(0.195, far)])
        self.assertTrue(res["ok"], res["reason"])
        self.assertIn("0 bird's-eye rivals", res["reason"])
        self.assertFalse(any(np.allclose(c, far[:2, 3]) for c in s.calls))

    def test_low_rivals_are_not_verified(self):
        res, s = self.case([(0.17, pose(-3.0, 0.0, 0.0))])     # 0.19 / 0.17 = 1.12 >= 1.05: not a rival
        self.assertTrue(res["ok"], res["reason"])
        self.assertEqual(len(s.calls), 1)

    def test_too_many_rivals_refuse(self):
        rivals = [(0.185, pose(-3.0 * (k + 1), 0.5 * (k % 2), 0.0)) for k in range(3)] + \
                 [(0.185, pose(0.0, 2.5 * (k + 1), 0.0)) for k in range(3)]
        res, _ = self.case(rivals, params={"operator_max_rivals": 4})
        self.assertFalse(res["ok"])
        self.assertIn("6 rivals in the operator's window", res["reason"])

    def test_another_fitting_hypothesis_keeps_the_old_rule(self):
        res, _ = self.case([], extra_fit=pose(6.0, 0.0, 0.0))  # not unique (0.97 / 0.6 passes the 1.25 test)
        self.assertFalse(res["ok"])
        self.assertIn("bird's-eye peak ratio 1.03", res["reason"])

    def test_other_priors_keep_the_peak_ratio(self):
        for src in ("gnss", "bridge", "track"):
            res, s = self.case([(0.186, pose(-2.1, -0.5, 0.0))], source=src, win=False)
            self.assertFalse(res["ok"], src)
            self.assertIn("bird's-eye peak ratio 1.03", res["reason"])
            self.assertEqual(len(s.calls), 1)

    def test_winner_outside_the_window_keeps_the_peak_ratio(self):
        Tw = pose(0.0, 0.0, 0.0)
        info = {"bev_score": 0.19, "bev_peak_ratio": 1.03, "operator_window": window([(0.19, Tw)], xy=(9.5, 0.0))}
        s = Stub([Hypothesis(Tw, "operator", 0.19, info)], [(Tw, (Tw, dict(GOOD), None))])
        res = s.search(self.OP)
        self.assertFalse(res["ok"])
        self.assertIn("bird's-eye peak ratio 1.03", res["reason"])

    def test_yaw_outside_the_window_is_ignored_only_with_a_known_heading(self):
        R = pose(-3.0, 0.0, 70.0)                               # beyond the 60 deg half-window
        res, s = self.case([(0.186, R)], rival_fits=[R])
        self.assertTrue(res["ok"], res["reason"])
        Tw = pose(0.0, 0.0, 0.0)                                # heading unknown (full circle): the same rival counts
        info = {"bev_score": 0.19, "bev_peak_ratio": 1.03, "operator_window": window([(0.19, Tw), (0.186, R)], yaw=None)}
        s = Stub([Hypothesis(Tw, "operator", 0.19, info)], [(Tw, (Tw, dict(GOOD), None)), (R, (R, dict(GOOD), None))])
        res = s.search([Prior(np.zeros(2), 3.0, None, None, "operator")])
        self.assertFalse(res["ok"])
        self.assertIn("rival 3.0 m away fits", res["reason"])

    def test_window_peaks_of_the_search(self):
        """bev_search_multi: the window's peaks lie within its radius, and nothing changes without a window."""
        rng = np.random.default_rng(0)
        tgt = np.c_[rng.uniform(-20, 20, (4000, 2)), rng.uniform(0.0, 2.0, 4000)]
        src = tgt[np.hypot(tgt[:, 0], tgt[:, 1]) < 15.0] - [1.0, 0.5, 0.0]
        a = bev_search_multi(src, tgt, 0.0, 10.0, 2.0, 6.0, 20.0, 0.5, -0.3, 2.5)
        b = bev_search_multi(src, tgt, 0.0, 10.0, 2.0, 6.0, 20.0, 0.5, -0.3, 2.5, window_m=3.0)
        self.assertEqual(a[2], [])
        self.assertEqual(a[:2], b[:2])
        self.assertTrue(b[2])
        self.assertTrue(all(math.hypot(tx, ty) <= 3.0 + 1e-9 for _, _, tx, ty in b[2]))
        best = a[0][0]
        self.assertAlmostEqual(best[2], 1.0, delta=0.5)
        self.assertAlmostEqual(best[3], 0.5, delta=0.5)


class EmptyMap(object):
    def coverage_distance(self, xy):
        return 0.0

    def points_near(self, xy, radius, **kw):
        return np.zeros((0, 3))


class TestRequestNow(unittest.TestCase):
    """A failed attempt with the robot still is retried after reloc_retry_still_s (30 s); a request of the operator
    (service or /initialpose) tries at once and restarts the back-off."""

    def setUp(self):
        self.loc = Localizer(EmptyMap(), None, {}, log=lambda s: None)
        self.attempts = []
        self.loc._query = lambda t, T: Query(t, np.zeros((5000, 3)), np.array([0, 0, 1.0]), None)
        self.loc.reloc.search = lambda q, pri, **kw: (self.attempts.append((self.loc.now, [p.source for p in pri])) or {
            "ok": False, "reason": "no_verified_hypothesis", "n_hypotheses": 1, "rejected": {}, "time_s": 0.0})
        self.t = 0.0

    def run_to(self, t_end):
        while self.t < t_end:
            self.t = round(self.t + 0.1, 3)
            self.loc.on_imu(self.t, np.array([0.0, 0.0, 9.81]))
            self.loc.on_odometry(self.t, np.eye(4))
            self.loc.on_scan(self.t, np.zeros((100, 3)))
            self.loc.step(self.t)

    def test_service_tries_at_once(self):
        self.run_to(10.0)
        self.assertEqual(len(self.attempts), 1)                 # still: the first attempt only
        self.loc.request_relocalization(self.t, "service request")
        self.assertAlmostEqual(self.loc.reloc_backoff, self.loc.p["reloc_period_s"])
        self.run_to(10.3)
        self.assertEqual(len(self.attempts), 2)
        self.assertLess(self.attempts[1][0] - 10.0, 0.25)
        self.run_to(25.0)
        self.assertEqual(len(self.attempts), 2)                 # once: then the still rule again
        self.run_to(41.0)
        self.assertEqual(len(self.attempts), 3)

    def test_operator_pose_tries_at_once(self):
        self.run_to(10.0)
        self.loc.set_prior(self.t, pose_matrix(np.array([3.0, 1.0, 0.0]), np.array([0, 0, 0, 1.0])), 3.0,
                           math.radians(20))
        self.run_to(10.3)
        self.assertEqual(len(self.attempts), 2)
        self.assertEqual(self.attempts[1][1], ["operator"])
        self.assertLess(self.attempts[1][0] - 10.0, 0.25)


if __name__ == "__main__":
    unittest.main()
