"""Randomized property tests of the route manager core (mission_fuzz.py: the real Mission + CmdGate through the
route_manager_node glue against random events; invariants: no livelock, explicit reasons, zero output when it must
be, bounded re-routes, monotonic progress, termination, JSON feedback). Every run: a few fixed random seeds on the
navigation grid and on the path graph, every regression seed of mission_fuzz_regressions.json with the planner that found
it ("planner", default graph; known_bug seeds and open known_issues are only reported) and a mutation check (the 2026-12-02 BLOCKED <-> DETOUR livelock re-introduced in-process must be caught). Python 3.8 and
3.12, stdlib unittest.

  python -m unittest discover -s nav_bringup/test                       # included in the package's tests (~1-2 min)
  NAV_FUZZ_SEEDS=0:2000 NAV_FUZZ_JOBS=8 python -m unittest discover -s nav_bringup/test -p test_mission_properties.py
  python nav_bringup/test/mission_fuzz.py --seeds 0:2000 --jobs 8        # campaign with a JSON report
"""
import json
import os
import sys
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import mission_fuzz as F  # noqa: E402

with open(os.path.join(HERE, "mission_fuzz_regressions.json")) as _f:
    _DOC = json.load(_f)
REGRESSIONS = _DOC["seeds"]                       # each seed runs with its own generator version (fuzz_version)
OPEN_ISSUES = [k for k in _DOC.get("known_issues", []) if k.get("status") == "open"]


def _known(v):
    return any(v["kind"] == k["kind"] and k.get("match", "") in v["detail"] for k in OPEN_ISSUES)


def _new(res):
    """Results without the violations of open known issues (those are reported on stderr, not failed)."""
    out = []
    for r in res:
        for v in r["violations"]:
            if _known(v):
                sys.stderr.write("\nknown open issue, seed %d v%d: %s %s\n" % (v["seed"], r["version"], v["kind"],
                                                                            v["detail"][:160]))
        out.append(dict(r, violations=[v for v in r["violations"] if not _known(v)]))
    return out
JOBS = int(os.environ.get("NAV_FUZZ_JOBS", str(min(4, os.cpu_count() or 1))))
# the fixed random seeds of every run: the current generator on the grid, generator v2 on the graph
RANDOM_VERSION = int(os.environ.get("NAV_FUZZ_VERSION", "2"))


def _run(runs):
    """runs: [(seed, generator version, planner)]."""
    out = []
    for v, pl in sorted(set(q[1:] for q in runs)):
        out += F.campaign([q[0] for q in runs if q[1:] == (v, pl)], JOBS, version=v, planner=pl)
    return out


def _report(res):
    return "\n".join("seed %d %s t=%.1f %s: %s (repro: python %s --seed %d --version %d --planner %s -v)" % (
        v["seed"], v["kind"], v["t"], v["state"], v["detail"], os.path.relpath(F.__file__), v["seed"], r["version"],
        r["planner"])
        for r in res for v in r["violations"])


class TestMissionProperties(unittest.TestCase):
    def test_random_seeds(self):
        seeds = F.parse_seeds(os.environ.get("NAV_FUZZ_SEEDS", "9000:9004"))
        res = _new(F.campaign(seeds, JOBS, version=F.FUZZ_VERSION, planner="grid") +
                   F.campaign(seeds, JOBS, version=RANDOM_VERSION, planner="graph"))
        self.assertFalse(any(r["violations"] for r in res), _report(res))

    def test_regression_seeds(self):
        res = _new(_run([(r["seed"], r["fuzz_version"], r.get("planner", "graph")) for r in REGRESSIONS
                         if r["status"] == "regression"]))
        self.assertFalse(any(r["violations"] for r in res), _report(res))

    def test_known_bugs(self):
        """known_bug seeds (reported, not yet fixed) are run and reported, never failing the suite; one that passes is
        reported too (move it to "regression")."""
        for r in REGRESSIONS:
            if r["status"] != "known_bug":
                continue
            res = F.Run(r["seed"], stop_on_violation=True, version=r["fuzz_version"], planner=r.get("planner", "graph")).run()
            sys.stderr.write("\nknown bug seed %d: %s\n" % (r["seed"], "still failing: %s" % res["violations"][0]["detail"]
                                                            if res["violations"] else "PASSES now: mark it regression"))

    def test_long_reroute_confirmation(self):
        """A tight re-route limit (factor 1.2, +10 m) makes most re-routes wait for the operator stand-in's acceptance
        (mission no_alternative "long_reroute"): no violation; mutation: without the limit in the mission (re-routes
        taken silently, sim seed 129) the "reroute" invariant flags them."""
        mp = {"reroute_max_factor": 1.2, "reroute_max_extra_m": 10.0}
        seeds = [23, 26, 30]
        res = F.campaign(seeds, JOBS, version=3, mission_params=mp, verbose=True, planner="graph")
        self.assertFalse(any(r["violations"] for r in res), _report(res))
        acc = sum("operator accepts the long re-route" in s for r in res for _, s in r["trace"])
        self.assertGreaterEqual(acc, len(seeds), "the long re-route wait was not exercised")
        M = F.M
        with mock.patch.object(M.Mission, "reroute_cap", lambda self, remaining: None):
            flagged = [F.Run(s, mission_params=mp, stop_on_violation=True, version=3, planner="graph").run()
                       for s in seeds[:2]]
        kinds = [v["detail"] for r in flagged for v in r["violations"] if v["kind"] == "reroute"]
        self.assertTrue(any("without the operator's acceptance" in d for d in kinds), kinds)

    def test_catches_the_old_livelock(self):
        """Mutation check: _enter_blocked restarting the wait at every entry + detours not checked against the
        blocked stretch they rejoin into (the code before 2026-12-02 22:05) must be flagged."""
        M = F.M

        def old_enter_blocked(self, t, s, msg):
            self.block_ep = {"t0": t, "s0": s, "t_last": t}
            self.t_blocked = t
            self._set(t, M.BLOCKED, msg)
        with mock.patch.object(M.Mission, "_enter_blocked", old_enter_blocked):
            kinds = set()
            for seed in (5, 172):
                r = F.Run(seed, mission_params={"detour_chain_max": 0}, stop_on_violation=True, version=2,
                          planner="graph").run()
                kinds |= set(v["kind"] for v in r["violations"])
        self.assertTrue(kinds & {"oscillation", "livelock", "terminate"}, kinds)


if __name__ == "__main__":
    unittest.main()
