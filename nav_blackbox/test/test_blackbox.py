"""nav_blackbox core (stdlib unittest; Python 3.8 and 3.12): rings, incident triggers, disk caps, GUI log excerpt,
summary.

  python -m unittest discover -s nav_blackbox/test
"""
import json
import os
import sys
import tempfile
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src"))
from nav_blackbox import core as C  # noqa: E402


class TestRing(unittest.TestCase):
    def test_age_and_size(self):
        r = C.Ring(10.0, 1000)
        for k in range(30):
            r.append(float(k), "/a", b"x" * 10)
        self.assertEqual(r.q[0][0], 19.0)                     # 10 s behind the newest (29)
        self.assertEqual(r.bytes, 110)
        self.assertEqual(len(r.window(25.0)), 5)
        self.assertEqual(len(r.window(20.0, 22.0)), 3)
        r2 = C.Ring(100.0, 50)                                # size cap before the age
        for k in range(10):
            r2.append(float(k), "/a", b"x" * 10)
        self.assertEqual((len(r2.q), r2.bytes), (5, 50))
        self.assertEqual(r2.dropped, 5)
        self.assertEqual(r2.stats()["span_s"], 4.0)


class TestTriggers(unittest.TestCase):
    def test_route_status(self):
        tr = C.Triggers({"blocked_s": 5.0, "min_interval_s": 30.0})
        self.assertEqual(tr.on_route_status(0.0, {"state": "FOLLOWING"}), [])
        self.assertEqual([k for k, _ in tr.on_route_status(1.0, {"state": "OVERRIDE"})], ["takeover"])
        self.assertEqual(tr.on_route_status(1.5, {"state": "OVERRIDE"}), [])            # only on the transition
        tr.on_route_status(2.0, {"state": "PAUSED"})
        tr.on_route_status(3.0, {"state": "OVERRIDE"})
        self.assertEqual(tr.ignored["takeover"], 1)                                     # debounced
        for t in (10.0, 12.0, 14.9):
            self.assertEqual(tr.on_route_status(t, {"state": "BLOCKED"}), [])
        f = tr.on_route_status(15.0, {"state": "BLOCKED", "message": "route blocked", "no_alternative": "blocked"})
        self.assertEqual([k for k, _ in f], ["blocked"])
        self.assertIn("no alternative", f[0][1])
        self.assertEqual(tr.on_route_status(25.0, {"state": "BLOCKED"}), [])            # once per episode
        f = tr.on_route_status(26.0, {"state": "FAILED", "code": "blocked", "message": "no alternative"})
        self.assertEqual([k for k, _ in f], ["failed"])

    def test_stop_loc_fastlio_button(self):
        tr = C.Triggers({"button": 8, "button_hold_s": 1.0})
        self.assertEqual([k for k, _ in tr.on_stop_latched(0.0, True)], ["stop"])
        self.assertEqual(tr.on_stop_latched(0.5, True), [])
        self.assertEqual(tr.on_loc_status(0.0, "OK"), [])
        self.assertEqual([k for k, _ in tr.on_loc_status(1.0, "LOST")], ["loc_lost"])
        self.assertEqual(tr.on_loc_status(2.0, "LOST"), [])
        self.assertEqual(tr.on_loc_event(3.0, {"kind": "lock_confirmed"}), [])
        self.assertEqual([k for k, _ in tr.on_loc_event(3.0, {"kind": "odometry_failure", "text": "jump"})],
                         ["fastlio"])
        b = [0] * 15
        b[8] = 1
        self.assertEqual(tr.on_joy(10.0, b), [])
        self.assertEqual(tr.on_joy(10.5, b), [])
        self.assertEqual([k for k, _ in tr.on_joy(11.0, b)], ["button"])
        self.assertEqual(tr.on_joy(12.0, b), [])                                        # held: once
        self.assertEqual(tr.on_joy(12.1, [0] * 15), [])
        self.assertEqual([k for k, _ in tr.manual(12.2, "x")], ["manual"])               # never debounced
        self.assertEqual(C.Triggers().on_joy(0.0, b), [])                                # button off by default

    def test_hour_cap(self):
        c = C.HourCap(2)
        self.assertTrue(c.take(0.0) and c.take(10.0))
        self.assertFalse(c.take(20.0))
        self.assertTrue(c.take(3601.0))


class TestDisk(unittest.TestCase):
    def test_cap_dir_and_gui_log(self):
        with tempfile.TemporaryDirectory() as d:
            for k, n in enumerate(("a.bag", "b.bag", "c.bag.active", "d.bag")):
                p = os.path.join(d, n)
                with open(p, "wb") as f:
                    f.write(b"x" * 100)
                os.utime(p, (1000 + k, 1000 + k))
            gone = C.cap_dir(d, 250, suffixes=(".bag",))
            self.assertEqual(gone, ["a.bag", "b.bag"])                                   # oldest first, .active kept
            self.assertTrue(os.path.exists(os.path.join(d, "c.bag.active")))
            inc = os.path.join(d, "inc")
            for k in range(3):
                q = os.path.join(inc, "i%d" % k)
                os.makedirs(q)
                with open(os.path.join(q, "x"), "wb") as f:
                    f.write(b"y" * 100)
                os.utime(q, (2000 + k, 2000 + k))
            self.assertEqual(C.cap_dir(inc, 150, keep={"i0"}), ["i1", "i2"])            # the open one is kept
            log = os.path.join(d, "api.jsonl")
            with open(log + ".1", "w") as f:
                f.write(json.dumps({"ts": 10.0, "path": "/api/a"}) + "\n")
            with open(log, "w") as f:
                f.write(json.dumps({"ts": 20.0, "path": "/api/b"}) + "\nnot json\n" +
                        json.dumps({"ts": 40.0, "path": "/api/c"}) + "\n")
            lines = C.gui_log_excerpt(log, 5.0, 30.0)
            self.assertEqual([json.loads(x)["path"] for x in lines], ["/api/a", "/api/b"])
            self.assertGreater(C.free_gb(d), 0.0)


class TestSummary(unittest.TestCase):
    def test_build(self):
        T = 1000.0
        dec = {"/nav/route_manager/status": [(990.0, {"state": "FOLLOWING", "message": "following"}),
                                            (999.0, {"state": "BLOCKED", "message": "route blocked 3 m ahead",
                                                     "reroutes": 1, "code": None})],
               "/nav/cmd_gate/state": [(999.5, {"reason": "ok", "limit": 0.5, "stop": {"latched": False}})],
               "/nav/cmd_vel_raw": [(995.0, (0.4, 0.1)), (999.0, (0.0, 0.0))],
               "/husky_velocity_controller/cmd_vel": [(995.0, (0.38, 0.1))],
               "/nav/route_manager/events": [(998.0, {"event": "mission: FOLLOWING -> BLOCKED x"})],
               "/localization/status": [(999.0, "OK")]}
        s, md = C.build_summary(T, [(T, "blocked", "BLOCKED for 30 s")], dec, {"files": {"light.bag": "12 messages"}})
        self.assertEqual(s["mission"]["state"], "BLOCKED")
        self.assertEqual(s["commands_last_10s"]["controller_raw"]["max_abs_vx"], 0.4)
        self.assertEqual([q[1] for q in s["state_transitions"]], ["FOLLOWING", "BLOCKED"])
        self.assertIn("**blocked**", md)
        self.assertIn("light.bag", md)
        json.dumps(s)
        self.assertTrue(C.stamp_name(time.time(), "stop").endswith("_stop"))


if __name__ == "__main__":
    unittest.main()
