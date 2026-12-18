"""Pure-Python parts of the navigation GUI (no ROS, no Flask): the "why" explanation, the action card and payloads
(model.py), destinations snapped to the path graph (goals.py), marked points with the map (pois.py), the API debug
log (apilog.py), the local occupancy image (livemap.py), saved routes (routes_store.py), robot.launch control
(modes.py), CPU helpers (health.py), the web server's address (listen.py). stdlib unittest; Python 3.8 and 3.12;
numpy + Pillow (+ nav_bringup / umh_map_builder sources).

  python -m unittest discover -s nav_gui/test -p 'test_*.py'
"""
import errno
import io
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from unittest import mock

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.join(HERE, "..", "..")
for p in ("nav_gui/src", "nav_bringup/src", "umh_map_builder/src", "map_session_logger/src"):
    sys.path.insert(0, os.path.join(REPO, p))

from nav_gui import basemap  # noqa: E402
from nav_gui import health as H  # noqa: E402
from nav_gui import livemap  # noqa: E402
from nav_gui import modes  # noqa: E402
from nav_gui.apilog import ApiLog, summarize_body, summarize_response  # noqa: E402
from nav_gui.goals import Destinations, planner_failure  # noqa: E402
from nav_gui.model import NavModel, Trail, card, clean, door_width_line, explain, gap_text  # noqa: E402
from nav_gui import husky as HK  # noqa: E402
from nav_gui import listen  # noqa: E402
from nav_gui.control import ControlLease  # noqa: E402
from nav_gui.pois import PoiStore, door_warning  # noqa: E402
from nav_gui.refroutes import RefRoutes, normalize  # noqa: E402
from nav_gui.routes_store import RouteStore, route_request  # noqa: E402
from umh_map_builder.elevation import GridSpec  # noqa: E402
from umh_map_builder.geodesy import EnuFrame  # noqa: E402

ENU = EnuFrame(38.27674, -0.69018, 143.0)


class Clock(object):
    t = 100.0

    def __call__(self):
        return self.t


def codes(why):
    return [w["code"] for w in why]


class TestModel(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.m = NavModel(ENU, "vTEST", clock=self.clock, deadman_label="L2")

    def feed(self, state="FOLLOWING", reason="ok", loc="OK", **mi):
        m = self.m
        m.on_loc_status(loc, [("sigma_xy", "0.050"), ("segment", "3"), ("fastlio", "ok")])
        m.on_mission(dict({"state": state, "message": "", "speed_limit": 0.5, "progress_m": 10.0,
                           "length_m": 100.0, "front_clearance_m": float("inf")}, **mi))
        m.on_gate({"reason": reason, "limit": 0.5, "armed": True, "stop": {"latched": reason == "stop_latched",
                                                                            "source": "service"},
                   "deadman": {"configured": True, "held": reason != "deadman_released", "presses": 1}})
        m.on_pose(10.0, 5.0, 0.3)
        m.on_speed(0.4, 0.0)
        return m.live()

    def test_why(self):
        live = self.feed()
        self.assertEqual(codes(live["why"]), ["moving"])
        self.assertAlmostEqual(live["pose"]["lat"], ENU.to_geodetic([10.0, 5.0, 0.0])[0], places=6)
        self.assertIsNone(live["mission"]["front_clearance_m"])           # inf -> None (JSON has no Infinity)
        self.assertEqual(codes(self.feed("PAUSED", "stop_latched", paused_by="stop")["why"])[0], "stop")
        self.assertIn("L2 no lo libera", self.feed("PAUSED", "stop_latched", paused_by="stop")["why"][0]["text"])
        w = self.feed("HELD", "deadman_released", hold="deadman_released")["why"]
        self.assertEqual(codes(w), ["deadman"])
        self.assertIn("L2", w[0]["text"])
        w = self.feed("PAUSED", "route_manager_inactive", paused_by="joystick")["why"]
        self.assertEqual(codes(w), ["paused_joy"])
        self.assertIn("vuelve a pulsar L2", w[0]["text"])
        self.assertEqual(codes(self.feed("PAUSED", "route_manager_inactive", paused_by="request")["why"]), ["paused"])
        w = self.feed("STOPPED_LOCALIZATION", "localization_lost", loc="LOST")["why"]
        self.assertEqual([x["level"] for x in w][:2], ["bad", "bad"])
        self.assertIn("loc_lost", codes(w))
        self.assertIn("blocked", codes(self.feed("BLOCKED", blockage={"dist_m": 2.0})["why"]))
        self.assertIn("near", codes(self.feed(unexpected_obstacle_m=1.5, speed_limit=0.3)["why"]))
        self.clock.t += 5.0                                                  # everything stale
        live = self.m.live()
        self.assertTrue(live["loc"]["stale"])
        self.assertIsNone(live["pose"])
        self.assertIn("nav_off", codes(live["why"]))

    def test_events_trail_snapshot(self):
        self.feed()
        self.feed("PAUSED", "stop_latched", paused_by="stop")
        ev = [e["text"] for e in self.m.events.last()]
        self.assertTrue(any("STOP ACTIVADO" in e for e in ev))
        t = Trail(step_m=0.5)
        self.assertTrue(t.add((0, 0), (1.0, 2.0)))
        self.assertFalse(t.add((0.2, 0), (1.0, 2.0)))
        t.add((1.0, 0), (1.1, 2.0))
        t.add((100.0, 0), (1.2, 2.0))                                       # a jump: the line is broken
        self.assertEqual(t.new_points(), [[1.0, 2.0], [1.1, 2.0], None, [1.2, 2.0]])
        self.assertEqual(t.new_points(), [])
        snap = self.m.snapshot()
        json.dumps(clean(snap), allow_nan=False)
        self.assertEqual(clean({"a": [float("nan"), 1.0, float("-inf")]}), {"a": [None, 1.0, None]})
        self.assertEqual(self.m.health_payload()["fastlio_restarts"], 2)

    def test_explain_without_nav(self):
        w = explain(0.0, {"loc": {"status": "OK", "age": 0.1}, "mission": {}, "gate": {}, "joy": {}, "speed": {},
                          "nav_running": False})
        self.assertEqual(codes(w), ["nav_off"])

    def test_card_states(self):
        """The action card: the next step for each live state, with the right main action, in Spanish."""
        def key(**kw):
            c = self.feed(**kw)["card"]
            return c["key"], (c["primary"] or {}).get("action"), c["urgent"]
        self.assertEqual(key(), ("following", "pause", False))
        self.assertEqual(key(state="IDLE", reason="route_manager_inactive"), ("idle", None, False))
        self.assertEqual(key(state="PAUSED", reason="stop_latched", paused_by="stop"), ("stop", "resume", True))
        self.assertEqual(key(state="HELD", reason="deadman_released", hold="deadman_released"), ("deadman", None, True))
        self.assertIn("Mantén pulsado L2", self.feed(state="HELD", reason="deadman_released",
                                                     hold="deadman_released")["card"]["title"])
        self.assertEqual(key(state="PAUSED", reason="route_manager_inactive", paused_by="joystick"),
                         ("paused_joy", "resume", False))
        self.assertEqual(key(state="PAUSED", reason="route_manager_inactive", paused_by="request"),
                         ("paused", "resume", False))
        self.assertEqual(key(state="STOPPED_LOCALIZATION", reason="localization_lost", loc="LOST"),
                         ("loc_lost", "relocalize", True))
        self.assertEqual(key(state="BLOCKED", blockage={"dist_m": 2.0})[0], "blocked")
        self.assertEqual(key(state="BLOCKED", stuck=True)[0], "stuck")
        self.assertEqual(key(state="SUCCEEDED", code="goal_reached")[0], "done")
        # parking (nav_bringup.parking): the maneuvers and how they ended
        self.assertEqual(key(state="PARKING", parking={"spot": "Laboratorio ARVC"}), ("parking", "pause", False))
        self.assertIn("Aparcando en «Laboratorio ARVC»", self.feed(state="PARKING", parking={"spot": "Laboratorio ARVC"})[
            "card"]["title"])
        self.assertEqual(key(state="LEAVING")[0], "leaving")
        self.assertEqual(self.feed(state="SUCCEEDED", code="parked")["card"]["title"], "Ruta completada y aparcado")
        c = self.feed(state="SUCCEEDED", code="goal_reached_no_park", park_note="something in the way (3 cells)")["card"]
        self.assertIn("algo en medio", c["lines"][0]["text"])
        c = self.feed(state="FAILED", code="leave_failed", park_note="localization not precise enough (12 cm)")["card"]
        self.assertIn("No pudo salir del aparcamiento: localización poco precisa", c["title"])
        c = self.feed(state="FAILED", code="blocked")["card"]
        self.assertEqual((c["key"], c["title"]),
                         ("failed", "Ruta fallida: camino bloqueado y sin alternativa por la zona conocida"))
        c = self.feed(state="REFUSED", code="no_route", error={"kind": "snap", "point": 0, "dist_m": 23.0})["card"]
        self.assertIn("el robot está a 23 m", c["title"])
        # dry run while following: said in the card
        self.feed()
        self.m.on_gate({"reason": "ok", "limit": 0.5, "armed": False, "stop": {"latched": False}})
        self.assertIn("EN SECO", " ".join(x["text"] for x in self.m.live()["card"]["lines"]))
        # navigation not running: start it if the GUI controls the modes, else say how
        s = {"loc": {"status": "OK", "age": 0.1}, "mission": {}, "gate": {}, "joy": {}, "nav_running": False,
             "deadman_label": "L2"}
        c = card(s, {"backend": "process", "running": True, "mode": "localize"})
        self.assertEqual((c["key"], c["primary"]["action"], c["urgent"]), ("nav_off", "start_nav", False))     # (a point can be marked)
        self.assertIn("se localiza en el mapa", c["text"])
        self.assertIsNone(card(s, {"backend": "none"})["primary"])
        # takeover in progress
        self.m.on_joy_cmd()
        self.assertEqual(self.m.live()["card"]["key"], "override")

    def test_spanish_only(self):
        """No English status words in the operator texts (why list and card) for any state."""
        english = ("FOLLOWING", "DETOUR", "BLOCKED", "PAUSED", "HELD", "OVERRIDE", "REFUSED", "no route",
                   "no progress", "goal reached", "dry run", "route blocked", "from the graph", "paused by",
                   "localization", "deadman_released", "joystick in use")
        states = [dict(), dict(state="PAUSED", reason="stop_latched", paused_by="stop"),
                  dict(state="HELD", reason="deadman_released", hold="deadman_released"),
                  dict(state="HELD", reason="obstacle_layer_stale", hold="obstacle_layer_stale"),
                  dict(state="PAUSED", paused_by="offroute", message="robot 5.0 m off the route and no way back"),
                  dict(state="BLOCKED", stuck=True, message="no progress for 30 s at 12.0 m"),
                  dict(state="STOPPED_LOCALIZATION", loc="LOST", message="localization LOST"),
                  dict(state="FAILED", message="route blocked and no alternative (edge 3, 3 re-routes)",
                       code="blocked"),
                  dict(state="REFUSED", message="no route: waypoint 2 is 61.1 m from the graph (max 15.0)",
                       code="no_route")]
        for kw in states:
            live = self.feed(**kw)
            texts = [w["text"] for w in live["why"]] + [live["card"]["title"], live["card"]["text"]] + \
                [x["text"] for x in live["card"]["lines"]]
            for t in texts:
                for e in english:
                    self.assertNotIn(e, t, (kw, t))


class TestV3(unittest.TestCase):
    """v3 (2026-12-02): the Husky's /status, blocked / no-alternative / final-turn cards, control ownership, doors."""

    def setUp(self):
        self.clock = Clock()
        self.m = NavModel(ENU, "vTEST", clock=self.clock, deadman_label="L2")

    def test_husky_status(self):
        d = {"battery_voltage": 27.07, "charge_estimate": 1.0, "left_driver_temp": 30.4, "right_driver_temp": 30.2,
             "left_motor_temp": 20.2, "right_motor_temp": 19.1, "capacity_estimate": 480, "uptime": 5356296}
        raw = HK.serialize(d, seq=7, stamp=1796053223.5, frame_id="base_link")
        q = HK.parse(raw)
        self.assertAlmostEqual(q["battery_voltage"], 27.07)
        self.assertEqual((q["capacity_estimate"], q["uptime"], q["e_stop"]), (480, 5356296, False))
        self.assertAlmostEqual(q["stamp"], 1796053223.5, places=3)
        sm = HK.summary(q)
        self.assertEqual((sm["battery"], sm["level"], sm["faults"]), ("ok", "ok", []))
        self.assertEqual(HK.summary(dict(q, battery_voltage=23.9))["battery"], "warn")      # 24 V lead-acid: low
        self.assertEqual(HK.summary(dict(q, battery_voltage=23.0))["battery"], "bad")
        self.assertEqual(HK.summary(dict(q, charge_estimate=0.25))["battery"], "warn")     # husky_base LOWPOWER_WARN
        self.assertEqual(HK.summary(dict(q, charge_estimate=0.15))["battery"], "bad")
        e = HK.summary(dict(q, e_stop=True, left_motor_temp=70.0))
        self.assertEqual((e["e_stop"], e["level"], e["temp"]), (True, "bad", "warn"))
        self.assertIn("seta de emergencia pulsada", [f["text"] for f in e["faults"]])
        if HK.HuskyStatusMsg is not None:                     # the simulator's publisher
            import io as _io
            b = _io.BytesIO()
            HK.HuskyStatusMsg(dict(d, e_stop=True), 1, 10.0).serialize(b)
            self.assertTrue(HK.parse(b.getvalue())["e_stop"])
            self.assertEqual(HK.HuskyStatusMsg._md5sum, "fd724379c53d89ec4629be3b235dc10d")

    def feed(self, state="FOLLOWING", husky=None, **mi):
        m = self.m
        m.on_loc_status("OK", [("sigma_xy", "0.05")])
        m.on_mission(dict({"state": state, "message": "", "speed_limit": 0.5, "progress_m": 10.0, "length_m": 100.0},
                          **mi))
        m.on_gate({"reason": "ok", "limit": 0.5, "armed": True, "stop": {"latched": False},
                   "deadman": {"configured": True, "held": True, "presses": 1}})
        m.on_pose(10.0, 5.0, 0.3)
        if husky is not None:
            m.on_husky(dict({"battery_voltage": 26.0, "charge_estimate": 0.8}, **husky))
        return m.live()

    def test_cards_v3(self):
        c = self.feed(husky={"e_stop": True})["card"]
        self.assertEqual((c["key"], c["urgent"], (c["primary"] or {}).get("action")), ("hw_stop", True, "pause"))
        self.assertEqual(c["title"], "Seta de emergencia pulsada")
        self.assertIn("hw_estop", codes(self.m.live()["why"]))
        c = self.feed(state="IDLE", husky={"e_stop": True})["card"]
        self.assertEqual((c["key"], c["urgent"]), ("hw_stop_idle", False))     # does not block preparing routes
        c = self.feed(state="IDLE", husky={"e_stop": False, "battery_voltage": 23.0})["card"]
        self.assertEqual(c["key"], "idle")
        self.assertIn("Batería crítica", c["lines"][-1]["text"])
        self.assertNotIn("%", c["lines"][-1]["text"])                          # the Husky's % says nothing (D13)
        self.assertEqual(self.m.live()["husky"]["battery"], "bad")
        ev = [e["text"] for e in self.m.events.last(20)]
        self.assertTrue(any("Seta de emergencia soltada" in t for t in ev), ev)
        c = self.feed(state="BLOCKED", blockage={"dist_m": 2.0}, reroute_in_s=7.2)["card"]
        self.assertEqual(c["title"], "Bloqueado a 2 m: busco otra ruta en 8 s")
        c = self.feed(state="BLOCKED", no_alternative="blocked")["card"]
        self.assertEqual((c["key"], c["title"]), ("no_alt", "Sin alternativa: toma el mando o cancela"))
        self.assertEqual(c["secondary"][-1]["action"], "cancel")
        c = self.feed(state="ALIGNING", final_yaw_deg=90.0)["card"]
        self.assertEqual((c["key"], c["primary"]["action"]), ("aligning", "pause"))
        c = self.feed(state="SUCCEEDED", code="goal_reached_no_turn")["card"]
        self.assertIn("Rumbo final no aplicado", c["lines"][0]["text"])

    def test_cards_narrow_doors_incident(self):
        """Narrow-passage mode, doors (waiting / operator asked / crossing) and «Guardar incidencia» (nav2)."""
        c = self.feed(narrow=True, narrow_gap_m=0.18, speed_limit=0.2)["card"]
        self.assertEqual((c["key"], c["title"], c["primary"]["action"]), ("narrow", "Modo estrecho", "pause"))
        self.assertIn("holgura 0.18 m", c["lines"][0]["text"])
        self.assertIn("narrow", codes(self.m.live()["why"]))
        c = self.feed(state="BLOCKED", block_narrow=True, narrow=True, blockage={"dist_m": 3.0}, reroute_in_s=6.0)["card"]
        self.assertEqual(c["key"], "narrow_blocked")
        self.assertEqual(c["title"], "Modo estrecho: paso bloqueado a 3 m")
        self.assertIn("incident", [a["action"] for a in c["secondary"]])
        door = {"name": "Entrada Valverde", "type": "auto", "glass": False, "phase": "wait", "dist_m": 1.2,
                "waited_s": 4.0, "timeout": False, "needs_confirm": False, "seen_open": False}
        c = self.feed(state="DOOR_WAIT", door=door)["card"]
        self.assertEqual((c["key"], c["title"]), ("door_wait", "Esperando la puerta «Entrada Valverde»"))
        self.assertIn("automática", c["text"])
        self.assertIn("door_confirm", [a["action"] for a in c["secondary"]])
        self.assertIn("door_wait", codes(self.m.live()["why"]))
        c = self.feed(state="DOOR_WAIT", door=dict(door, timeout=True, waited_s=31.0))["card"]
        self.assertEqual((c["key"], c["primary"]["action"], c["urgent"]), ("door_ask", "door_confirm", True))
        self.assertEqual(c["title"], "La puerta «Entrada Valverde» no se abre")
        c = self.feed(state="DOOR_WAIT", door=dict(door, type="manual", glass=True, needs_confirm=True))["card"]
        self.assertEqual(c["key"], "door_ask")
        self.assertIn("Acristalada", c["lines"][0]["text"])
        c = self.feed(state="DOOR_CROSSING", door=dict(door, phase="cross"), speed_limit=0.2)["card"]
        self.assertEqual((c["key"], c["primary"]["action"]), ("door_cross", "pause"))
        self.assertEqual(self.m.live()["mission"]["door"]["name"], "Entrada Valverde")
        c = self.feed(state="FOLLOWING", door=dict(door, phase="approach", dist_m=3.2))["card"]
        self.assertIn("Puerta «Entrada Valverde» a 3 m", " ".join(x["text"] for x in c["lines"]))
        c = self.feed(state="FAILED", code="blocked")["card"]
        self.assertEqual(c["secondary"][-1]["action"], "incident")
        c = self.feed(state="FAILED", code="internal_error")["card"]
        self.assertIn("error interno del gestor de rutas", c["title"])
        # a re-route much longer than what was left waits for the operator (mission reroute_max_*)
        c = self.feed(state="BLOCKED", no_alternative="long_reroute", code="long_reroute", blockage={"dist_m": 2.0},
                      long_reroute={"length_m": 1074.0, "remaining_m": 104.0, "cap_m": 312.0, "edge": 160})["card"]
        self.assertEqual((c["key"], c["title"], c["primary"]["action"], c["urgent"]),
                         ("long_reroute", "Rodeo muy largo (1074 m): ¿aceptar?", "accept_reroute", True))
        self.assertIn("quedaban 104 m", c["text"])
        self.assertEqual([a["action"] for a in c["secondary"]], ["pause", "incident", "cancel"])
        self.assertIn("long_reroute", codes(self.m.live()["why"]))
        self.assertEqual(self.m.live()["mission"]["long_reroute"]["length_m"], 1074.0)
        # stopped before a narrow place (mission min_free_width_m): the preview's words, the joystick takes it past
        q = {"kind": "narrow_place", "width_m": 0.85, "need_m": 0.95, "s_m": 80.2, "s1_m": 81.0, "at": None}
        c = self.feed(state="BLOCKED", no_alternative="narrow_place", code="narrow_place", progress_m=78.5, length_m=117.0,
                      remaining_m=38.5, narrow_place=q)["card"]
        self.assertEqual((c["key"], c["title"], c["primary"], c["urgent"]),
                         ("narrow_place", "Paso estrecho de 0.85 m a 80 m: crúzalo con el mando", None, True))
        self.assertEqual([a["action"] for a in c["secondary"]], ["pause", "cancel"])
        self.assertIn("narrow_place", codes(self.m.live()["why"]))
        c = self.feed(state="BLOCKED", no_alternative="narrow_place", progress_m=115.3, length_m=117.0, remaining_m=1.7,
                      narrow_place=dict(q, s_m=111.0, s1_m=117.0, at="goal"))["card"]
        self.assertEqual((c["title"], c["primary"]["action"]),
                         ("Paso estrecho de 0.85 m a 111 m (6 m de largo): crúzalo con el mando", "finish"))
        # a place the robot measures before entering (mission fine_min_width_m): it says so
        c = self.feed(state="BLOCKED", no_alternative="narrow_place", code="narrow_place", progress_m=78.5, length_m=117.0,
                      remaining_m=38.5, narrow_place=dict(q, measure_m=0.8))["card"]
        self.assertEqual(c["title"], "Paso estrecho de 0.85 m a 80 m: lo mide antes de entrar (necesita 0.80 m); si no "
                                     "cabe, crúzalo con el mando")

    def test_control_lease(self):
        L = ControlLease(timeout_s=100.0, grace_s=10.0)
        self.assertEqual(L.check("", "script", 0.0), (True, None))           # no token: not subject to it
        L.connect("sidA", "A", 0.0)
        L.connect("sidB", "B", 0.0)
        self.assertEqual(L.check("A", "móvil", 1.0), (True, "móvil"))        # free: the first command takes it
        self.assertEqual(L.check("B", "portátil", 2.0), (False, "móvil"))
        st = L.state(2.0, "A")
        self.assertEqual((st["owner"], st["mine"], st["free"]), ("móvil", True, False))
        self.assertFalse(L.state(2.0, "B")["mine"])
        prev = L.take("B", "portátil", 3.0)                                   # «Tomar el control»
        self.assertEqual(prev["token"], "A")
        self.assertEqual(L.sids_of("A"), ["sidA"])
        self.assertEqual(L.check("A", "móvil", 4.0), (False, "portátil"))
        L.disconnect("sidB", 5.0)                                            # reload: same token, back in time
        L.connect("sidB2", "B", 8.0)
        self.assertTrue(L.check("B", "portátil", 9.0)[0])
        L.disconnect("sidB2", 10.0)                                          # gone for longer than grace_s
        self.assertTrue(L.state(25.0)["free"])
        self.assertTrue(L.check("A", "móvil", 25.0)[0])
        self.assertTrue(L.touch("A", 120.0))                                  # activity keeps it
        self.assertFalse(L.state(200.0)["free"])
        self.assertTrue(L.state(221.0)["free"])                               # inactive for timeout_s
        self.assertTrue(L.check("A", "móvil", 222.0)[0])
        self.assertTrue(L.release("A", 223.0))
        self.assertTrue(L.state(223.0)["free"])

    def test_doors(self):
        self.assertIsNone(door_warning(1.6))
        w = door_warning(0.72)                                                 # «Entrada Valverde» (2026-12-02)
        self.assertIn("¿Has marcado bien los lados?", w)
        self.assertIn("0.72 m", w)
        tmp = tempfile.mkdtemp()
        try:
            root = os.path.join(tmp, "maps")
            os.makedirs(os.path.join(root, "v0001"))
            st = PoiStore(os.path.join(root, "annotations", "pois.json"), root, "v0001", ENU, seeds=[])
            d = st.save({"name": "Puerta Quorum", "kind": "puerta", "door": "auto", "glass": True, "lat": 38.2767,
                         "lon": -0.6902, "width_m": 0.72, "heading_deg": 14.0})
            self.assertEqual((d["door"], d["glass"]), ("auto", True))
            self.assertIn("lados", d["warn"])
            d2 = st.save({"id": d["id"], "name": "Puerta Quorum", "kind": "puerta", "door": "manual", "lat": 38.2767,
                          "lon": -0.6902, "width_m": 1.5})
            self.assertEqual(d2["door"], "manual")
            self.assertNotIn("glass", d2)
            self.assertNotIn("warn", d2)
            with self.assertRaises(ValueError):
                st.save({"name": "x", "kind": "puerta", "door": "giratoria", "lat": 38.27, "lon": -0.69})
            with self.assertRaises(ValueError):                          # narrow places are computed, not marked by hand
                st.save({"name": "x", "kind": "estrecho", "lat": 38.27, "lon": -0.69})
            # the route manager reads the same file: the doors (nav_bringup.path_shape.load_features)
            from nav_bringup import path_shape as PS
            doors = PS.load_features(os.path.join(root, "annotations", "pois.json"), os.path.join(root, "v0001"), ENU, "v0001")
            self.assertEqual([q["name"] for q in doors], ["Puerta Quorum"])
        finally:
            shutil.rmtree(tmp)


class TestRefRoutes(unittest.TestCase):
    def test_reference_routes(self):
        """Reference routes: drawn only; legs (kind leg) preferred over the whole route; bad input refused."""
        tmp = tempfile.mkdtemp()
        try:
            st = RefRoutes(os.path.join(tmp, "reference_routes"))
            self.assertEqual(st.list(), [])
            line = [[-0.6900, 38.2760], [-0.6890, 38.2760]]                       # ~87 m east
            gj = {"type": "FeatureCollection", "features": [
                {"type": "Feature", "properties": {"kind": "route"}, "geometry": {"type": "LineString", "coordinates": line}},
                {"type": "Feature", "properties": {"kind": "leg", "name": "ida"}, "geometry": {"type": "LineString", "coordinates": line}},
                {"type": "Feature", "properties": {"kind": "leg", "name": "vuelta"}, "geometry": {"type": "LineString", "coordinates": line[::-1]}},
                {"type": "Feature", "properties": {"name": "inicio"}, "geometry": {"type": "Point", "coordinates": line[0]}}]}
            r = st.save("Ruta del viernes", gj)
            self.assertEqual((r["legs"], r["points"]), (2, 1))
            self.assertAlmostEqual(r["length_m"], 175.0, delta=3.0)
            self.assertEqual([x["name"] for x in st.list()], ["Ruta del viernes"])
            self.assertEqual(len(st.load("Ruta del viernes")["features"]), 4)
            self.assertEqual(normalize({"type": "LineString", "coordinates": line})["features"][0]["geometry"]["type"],
                             "LineString")
            for bad in ({"type": "Point", "coordinates": [0, 0]}, {"type": "LineString", "coordinates": [[500, 38], [1, 2]]},
                        "no json", [1, 2]):
                with self.assertRaises((ValueError, TypeError)):
                    normalize(bad)
            with self.assertRaises(ValueError):
                st.save("  ", gj)
            self.assertTrue(st.delete("Ruta del viernes"))
            self.assertEqual(st.list(), [])
        finally:
            shutil.rmtree(tmp)


def line_graph():
    """A path graph along y = 0: x 0..100 driven, x 100..200 inferred (map frame of ENU)."""
    def pts(a, b):
        x = np.linspace(a, b, 101)
        return np.c_[x, np.zeros_like(x), np.zeros_like(x)]
    return {"nodes": [{"id": 0, "x": 0.0, "y": 0.0}, {"id": 1, "x": 100.0, "y": 0.0}, {"id": 2, "x": 200.0, "y": 0.0}],
            "edges": [{"id": 1, "u": 0, "v": 1, "points": pts(0, 100), "driven": True, "length_m": 100.0,
                       "width_p10_m": 3.0},
                      {"id": 2, "u": 1, "v": 2, "points": pts(100, 200), "driven": False, "length_m": 100.0,
                       "width_p10_m": 3.0, "width_min_m": 2.0}]}


class TestDestinations(unittest.TestCase):
    """Clicked points snapped with the route planner's own rule; adjusted / refused points named in Spanish."""

    def setUp(self):
        from nav_bringup.route_core import GraphRouter
        self.router = GraphRouter(line_graph())
        self.d = Destinations(self.router, ENU, max_m=100.0)

    def ll(self, x, y):
        lat, lon, _ = ENU.to_geodetic(np.array([[x, y, 0.0]]))
        return [float(lat[0]), float(lon[0])]

    def test_snap_levels(self):
        s = self.d.snap(*self.ll(50.0, 10.0))
        self.assertEqual((s["level"], s["edge"], s["driven"]), ("ok", 1, True))
        self.assertAlmostEqual(s["dist_m"], 10.0, delta=0.1)
        x, y = ENU.to_enu(np.array([s["lat"]]), np.array([s["lon"]]), np.array([ENU.h0]))[0][:2]
        self.assertAlmostEqual(y, 0.0, delta=0.02)                          # on the edge
        self.assertEqual(self.d.snap(*self.ll(50.0, 61.0))["level"], "adjusted")
        self.assertEqual(self.d.snap(*self.ll(50.0, 150.0))["level"], "far")
        self.assertAlmostEqual(self.d.snap(*self.ll(150.0, 20.0))["dist_m"], math.hypot(50, 20), delta=0.1)
        s = self.d.snap(*self.ll(150.0, 20.0), allow_inferred=True)          # the inferred edge only with the option
        self.assertEqual((s["edge"], s["driven"]), (2, False))
        self.assertAlmostEqual(s["dist_m"], 20.0, delta=0.1)

    def test_prepare(self):
        req = {"waypoints": [self.ll(20.0, 3.0), self.ll(60.0, 61.0)], "allow_inferred": False}
        p = self.d.prepare(req, (10.0, 2.0))
        self.assertTrue(p["ok"], p)
        self.assertEqual([q["level"] for q in p["points"]], ["ok", "adjusted"])
        self.assertEqual(p["notes"][0]["point"], 1)
        self.assertIn("Parada 2: la marcaste a 61 m de la zona conocida; se ajusta al punto más cercano",
                      p["notes"][0]["text"])
        self.assertNotIn("labels", p["request"])
        wp = p["request"]["waypoints"][1]
        self.assertAlmostEqual(self.router.snap(self.d.xy(*wp), False)["dist_m"], 0.0, delta=0.05)   # on the graph
        p = self.d.prepare({"waypoints": [self.ll(60.0, 140.0)], "labels": ["Quorum V"], "kinds": ["building"]},
                           (10.0, 2.0))
        self.assertEqual((p["ok"], p["code"], p["point"]), (False, "point_far", 0))
        self.assertTrue(p["message"].startswith("Quorum V: está a 140 m"), p["message"])
        p = self.d.prepare({"waypoints": [self.ll(60.0, 1.0)]}, (40.0, 30.0))
        self.assertEqual(p["code"], "robot_far")
        self.assertTrue(p["message"].startswith("El robot está a 30 m"), p["message"])
        self.assertEqual(self.d.prepare({"waypoints": [self.ll(60.0, 1.0)]}, None)["code"], "no_pose")
        p = self.d.prepare({"edge_ids": [1], "map_version": "v"}, (10.0, 1.0))        # saved route: robot checked
        self.assertTrue(p["ok"])
        self.assertEqual(p["points"], [])
        self.assertIn("Parada 2 está a 61 m", planner_failure({"error": {"kind": "snap", "point": 2, "dist_m": 61.0}},
                                                               2))
        self.assertIn("planificador", planner_failure({"message": "boom"}))

    def test_perimeter_is_a_limit(self):
        """A destination outside the campus perimeter is refused although known ground is next to it, and so is a robot
        driven outside; inside nothing changes."""
        ring = np.array([(-10.0, -30.0), (50.0, -30.0), (50.0, 30.0), (-10.0, 30.0)])
        d = Destinations(self.router, self.d.enu, perimeter=[ring])
        self.assertTrue(d.prepare({"waypoints": [self.ll(40.0, 3.0)]}, (10.0, 2.0))["ok"])
        p = d.prepare({"waypoints": [self.ll(40.0, 3.0), self.ll(52.0, 1.0)]}, (10.0, 2.0))
        self.assertEqual((p["ok"], p["code"], p["point"]), (False, "point_outside", 1))
        self.assertIn("fuera del límite de la universidad", p["message"])
        p = d.prepare({"waypoints": [self.ll(40.0, 3.0)]}, (55.0, 1.0))
        self.assertEqual((p["ok"], p["code"]), (False, "robot_outside"))
        self.assertTrue(self.d.prepare({"waypoints": [self.ll(52.0, 1.0)]}, (55.0, 1.0))["ok"])      # a map without it

    def test_on_the_confidence_map(self):
        """With the planner of the confidence map: a point on known ground stays where it is, ground only seen needs the
        option, and a robot behind ground the map does not let it drive is refused before planning."""
        from nav_bringup.grid_router import GridRouter
        from umh_map_builder.elevation import GridSpec
        conf = np.zeros((60, 200), np.uint8)                        # 40 x 12 m: known x 0..20, seen x 20..40, y 4..8
        conf[20:40, :100], conf[20:40, 100:] = 100, 40
        kind = np.where(conf == 100, 1, np.where(conf == 40, 3, 0)).astype(np.uint8)
        full = np.full(conf.shape, 20, np.uint8)
        d = Destinations(GridRouter(GridSpec(0.0, 0.0, 0.2, 200, 60), conf, kind, full, full), ENU, max_m=100.0)
        s = d.snap(*self.ll(10.0, 6.5))
        self.assertEqual((s["level"], s["dist_m"], s["edge"], s["driven"]), ("ok", 0.0, None, True))
        self.assertAlmostEqual(d.snap(*self.ll(30.0, 6.0))["dist_m"], 10.0, delta=0.2)
        s = d.snap(*self.ll(30.0, 6.0), allow_inferred=True)
        self.assertEqual((s["dist_m"], s["driven"]), (0.0, False))
        go = {"waypoints": [self.ll(10.0, 6.0)]}
        self.assertTrue(d.prepare(go, (5.0, 3.5))["ok"])
        p = d.prepare(go, (5.0, 1.0))
        self.assertEqual((p["ok"], p["code"]), (False, "robot_blocked"))
        self.assertIn("no deja pasar", p["message"])


class TestPoisAndLog(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp)

    def test_pois(self):
        from umh_map_builder import annotations as AN
        root = os.path.join(self.tmp, "maps")
        os.makedirs(os.path.join(root, "v0001", "trajectories"))
        with open(os.path.join(root, "v0001", "trajectories", "s1.tum"), "w") as f:
            for k in range(50):
                f.write("%.1f %.2f 0 0 0 0 0 1\n" % (1000 + k, 2.0 * k))
        path = os.path.join(root, "annotations", "pois.json")
        st = PoiStore(path, root, "v0001", ENU, host="robot")
        pois = st.list()
        self.assertEqual(sorted(p["id"] for p in pois), ["lab_arvc"])                             # seeded once
        lab = [p for p in pois if p["id"] == "lab_arvc"][0]
        self.assertEqual((lab["kind"], lab["placed"]), ("home", "latlon"))     # marked on v0002 (absent here)
        lx, ly = st._xy(lab["lat"], lab["lon"])                                  # x / y from its lat / lon here
        self.assertEqual((lab["x"], lab["y"]), (round(lx, 3), round(ly, 3)))
        lat, lon, _ = ENU.to_geodetic(np.array([[30.0, 4.0, 0.0]]))
        d = st.save({"name": "Puerta automática", "kind": "puerta", "lat": float(lat[0]), "lon": float(lon[0]),
                     "width_m": 1.8, "heading_deg": 0.0, "ends": [[float(lat[0]), float(lon[0]) - 1e-5],
                                                                   [float(lat[0]), float(lon[0]) + 1e-5]]}, "10.0.0.2")
        self.assertEqual(d["placed"], "same")
        doc = AN.load(path)
        raw = [p for p in doc["pois"] if p["id"] == d["id"]][0]
        self.assertEqual((raw["map_version"], raw["width_m"], raw["created_by"]), ("v0001", 1.8, "robot (10.0.0.2)"))
        self.assertEqual(raw["anchors"][0]["session"], "s1")
        self.assertAlmostEqual(raw["x"], 30.0, delta=0.01)
        d2 = st.save({"id": d["id"], "name": "Puerta automática Quorum", "kind": "puerta", "lat": raw["lat"],
                      "lon": raw["lon"]}, "10.0.0.3")
        self.assertEqual(d2["id"], d["id"])                                    # an edit keeps the id
        self.assertNotIn("ends", d2)
        # another map version that moved this area 2 m north: the point follows its keyframe
        os.makedirs(os.path.join(root, "v0002", "trajectories"))
        with open(os.path.join(root, "v0002", "trajectories", "s1.tum"), "w") as f:
            for k in range(50):
                f.write("%.1f %.2f 2.0 0 0 0 0 1\n" % (1000 + k, 2.0 * k))
        st2 = PoiStore(path, root, "v0002", ENU)
        q = [p for p in st2.list() if p["id"] == d["id"]][0]
        self.assertEqual(q["placed"], "keyframes")
        self.assertAlmostEqual(q["shift_m"], 2.0, delta=0.05)
        self.assertAlmostEqual(q["x"], 30.0, delta=0.05)                       # x / y in this version's frame too
        self.assertAlmostEqual(q["y"], 6.0, delta=0.05)

        # the lab is a parking spot: an edit from the form (no heading field) keeps its parked heading
        e = st.save({"id": "lab_arvc", "name": "Laboratorio ARVC", "kind": "home", "lat": lab["lat"], "lon": lab["lon"],
                     "note": "nota nueva"}, "pc")
        self.assertEqual((e["yaw_deg"], e["note"]), (13.0, "nota nueva"))
        e = st.save({"id": "lab_arvc", "name": "Laboratorio ARVC", "kind": "home", "lat": lab["lat"], "lon": lab["lon"],
                     "yaw_deg": 20.0}, "pc")
        self.assertEqual(e["yaw_deg"], 20.0)
        o = st.save({"name": "Muelle", "kind": "aparcamiento", "lat": lab["lat"], "lon": lab["lon"], "yaw_deg": 5}, "pc")
        self.assertEqual(o["kind"], "aparcamiento")
        self.assertTrue(st.delete("lab_arvc", "pc"))
        self.assertNotIn("lab_arvc", [p["id"] for p in st.list()])
        self.assertTrue([p for p in AN.load(path)["pois"] if p["id"] == "lab_arvc"][0]["deleted"])   # tombstone
        with self.assertRaises(ValueError):
            st.save({"name": "x", "kind": "nope", "lat": 0, "lon": 0})
        o = st.save({"name": "Bolardo", "kind": "obstaculo", "lat": float(lat[0]), "lon": float(lon[0])}, "pc")
        self.assertEqual(o["kind"], "obstaculo")                             # «Marcar → Obstáculo» (Operación)

    def test_api_log(self):
        path = os.path.join(self.tmp, "logs", "nav_gui_api.jsonl")
        log = ApiLog(path, max_bytes=2000, backups=2)
        for k in range(40):
            log.add({"endpoint": "/api/plan", "body": summarize_body({"route_geojson": "x" * 5000, "k": k}),
                     "response": summarize_response({"success": False, "message": "m", "code": "point_far",
                                                     "route": {"big": 1}, "points": [{"label": "Destino",
                                                                                      "dist_m": 140.0}]})})
        self.assertTrue(os.path.exists(path + ".1") and os.path.exists(path + ".2"))
        self.assertFalse(os.path.exists(path + ".3"))
        self.assertLessEqual(os.path.getsize(path), 2000)
        last = json.loads(log.last(1)[0])
        self.assertEqual(last["body"]["route_geojson"], "<5000 chars>")
        self.assertNotIn("route", last["response"])
        self.assertEqual(last["response"]["points"][0]["dist_m"], 140.0)


class TestLivemap(unittest.TestCase):
    def test_window_rotation_and_unexpected(self):
        # live grid in an odom frame rotated 90 deg and shifted from the map; a person and a wall in it
        g = GridSpec(-12.0, -12.0, 0.2, 120, 120)
        data = np.zeros(g.shape, np.int8)
        data[:, :20] = -1
        X, Y = g.centers()
        data[np.hypot(X - 3.0, Y - 0.0) < 0.3] = 100                         # person, 3 m along odom x
        data[(np.abs(X + 5.0) < 0.15) & (np.abs(Y) < 4)] = 100               # a wall the static map knows
        T = np.eye(4)
        T[:2, :2] = [[0, -1], [1, 0]]
        T[0, 3], T[1, 3] = 50.0, 20.0
        wall_map = (50.0, 20.0 - 5.0)                                        # odom (-5, 0) in the map
        sg = GridSpec(30.0, 0.0, 0.2, 200, 200)
        mask = np.zeros(sg.shape, bool)
        i, j, _ = sg.index(np.array([wall_map]))
        mask[j[0] - 25:j[0] + 25, i[0] - 5:i[0] + 5] = True
        idx, (x0, y0), counts = livemap.occupancy_window(g, data, T, (50.0, 20.0), 24.0, 0.2, (sg, mask))
        self.assertEqual(idx.shape, (120, 120))

        def at(x, y):                                                        # map xy -> pixel (row 0 = north)
            return idx[119 - int((y - y0) / 0.2), int((x - x0) / 0.2)]
        self.assertEqual(at(50.0, 23.0), 3)                                  # the person: odom (3, 0) -> map (50, 23)
        self.assertEqual(at(50.0, 15.0), 2)                                  # the wall: explained by the static map
        self.assertEqual(at(53.0, 20.0), 1)                                  # free
        self.assertGreater(counts["unexpected"], 0)
        pay = livemap.occupancy_payload(g, data, T, (50.0, 20.0), ENU, static=(sg, mask), stamp=1.0)
        from PIL import Image
        im = Image.open(io.BytesIO(pay["png"]))
        self.assertEqual((im.mode, im.size), ("P", (120, 120)))
        self.assertLess(len(pay["png"]), 6000)                               # a few KB per update
        (s, w), (n, e) = pay["bounds"]
        self.assertAlmostEqual((n - s) * 110540, 24.0, delta=0.2)

    def test_lidar(self):
        # a wall 2 m north of the robot (heights 0.2-1.2 m, 5 cm apart) and a low box 1 m east, under a table top
        x = np.arange(-2.0, 2.0, 0.05)
        wall = np.array([[10.025 + a, 22.025, h] for a in x for h in np.arange(0.2, 1.21, 0.1)])   # pixel centres
        box = np.array([[11.025, 20.025, 0.15], [11.025, 20.025, 0.75]])
        idx, (x0, y0) = livemap.lidar_window(np.r_[wall, box], (10.0, 20.0))
        self.assertEqual(idx.shape, (200, 200))

        def at(x, y):
            return idx[199 - int((y - y0) / 0.05), int((x - x0) / 0.05)]
        self.assertEqual(at(10.0, 22.0), 1)                                  # the lowest point of the wall: < 0.3 m
        self.assertEqual(at(11.0, 20.0), 1)                                  # the box under the table, not the top
        self.assertEqual(at(10.0, 20.0), 0)
        self.assertEqual(int((idx > 0).sum()), len(x) + 1)
        tops = livemap.lidar_window(np.array([[10.0, 21.0, 1.0], [10.5, 21.0, 0.7], [11.0, 21.0, 0.4]]), (10.0, 20.0))[0]
        self.assertEqual(sorted(tops[tops > 0].tolist()), [2, 3, 4])
        # drawn: grown by a pixel, the lowest class wins, a dark rim around
        im = livemap.lidar_image(idx)
        self.assertEqual([int(im[199 - (140 + d), 100]) for d in (-3, -2, -1, 0, 1, 2, 3)], [0, 5, 1, 1, 1, 5, 0])
        pay = livemap.lidar_payload(np.r_[wall, box], (10.0, 20.0), ENU, stamp=2.0)
        self.assertLess(len(pay["png"]), 4000)
        from PIL import Image
        self.assertEqual(np.array(Image.open(io.BytesIO(pay["png"]))).tolist(), im.tolist())
        self.assertEqual(pay["n"], len(wall) + 2)
        (s, w), (n, e) = pay["bounds"]
        self.assertAlmostEqual((n - s) * 110540, 10.0, delta=0.1)


class TestRoutes(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp)

    def test_store_and_requests(self):
        st = RouteStore(self.tmp)
        gj = {"type": "FeatureCollection", "features": [{"type": "Feature", "properties": {},
              "geometry": {"type": "LineString", "coordinates": [[-0.69, 38.27], [-0.691, 38.271]]}}]}
        doc = st.save("Plaza → Altabix", [[38.271, -0.691]], gj, [93, 91], "v0002", 135.7, {"allow_inferred": False})
        self.assertEqual(doc["line_lonlat"][0], [-0.69, 38.27])
        self.assertEqual([r["name"] for r in st.list()], ["Plaza → Altabix"])
        # the stops are re-planned from the robot on every version (a whole-edge replay lost the partial end edges)
        req, how = route_request(st.load("Plaza → Altabix"), "v0002")
        self.assertEqual((req["waypoints"], req["start_from_robot"]), ([[38.271, -0.691]], True))
        self.assertNotIn("edge_ids", req)
        self.assertEqual(how, "paradas guardadas, planificadas de nuevo desde el robot")
        req, how = route_request(st.load("Plaza → Altabix"), "v0003")
        self.assertEqual(req["waypoints"], [[38.271, -0.691]])
        self.assertIn("en el mapa v0003 (guardada con el v0002)", how)
        old = dict(doc, waypoints=[])                                       # an old file with only the line
        req, how = route_request(old, "v0003")
        self.assertEqual(json.loads(req["route_geojson"])["geometry"]["coordinates"][1], [-0.691, 38.271])
        self.assertIn("re-ajustada", how)
        with self.assertRaises(ValueError):
            route_request(dict(doc, waypoints=[], line_lonlat=None), "v0003")
        self.assertTrue(st.delete("Plaza → Altabix"))
        with self.assertRaises(ValueError):
            st.save("...", [])


class TestOperatorCards(unittest.TestCase):
    """2026-12-03 GUI round: «Terminar aquí» near the goal, «Parado» while following, door width, clearance text,
    «Volver al lab» on a bad battery, localization quality."""
    def setUp(self):
        self.clock = Clock()
        self.m = NavModel(ENU, "vTEST", clock=self.clock, deadman_label="L2")

    def feed(self, state="FOLLOWING", husky=None, v=0.4, armed=True, **mi):
        """Fresh mission / gate / speed (and /status) messages, then the live state."""
        m = self.m
        m.on_loc_status("OK", [("sigma_xy", "0.05")])
        m.on_mission(dict({"state": state, "message": "", "speed_limit": 0.5, "progress_m": 10.0, "length_m": 100.0},
                          **mi))
        m.on_gate({"reason": "ok", "limit": 0.5, "armed": armed, "stop": {"latched": False},
                   "deadman": {"configured": True, "held": True, "presses": 1}})
        m.on_pose(10.0, 5.0, 0.3)
        m.on_speed(v, 0.0)
        if husky is not None:
            m.on_husky(dict({"battery_voltage": 26.0, "charge_estimate": 0.8}, **husky))
        return m.live()

    def test_detour_and_reverse(self):
        ll = [[38.2764, -0.6897], [38.2765, -0.6898]]
        d = self.feed(state="DETOUR", v=-0.14, detour_latlon=ll)
        self.assertEqual((d["card"]["title"], d["mission"]["detour_latlon"]), ("Rodeando un obstáculo", ll))
        self.assertEqual((d["vitals"]["v"], self.feed(v=0.4)["vitals"]["v"]), (-0.14, 0.4))

    def test_near_goal_finish(self):
        c = self.feed(state="BLOCKED", no_alternative="long_reroute", code="long_reroute", blockage={"dist_m": 0.5},
                      long_reroute={"length_m": 1091.0, "remaining_m": 0.9, "cap_m": 151.0})["card"]
        self.assertEqual((c["key"], c["title"], c["primary"]["action"], c["urgent"]),
                         ("near_goal", "A 0.9 m del destino: ¿terminar aquí?", "finish", True))
        acts = [a["action"] for a in c["secondary"]]
        self.assertEqual(acts[0], "accept_reroute")                          # still possible, not the main action
        self.assertIn("1091 m", c["secondary"][0]["label"])
        self.assertIn("cancel", acts)
        c = self.feed(state="BLOCKED", stuck=True, progress_m=98.5, length_m=100.0)["card"]
        self.assertEqual((c["key"], c["primary"]["action"]), ("near_goal", "finish"))
        self.assertEqual(self.feed(state="BLOCKED", stuck=True, progress_m=50.0)["card"]["key"], "stuck")
        # the route manager's own codes (2026-12-03 follow-up): no re-route for the last 5 m, the goal occupied,
        # arrived 1.5 m short
        c = self.feed(state="BLOCKED", no_alternative="near_goal", code="near_goal", progress_m=96.0)["card"]
        self.assertEqual((c["key"], c["title"], c["primary"]["action"]), ("near_goal", "A 4.0 m del destino: ¿terminar aquí?",
                                                                       "finish"))
        c = self.feed(state="BLOCKED", no_alternative="goal_blocked", code="goal_blocked", progress_m=99.6)["card"]
        self.assertEqual((c["key"], c["primary"]["action"], c["urgent"]), ("goal_blocked", "finish", True))
        self.assertEqual(c["title"], "Algo ocupa el destino (a 0.4 m)")
        c = self.feed(state="SUCCEEDED", code="goal_reached_near")["card"]
        self.assertEqual((c["key"], c["title"]), ("done", "Ruta completada (cerca del destino)"))
        c = self.feed(state="FAILED", code="goal_blocked")["card"]
        self.assertEqual(c["title"], "Ruta fallida: algo ocupa el propio destino (ninguna otra ruta llega)")

    def test_stopped_while_following(self):
        c = self.feed(front_clearance_m=1.0)["card"]
        self.assertEqual(c["title"], "En marcha")
        self.feed(front_clearance_m=1.0, v=0.02)                             # stops (|v| < 0.05)
        self.clock.t += 1.0
        d = self.feed(front_clearance_m=1.0, v=0.02)
        self.assertEqual((d["card"]["title"], d["card"]["level"]), ("En marcha", "ok"))      # braking: not yet «parado»
        self.assertEqual(d["vitals"]["v"], 0.0)                              # no «0.02 m/s» jitter
        self.clock.t += 3.0
        live = self.feed(front_clearance_m=1.0, v=0.02)
        c = live["card"]
        self.assertEqual((c["title"], c["level"]), ("Parado: obstáculo delante", "warn"))
        self.assertTrue(c["text"].startswith("Parado 4 s: obstáculo delante a 1.0 m"), c["text"])
        self.assertEqual(live["still_s"], 4.0)
        c = self.feed(state="DETOUR", v=0.0)["card"]
        self.assertEqual(c["title"], "Rodeando un obstáculo")                # a new state: a new grace period
        self.clock.t += 3.5
        self.assertEqual(self.feed(state="DETOUR", v=0.0)["card"]["title"], "Parado: no avanza")
        self.assertNotIn("Parado", self.feed(state="DETOUR", v=0.0, armed=False)["card"]["title"])   # dry run
        self.assertNotIn("Parado", self.feed(state="DETOUR", v=0.3)["card"]["title"])

    def test_clearance_and_door_width(self):
        for g in (-0.34, 0.0, 0.01):
            self.assertEqual(gap_text(g), " (muy justo: el robot apenas cabe)")
        self.assertEqual(gap_text(0.18), " (holgura 0.18 m a cada lado)")
        self.assertEqual(gap_text(0.9), "")
        c = self.feed(narrow=True, narrow_gap_m=-0.34, speed_limit=0.2)["card"]
        self.assertIn("muy justo", c["lines"][0]["text"])
        self.assertNotIn("-0.34", json.dumps(c))
        self.assertIsNone(door_width_line({"width_m": 1.2}))
        self.assertIsNone(door_width_line({}))
        self.assertEqual(door_width_line({"width_m": 0.72})["text"],
                         "Puerta marcada de 0.72 m; el robot necesita 0.87 m. Puede no pasar: revisa sus lados en el "
                         "mapa (¿mal marcada?).")
        self.assertIn("necesita 0.80 m", door_width_line({"width_m": 0.72, "need_m": 0.8})["text"])
        self.assertIsNotNone(door_width_line({"width_m": 1.0, "need_m": 0.9, "too_narrow": True}))
        door = {"name": "Entrada Valverde", "type": "manual", "glass": True, "phase": "wait", "dist_m": 1.0,
                "waited_s": 2.0, "timeout": False, "needs_confirm": True, "seen_open": False, "width_m": 0.72}
        c = self.feed(state="DOOR_WAIT", door=door)["card"]
        self.assertIn("Puerta marcada de 0.72 m", " ".join(x["text"] for x in c["lines"]))

    def test_battery_lab_and_loc_quality(self):
        c = self.feed(state="IDLE", husky={"e_stop": False, "battery_voltage": 23.0})["card"]
        self.assertIn("goto_lab", [a["action"] for a in c["secondary"]])
        c = self.feed(husky={"e_stop": False, "battery_voltage": 23.0})["card"]
        self.assertIn("goto_lab", [a["action"] for a in c["secondary"]])
        self.assertNotIn("goto_lab", [a["action"] for a in self.feed(husky={"battery_voltage": 26.0})["card"]["secondary"]])
        m = self.m
        m.on_loc_status("OK", [("sigma_xy", "0.04"), ("sigma_yaw_deg", "0.8"), ("map_distance", "0.31"),
                               ("registrations_ok", "120"), ("registration_failures", "3"),
                               ("last_registration_age", "0.4"), ("in_map", "True")])
        m.on_loc_event({"kind": "lock_confirmed", "text": "bloqueado", "data": {"score": 0.912}})
        m.on_loc_event({"kind": "prior", "text": "GNSS prior aceptado"})
        self.clock.t += 2.0
        loc = m.live()["loc"]
        self.assertEqual((loc["map_distance"], loc["registrations_ok"], loc["registration_failures"], loc["in_map"]),
                         (0.3, 120, 3, True))
        self.assertEqual((loc["last_lock"]["kind"], loc["last_lock"]["score"]), ("lock_confirmed", 0.91))
        self.assertEqual(loc["last_lock"]["age_s"], 2.0)
        self.assertEqual(loc["last_prior"]["text"], "GNSS prior aceptado")


class TestVitals(unittest.TestCase):
    """2026-12-17: the strip over the card (speed, its limit and why, what is left, GNSS, map session) and the two
    dead-men, with the velocity gate's own state."""

    def setUp(self):
        self.clock = Clock()
        self.m = NavModel(ENU, "vTEST", clock=self.clock, deadman_label="L2")

    def feed(self, held="fast", two=True, loc="OK", state="FOLLOWING", route_v=0.7, v=0.4, **mi):
        """held: 'fast' | 'slow' | 'both' | None; route_v: the route manager's own limit."""
        from nav_bringup.cmd_gate import CmdGate
        g, m = CmdGate(dict({"deadman_axis": 2, "max_speed": 0.7, "allow_arm": True}, **({"deadman_fast_axis": 5} if two else {}))), self.m
        g.armed, t = True, self.clock.t
        on = {"fast": (1.0, -1.0), "slow": (-1.0, 1.0), "both": (-1.0, -1.0), None: (1.0, 1.0)}[held]
        g.on_joy(t, [0] * 15, [0, 0, on[0], 0, 0, on[1]])
        g.on_status(t, loc); g.on_layer(t); g.on_heartbeat(t, state in ("FOLLOWING", "DETOUR"), route_v)
        m.on_loc_status(loc, [("sigma_xy", "0.05")])
        m.on_gate(dict(g.state(t), cmd_out="/cmd_vel"))
        m.on_mission(dict({"state": state, "message": "", "speed_limit": route_v, "progress_m": 10.0, "length_m": 100.0}, **mi))
        m.on_pose(10.0, 5.0, 0.3)
        m.on_speed(v, 0.0)
        return m.live()

    def test_two_triggers(self):
        d = self.feed()
        self.assertEqual((d["vitals"]["trigger"], d["vitals"]["limit"], d["vitals"]["why"]), ("R2", 0.7, ""))
        self.assertEqual((d["gate"]["deadman"]["two_speeds"], d["gate"]["deadman"]["fast"], d["gate"]["slow_speed"]), (True, True, 0.3))
        for held in ("slow", "both"):                                         # with both held, slow
            d = self.feed(held)
            self.assertEqual((d["vitals"]["trigger"], d["vitals"]["limit"]), ("L2", 0.3), held)
            self.assertEqual(d["vitals"]["why"], "L2 va despacio; R2, rápido")
        self.assertEqual(d["triggers"], "L2 = despacio (0,3 m/s) · R2 = rápido (0,7 m/s)")
        self.assertEqual(codes(self.feed("slow", v=0.0)["why"]), ["starting"])
        d = self.feed(None, state="HELD", hold="deadman_released")
        self.assertEqual((d["card"]["key"], d["card"]["title"]), ("deadman", "Mantén pulsado L2 o R2"))
        self.assertIn("L2 = despacio (0,3 m/s) · R2 = rápido (0,7 m/s)", d["card"]["text"])
        self.assertEqual((d["vitals"]["trigger"], d["vitals"]["limit"]), (None, None))
        self.assertIn("mantén pulsado L2 o R2", d["why"][0]["text"])
        d = self.feed(None, two=False, state="HELD", hold="deadman_released")     # one speed: as always
        self.assertEqual((d["card"]["title"], d["triggers"]), ("Mantén pulsado L2", ""))
        self.assertTrue(d["card"]["text"].startswith("La ruta está retenida"), d["card"]["text"])
        self.assertEqual(self.feed("slow", two=False)["vitals"]["limit"], 0.7)

    def test_why_slow(self):
        def why(**kw):
            v = self.feed(**kw)["vitals"]
            return v["limit"], v["why"]
        self.assertEqual(why(route_v=0.3, unexpected_obstacle_m=1.1), (0.3, "persona u obstáculo a 1.1 m"))
        self.assertEqual(why(route_v=0.2, unexpected_obstacle_m=1.1, front_clearance_m=0.9), (0.2, "algo delante a 0.9 m"))
        self.assertEqual(why(route_v=0.15, narrow=True, front_clearance_m=5.0), (0.15, "paso estrecho"))
        self.assertEqual(why(route_v=0.25, door={"phase": "approach", "dist_m": 3.2}), (0.25, "puerta a 3 m"))
        self.assertEqual(why(route_v=0.3, current_ground="seen"), (0.3, "camino no recorrido"))
        self.assertEqual(why(route_v=0.25, loc="DEGRADED"), (0.25, "localización degradada"))
        self.assertEqual(why(route_v=0.2, narrow=True, unexpected_obstacle_m=2.0, current_ground="seen"),
                         (0.2, "paso estrecho y persona u obstáculo a 2.0 m"))       # the two most specific
        self.assertEqual(why(route_v=0.4), (0.4, "límite de la ruta"))
        self.assertEqual(why(route_v=0.3, held="slow", unexpected_obstacle_m=1.1)[1], "L2 va despacio; R2, rápido")
        self.assertEqual(why(route_v=0.2, held="slow", unexpected_obstacle_m=1.1)[1], "persona u obstáculo a 1.1 m")
        self.assertEqual(why(route_v=0.3, unexpected_obstacle_m=1.1, state="PAUSED"), (None, ""))

    def test_left_gnss_session(self):
        v = self.feed()["vitals"]
        self.assertEqual((v["left_m"], v["left_s"], v["gnss"], v["rec"]), (90, 151, None, None))
        self.assertEqual(self.feed("slow")["vitals"]["left_s"], 352)
        v = self.feed(state="SUCCEEDED")["vitals"]
        self.assertEqual((v["left_m"], v["left_s"]), (None, None))
        for st, sigma, want in ((-1, 0.0, {"q": "none", "sigma_m": None}), (0, 4.4, {"q": "gps", "sigma_m": 4.0}),
                                (1, 2.2, {"q": "gps", "sigma_m": 2.0}), (2, 3.6, {"q": "float", "sigma_m": 4.0}),
                                (2, 0.024, {"q": "rtk", "sigma_m": 0.02})):
            self.m.on_gnss_fix(st, sigma)
            self.assertEqual(self.m.live()["vitals"]["gnss"], want)
        self.m.on_logger({"recording": True, "path_m": 1240.0, "run_path_m": 1840.0})
        self.assertEqual(self.m.live()["vitals"]["rec"], {"on": True, "disabled": False, "km": 1.84})
        self.clock.t += 6.0                                                    # silent: nothing is said
        v = self.m.live()["vitals"]
        self.assertEqual((v["v"], v["gnss"], v["rec"]), (None, None, None))
        json.dumps(clean(self.m.live()), allow_nan=False)

    def test_battery_energy(self):
        raw = {"battery_voltage": 25.0, "charge_estimate": 1.0, "left_driver_current": 2.0, "right_driver_current": 2.0,
               "mcu_and_user_port_current": 4.0}                               # 200 W
        for _ in range(181):
            self.m.on_husky(raw)
            self.clock.t += 1.0
        self.assertEqual(self.m.live()["husky"]["used_wh"], 10)                # 3 min
        self.clock.t += 600.0                                                  # a gap is not counted
        self.m.on_husky(raw)
        self.assertEqual(self.m.live()["husky"]["used_wh"], 10)


class TestBasemap(unittest.TestCase):
    """PNOA aerial photo cache (basemap.py): tile maths, what the page is told, a polite fetch (fake WMS)."""
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp)

    def test_tiles_and_cache(self):
        x, y = basemap.tile_xy(38.27674, -0.69018, 18)
        minx, miny, maxx, maxy = basemap.tile_bbox_3857(18, x, y)
        mx = math.radians(-0.69018) * basemap.R_EARTH
        my = math.log(math.tan(math.pi / 4 + math.radians(38.27674) / 2)) * basemap.R_EARTH
        self.assertTrue(minx <= mx < maxx and miny <= my < maxy)
        self.assertAlmostEqual(maxx - minx, 2 * basemap.HALF / 2 ** 18, places=6)
        b = [[38.2745, -0.6936], [38.2781, -0.6845]]
        t16 = basemap.tiles_in(b, 16)
        self.assertIn(basemap.tile_xy(b[0][0], b[0][1], 16), t16)
        self.assertIn(basemap.tile_xy(b[1][0], b[1][1], 16), t16)
        self.assertEqual(len(t16), len(set(t16)))
        pb = basemap.padded(b, 60.0)
        self.assertAlmostEqual((b[0][0] - pb[0][0]) * 110540, 60.0, delta=0.1)
        self.assertIn("LAYERS=OI.OrthoimageCoverage", basemap.wms_url(18, x, y))
        self.assertIsNone(basemap.cache_info(self.tmp))                       # no cache: the page asks the WMS
        self.assertEqual(basemap.online_info()["layer"], "OI.OrthoimageCoverage")

        class Resp(io.BytesIO):
            def __init__(self, data, ctype):
                io.BytesIO.__init__(self, data)
                self.headers = {"Content-Type": ctype}

            def __enter__(self):
                return self

            def __exit__(self, *a):
                return False

        class Opener(object):
            urls, agents = [], []

            def open(self, req, timeout=None):
                self.urls.append(req.full_url)
                self.agents.append(req.get_header("User-agent"))
                if len(self.urls) == 2:
                    return Resp(b"<ServiceException/>", "text/xml")          # a WMS error page: not cached
                q = dict(p.split("=") for p in req.full_url.split("?")[1].split("&"))
                b, f = [float(v) for v in q["BBOX"].split(",")], io.BytesIO()
                w, h = int(q["WIDTH"]), int(q["HEIGHT"])                     # red = the column of the tile, green = its row
                px = (b[2] - b[0]) / w
                im = Image.new("RGB", (w, h))
                for i in range(0, w, 256):
                    for j in range(0, h, 256):
                        x = round((b[0] + basemap.HALF) / px / 256) + i // 256
                        y = round((basemap.HALF - b[3]) / px / 256) + j // 256
                        im.paste((x % 7 * 30, y % 7 * 30, 0), (i, j, i + 256, j + 256))
                im.save(f, "JPEG")
                return Resp(f.getvalue(), "image/jpeg")

        op = Opener()
        small = [[38.2750, -0.6925], [38.2782, -0.6870]]
        meta = basemap.fetch(self.tmp, small, 17, 18, rate_s=0.0, log=lambda m: None, opener=op)
        n = sum(len(basemap.tiles_in(small, z)) for z in (17, 18))
        self.assertEqual(meta["tiles"] + meta["last_run"]["failed"], n)
        self.assertGreater(meta["last_run"]["failed"], 0)
        self.assertLess(len(op.urls), n / 2)                                 # blocks of tiles, not one by one
        self.assertTrue(all(a == basemap.USER_AGENT for a in op.agents))     # a generic client name
        meta = basemap.fetch(self.tmp, small, 17, 18, rate_s=0.0, log=lambda m: None, opener=op)
        self.assertEqual((meta["last_run"]["failed"], meta["tiles"]), (0, n))
        for z in (17, 18):                                                   # every tile is its own piece of the block
            for x, y in basemap.tiles_in(small, z):
                im = Image.open(os.path.join(basemap.cache_dir(self.tmp), str(z), str(x), "%d.jpg" % y))
                self.assertEqual(im.size, (256, 256))
                r, g, _ = im.getpixel((128, 128))
                self.assertEqual((round(r / 30.0), round(g / 30.0)), (x % 7, y % 7))
        info = basemap.cache_info(self.tmp)
        self.assertEqual((info["url"], info["zmin"], info["zmax"], info["tiles"]),
                         ("/basemap/pnoa/{z}/{x}/{y}.jpg", 17, 18, n))
        self.assertIn("Instituto Geográfico Nacional", info["attribution"])

    def test_photo_covers_the_campus(self):
        web = os.path.join(self.tmp, "v1", "products", "web")
        os.makedirs(web)
        meta = {"bounds": [[38.274, -0.693], [38.279, -0.683]], "layers": {"base": {}}}

        def bounds():
            with open(os.path.join(web, "meta.json"), "w") as f:
                json.dump(meta, f)
            return basemap.version_bounds(self.tmp, "v1")[0]
        self.assertEqual(bounds(), meta["bounds"])
        meta["perimeter"] = "perimeter.geojson"                              # the campus is bigger than what is mapped
        with open(os.path.join(web, "perimeter.geojson"), "w") as f:
            json.dump({"features": [{"geometry": {"type": "MultiPolygon", "coordinates": [[[
                [-0.696, 38.273], [-0.681, 38.275], [-0.69, 38.281], [-0.696, 38.273]]]]}}]}, f)
        self.assertEqual(bounds(), [[38.273, -0.696], [38.281, -0.681]])
        meta["layers"]["air"] = {"bounds": [[38.272, -0.69], [38.28, -0.68]]}
        self.assertEqual(bounds(), [[38.272, -0.696], [38.281, -0.68]])


class TestModes(unittest.TestCase):
    def test_parse_and_process_control(self):
        self.assertEqual(modes.parse_launch(["/usr/bin/python3", "/opt/ros/noetic/bin/roslaunch", "husky_nav_robot",
                                             "robot.launch", "mode:=nav", "allow_arm:=true", "__log:=x"]),
                         {"mode": "nav", "args": {"mode": "nav", "allow_arm": "true"}})
        self.assertIsNone(modes.parse_launch(["roslaunch", "nav_gui", "nav_gui.launch"]))
        tmp = tempfile.mkdtemp()
        try:                                     # a fake roslaunch: "husky_nav_robot robot.launch" in its command line
            fake = os.path.join(tmp, "roslaunch")
            with open(fake, "w") as f:
                f.write("#!/bin/sh\ntrap 'exit 0' INT\nwhile true; do sleep 0.1; done\n")
            os.chmod(fake, 0o755)
            mc = modes.ModeControl("process", launch=(fake, "husky_nav_robot", "robot.launch"), log_dir=tmp,
                                   mode_args={"nav": "allow_arm:=true armed:=true"}, stop_timeout_s=5.0)
            self.assertFalse(mc.status()["running"])
            ok, msg = mc.start("nav")
            self.assertTrue(ok, msg)
            time.sleep(0.5)
            st = mc.status()
            self.assertEqual((st["running"], st["mode"], st["owner"]), (True, "nav", "gui"))
            self.assertEqual(st["args"].get("allow_arm"), "true")
            self.assertNotIn("armed", st["args"])                           # never armed:=true from the GUI
            ok, msg = mc.start("localize")                                  # switches: stops nav first
            self.assertTrue(ok, msg)
            time.sleep(0.5)
            self.assertEqual(mc.status()["mode"], "localize")
            ok, msg = mc.stop()
            self.assertTrue(ok, msg)
            self.assertFalse(mc.status()["running"])
            self.assertFalse(mc.start("foo")[0])
            self.assertFalse(modes.ModeControl("none").start("nav")[0])
        finally:
            for pid, _, _ in modes.find_robot_launch():
                if "husky_nav_robot" in open("/proc/%d/cmdline" % pid).read() and tmp in open(
                        "/proc/%d/cmdline" % pid).read():
                    os.kill(pid, signal.SIGKILL)
            shutil.rmtree(tmp, ignore_errors=True)


class TestUnits(unittest.TestCase):
    """mode_control systemd: the slam and autonomy services, against a fake systemctl with their dependencies."""

    def setUp(self):
        self.active, self.calls, self.deny = set(), [], False
        self.mc = modes.ModeControl("systemd", run=self.systemctl)

    def systemctl(self, cmd, **_):
        if cmd[0] == "sudo":
            self.assertEqual(cmd[:3], ["sudo", "-n", "systemctl"])
            action, unit = cmd[3:]                               # one unit per call: the exact sudoers rules
            self.calls.append("%s %s" % (action, unit))
            if self.deny:
                return subprocess.CompletedProcess(cmd, 1, "sudo: a password is required")
            if action == "restart":
                self.active |= {unit} | ({"slam.service"} if unit == "autonomy.service" else set())     # Wants=
            else:
                self.active -= {unit} | ({"autonomy.service"} if unit == "slam.service" else set())     # PartOf=
            return subprocess.CompletedProcess(cmd, 0, "")
        self.assertEqual(cmd[:2], ["systemctl", "is-active"])
        out = ["active" if u in self.active else "inactive" for u in cmd[2:]]
        return subprocess.CompletedProcess(cmd, 0 if "inactive" not in out else 3, "\n".join(out) + "\n")

    def go(self, mode):
        self.calls = []
        ok, msg = self.mc.start(mode) if mode else self.mc.stop()
        self.assertTrue(ok, msg)
        st = self.mc.status()
        return self.calls, (st["running"], st["mode"])

    def test_modes(self):
        self.assertEqual(self.mc.status()["modes"], ["localize", "nav"])
        self.assertFalse(self.mc.status()["running"])
        self.assertFalse(self.mc.start("record")[0])                      # the SLAM always records its session
        self.assertEqual(self.go("localize"), (["restart slam.service"], (True, "localize")))
        self.assertEqual(self.go("nav"), (["restart autonomy.service"], (True, "nav")))     # the SLAM is not restarted
        self.assertEqual(self.go("nav"), ([], (True, "nav")))
        self.assertEqual(self.go("localize"), (["stop autonomy.service"], (True, "localize")))
        self.go("nav")
        self.assertEqual(self.go(None), (["stop autonomy.service", "stop slam.service"], (False, None)))
        self.assertEqual(self.go("nav"), (["restart autonomy.service"], (True, "nav")))     # it starts the SLAM

    def test_no_permission(self):
        self.deny = True
        ok, msg = self.mc.start("nav")
        self.assertFalse(ok)
        self.assertIn("password", msg)


class TestHealth(unittest.TestCase):
    def test_cpu_and_disks(self):
        cpu, rss = H.proc_cpu(os.getpid())
        self.assertGreater(rss, 1.0)
        s = H.CpuSampler(None)
        s.sample(0.0)
        x = sum(math.sqrt(i) for i in range(300000))                         # noqa: F841 burn a little CPU
        out = s.sample(time.monotonic())
        self.assertIn("nav_gui (this)", out["nodes"])
        s.pids = {"/nav_gui": os.getpid()}                                   # registered at the master: listed once
        s.sample(time.monotonic())
        time.sleep(0.02)
        self.assertEqual(list(s.sample(time.monotonic())["nodes"]), ["/nav_gui"])
        self.assertIn("/", [d["path"] for d in H.disks({"sistema": "/", "nada": "/no/such/path"}).values()])


class TestListenHost(unittest.TestCase):
    """"::" (dual stack) falls back to 0.0.0.0 on a host without IPv6 (the Husky boots with ipv6.disable=1)."""

    def run_with(self, host, ipv6):
        real, logged = listen.socket.socket, []

        def fake(family=listen.socket.AF_INET, *a, **k):
            if family == listen.socket.AF_INET6 and not ipv6:
                raise OSError(errno.EAFNOSUPPORT, "Address family not supported by protocol")
            return real(listen.socket.AF_INET, *a, **k)   # never touches the test host's IPv6

        with mock.patch.object(listen.socket, "socket", side_effect=fake) as sock:
            out = listen.listen_host(host, log=logged.append)
        return out, logged, sock.call_count

    def test_no_ipv6_falls_back_to_ipv4(self):
        out, logged, _ = self.run_with("::", ipv6=False)
        self.assertEqual(out, "0.0.0.0")
        self.assertEqual(len(logged), 1)
        self.assertIn("WARNING", logged[0])
        self.assertIn("0.0.0.0", logged[0])

    def test_dual_stack_kept_with_ipv6(self):
        self.assertEqual(self.run_with("::", ipv6=True)[:2], ("::", []))

    def test_other_hosts_untouched(self):
        for h in ("0.0.0.0", "127.0.0.1", "::1"):
            self.assertEqual(self.run_with(h, ipv6=False), (h, [], 0))


class TestPageTexts(unittest.TestCase):
    """The page's buttons and their Spanish texts (static/js/strings_es.js), read as text: every button of the card has a
    label and a help, every data-help key exists, and the controls removed on 2026-12-18 stay removed."""
    STATIC = os.path.join(REPO, "nav_gui", "src", "nav_gui", "static", "js")

    @classmethod
    def setUpClass(cls):
        import re
        cls.re = re
        with open(os.path.join(cls.STATIC, "strings_es.js"), encoding="utf-8") as f:
            es = f.read()
        with open(os.path.join(cls.STATIC, "nav.js"), encoding="utf-8") as f:
            cls.js = f.read()
        with open(os.path.join(REPO, "nav_gui", "src", "nav_gui", "templates", "index.html"), encoding="utf-8") as f:
            cls.html = f.read()
        with open(os.path.join(REPO, "nav_gui", "src", "nav_gui", "model.py"), encoding="utf-8") as f:
            cls.model = f.read()

        def block(name):
            i = es.index("    %s: {" % name)
            return es[i:es.index("\n    }", i)]
        cls.act = {k: (lb, hp) for k, lb, hp in re.findall(r"^\s{8}(\w+): \['([^']*)', '([^']*)'\]", block("act"), re.M)}
        cls.help = dict(re.findall(r"^\s{8}(\w+): '([^']*)'", block("help"), re.M))

    def test_card_buttons_have_label_and_help(self):
        used = set(self.re.findall(r"\bA\('(\w+)'", self.js)) | set(self.re.findall(r'_act\("(\w+)"', self.model))
        used.discard("incident")                       # always on screen, never shown in the card
        missing = sorted(a for a in used if a not in self.act)
        self.assertEqual(missing, [])
        for a in used:
            self.assertTrue(self.act[a][1].strip(), a)
            self.assertLessEqual(len(self.act[a][1]), 160, a)

    def test_data_help_keys_exist(self):
        keys = set(self.re.findall(r'data-help="(\w+)"', self.html + self.js)) | set(self.re.findall(r"data-help', '(\w+)'", self.js))
        self.assertEqual(sorted(k for k in keys if k not in self.help and not k.endswith('_')), [])      # ('zoom_' + in / out)

    def test_removed_controls_stay_removed(self):
        self.assertNotIn('id="t-draw"', self.js)                                     # one place to draw: «Ir a ▾»
        self.assertNotIn("map.on('contextmenu'", self.js)                            # the right button marks nothing
        with open(os.path.join(REPO, "nav_gui", "src", "nav_gui", "static", "css", "nav.css"), encoding="utf-8") as f:
            self.assertIn(".leaflet-container.drawing { touch-action: none", f.read())


if __name__ == "__main__":
    unittest.main()
