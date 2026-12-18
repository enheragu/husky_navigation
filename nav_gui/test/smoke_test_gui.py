#!/usr/bin/env python3
"""Smoke tests of the navigation GUI, in the style of the cameras GUI's (multispectral_acquire_gui/test).

  python3 nav_gui/test/smoke_test_gui.py [-v]
      demo back end in-process (no ROS; Flask + Flask-SocketIO, the map version's web products): page, map files and
      their caching, REST commands, Socket.IO messages, saved routes; with Chrome also the rendered page (no console
      errors, no sideways scrolling on a phone).
      + real use in Chrome: a click off the known ground (moved onto it, named, «Enviar» on), a multi-stop route through
      the «Ir a ▾» menu, the action card of every state (idle, preview, following, dead-man released, takeover,
      STOP latched, localization lost, relocalization, navigation not running) with its main action and no English
      words, STOP never covering another control (desktop and 390 px), the API debug log.
      + v3: every visible control has a help text (several states, desktop and phone), route editing (stop list ✕ / ↑↓,
      the «Añadir como parada» / «Ir solo aquí» prompt, Ctrl+Z, Supr, the final heading), «Armar y enviar» and arming a
      running dry-run route (pause → arm → resume), control ownership between two browsers (STOP always), the Husky's
      battery / e-stop, doors (automatic / glass, width warning) and marked points by kind / zoom.
      + v5, with real mouse, key and touch events: every box closes with its ✕, its button, a click outside and Esc
      without a STOP, and Esc with nothing open is STOP; the explanations appear beside the control and go with a click;
      the strip over the card (speed, limit and why, what is left, GNSS, map session) and the two triggers; the «LiDAR»
      layer (the topic wanted only while a page shows it).
      + a touch tablet sideways and upright (touch emulation): 44 px tap targets, the toolbar in one row, the open boxes
      clear of the toolbar and STOP, the card beside or under the map.
  NAV_GUI_SIM=http://127.0.0.1:5173 python3 nav_gui/test/smoke_test_gui.py [-v] Sim
      against the closed-loop simulation with the real stack (nav_bringup/tools/sim_run.sh interactive, with
      NAV_GUI_PORT; ROS_MASTER_URI of that run): idle, far click and route preview, driving, a person on the route,
      localization LOST, dead-man released, takeover, STOP latched (and the joystick not locked out), relocalization,
      phone width; Socket.IO traffic of one browser over 60 s while driving (skipped with NAV_GUI_SMOKE_QUICK=1).
      Needs rospy (publishes /sim/command).
Env: NAV_GUI_MAP_ROOT (default $NAV_MAP_ROOT, dev/dev_env.sh), GUI_SMOKE_SHOTS=<dir> (screenshots), GUI_SMOKE_REPORT=<json>.
"""
import contextlib
import json
import math
import os
import re
import socket
import sys
import threading
import time
import unittest
import urllib.error
import urllib.request

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
for _p in ("map_session_logger/src", "umh_map_builder/src", "nav_bringup/src", "nav_gui/src"):    # the repo's packages
    sys.path.insert(0, os.path.join(HERE, "..", "..", _p))
from headless_chrome import HeadlessChrome, find_chrome  # noqa: E402

MAP_ROOT = os.environ.get("NAV_GUI_MAP_ROOT", os.environ.get("NAV_MAP_ROOT", "/nonexistent"))
SHOTS = os.environ.get("GUI_SMOKE_SHOTS", "")
SIM = os.environ.get("NAV_GUI_SIM", "")
REPORT = {}
GOAL = [38.276308, -0.690523]          # map v0002 (-30, -48): the end of the simulation scenario S1 (135 m)
MID = [38.2764531, -0.6897103]         # on a driven edge between the S1 start and GOAL (an intermediate stop)
FAR = [38.2755406, -0.6905589]         # an OSM footway 58 m (v0002; v0005 56 m) from the nearest driven edge (adjusted)
FAR2 = [38.2773463, -0.692651]         # another OSM footway, 55 m off (v0002)
STOPS = [[38.276578693601614, -0.6886084067834243], [38.2764715250735, -0.6895946430385869],     # the user's own
         [38.2761559723777, -0.6906491571883278], [38.27610238782144, -0.6917567763671828]]    # 2026-12-02 stops
TOO_FAR = [38.2790, -0.6950]           # 316 m (v0002; v0005 312 m) from any driven edge (refused)
NO_DIALOGS = "window.confirm = function () { return true; }; window.alert = function () {};"


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def http(url, data=None, timeout=10.0, method=None, headers=None):
    body = None if data is None else json.dumps(data).encode()
    req = urllib.request.Request(url, data=body, method=method or ("POST" if data is not None else "GET"),
                                 headers=dict({"Content-Type": "application/json"}, **(headers or {})))
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return r.status, dict(r.headers), r.read()


def off_m(base, p):
    """«N m»: how far the point p is from the known ground, from the back end's own snap (it is the map version's:
    the GUI's lines quote it, and it moves a little with every map version)."""
    return "%.0f m" % api(base, "/api/snap", {"lat": p[0], "lon": p[1]})["points"][0]["dist_m"]


def far_note(base, what="Destino"):
    """The GUI's line for the FAR click."""
    return "%s: la marcaste a %s de la zona conocida; se ajusta al punto más cercano" % (what, off_m(base, FAR))


def api(base, path, data=None, method=None):
    return json.loads(http(base + path, data, method=method)[2])


class SocketIOPoller(object):
    """Minimal Socket.IO v5 / Engine.IO v4 client over HTTP long-polling (stdlib); counts the bytes it receives."""

    def __init__(self, base):
        self.base = base + "/socket.io/?EIO=4&transport=polling"
        _, _, body = http(self.base)
        self.sid = json.loads(body.decode()[1:])["sid"]
        self.url = self.base + "&sid=" + self.sid
        urllib.request.urlopen(urllib.request.Request(self.url, data=b"40", method="POST"), timeout=5).read()
        self.bytes = 0
        self.counts = {}
        self.sizes = {}

    def packets(self):
        with urllib.request.urlopen(self.url, timeout=30) as r:
            body = r.read()
        self.bytes += len(body)
        out = body.decode("utf-8", "replace").split("\x1e")
        if "2" in out:                                     # Engine.IO ping: answer, or the server drops the session
            urllib.request.urlopen(urllib.request.Request(self.url, data=b"3", method="POST"), timeout=5).read()
        return out

    def events(self, seconds):
        out, end = [], time.monotonic() + seconds
        while time.monotonic() < end:
            for p in self.packets():
                if p.startswith("42") or p.startswith("45") or p.startswith("b"):
                    try:
                        ev = json.loads(p[p.index("["):])
                    except ValueError:
                        continue
                    self.counts[ev[0]] = self.counts.get(ev[0], 0) + 1
                    self.sizes[ev[0]] = self.sizes.get(ev[0], 0) + len(p)
                    out.append(ev)
        return out

    def next_event(self, name, timeout=10.0, check=None):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            for ev in self.events(0.1):
                if ev[0] == name and (check is None or check(ev[1])):
                    return ev[1]
        raise AssertionError("no %r event within %.0f s" % (name, timeout))


def shot(c, name):
    if SHOTS:
        os.makedirs(SHOTS, exist_ok=True)
        c.screenshot(os.path.join(SHOTS, "nav_%s.png" % name), full_page=False)


def wait_state(base, pred, timeout=60.0, what=""):
    end = time.monotonic() + timeout
    st = None
    while time.monotonic() < end:
        st = api(base, "/api/state")
        if pred(st):
            return st
        time.sleep(0.5)
    raise AssertionError("timeout waiting for %s; last live state %s" % (what, json.dumps(st and st["live"])[:600]))


# English status words that must not reach the operator (the debug panel's raw event log is collapsed)
ENGLISH = ("no route", "FOLLOWING", "DETOUR", "BLOCKED", "PAUSED", "HELD", "IDLE", "OVERRIDE", "SUCCEEDED", "FAILED",
           "CANCELED", "REFUSED", "WAIT_LOCALIZATION", "goal reached", "route blocked", "dry run", "DRY RUN",
           "start / goal", "from the graph", "waypoint", "the robot", "localization", "paused by", "latched",
           "released", "route manager", "not available", "joystick")


def page_state(c):
    return json.loads(c.evaluate(
        "JSON.stringify({card: NAV.test.card(), loc: document.getElementById('st-loc').textContent,"
        " armed: document.getElementById('st-armed').textContent,"
        " conn_lost: !document.getElementById('st-conn').hidden, stop: document.getElementById('stop-btn').textContent,"
        " overflow: document.documentElement.scrollWidth > window.innerWidth + 1,"
        " tiles: document.querySelectorAll('.leaflet-tile-loaded').length, text: document.body.innerText,"
        " theme: document.documentElement.dataset.theme})"))


# real input events (DevTools): what .click() skips (the pointer events, a control covered by another, the focus)
def at(c, sel):
    r = c.evaluate("(function () { var e = document.querySelector(%s); if (!e) return null; e.scrollIntoView({block: 'nearest'});"
                   " var r = e.getBoundingClientRect(); return [r.left + r.width / 2, r.top + r.height / 2, r.width]; })()" % json.dumps(sel))
    assert r and r[2] > 0, "not on screen: " + sel
    c.sleep(0.1)
    return r[0], r[1]


def move(c, x, y, wait=0.1):
    c.call("Input.dispatchMouseEvent", type="mouseMoved", x=x, y=y)
    c.sleep(wait)


def click(c, target, wait=0.4):
    x, y = at(c, target) if isinstance(target, str) else target
    move(c, x, y, 0)
    for k in ("mousePressed", "mouseReleased"):
        c.call("Input.dispatchMouseEvent", type=k, x=x, y=y, button="left", clickCount=1)
    c.sleep(wait)


def press(c, key, wait=0.4):
    code = {"Escape": 27, "Tab": 9}[key]
    for k in ("keyDown", "keyUp"):
        c.call("Input.dispatchKeyEvent", type=k, key=key, code=key, windowsVirtualKeyCode=code)
    c.sleep(wait)


def touch(c, target, hold=0.0, wait=0.4):
    x, y = at(c, target) if isinstance(target, str) else target
    c.call("Input.dispatchTouchEvent", type="touchStart", touchPoints=[{"x": x, "y": y}])
    if hold:
        c.sleep(hold)
    c.call("Input.dispatchTouchEvent", type="touchEnd", touchPoints=[])
    c.sleep(wait)


def overlap(c, a, b):
    return c.evaluate("(function (p, q) { return p.left < q.right && p.right > q.left && p.top < q.bottom && p.bottom > q.top; })"
                      "(document.querySelector('%s').getBoundingClientRect(), document.querySelector('%s').getBoundingClientRect())" % (a, b))


def vital(c, *ids):
    return [c.evaluate("document.getElementById('vt-%s').textContent" % i) for i in ids]


def english(text):
    return [w for w in ENGLISH if w in text]


STOP_OVERLAP_JS = """(function () {
  var s = document.getElementById('stop-btn').getBoundingClientRect(), bad = [];
  document.querySelectorAll('button, a[href], input, select, summary, textarea, [data-action], .leaflet-control a')
    .forEach(function (e) {
      if (e.id === 'stop-btn' || e.closest('.leaflet-map-pane')) return;
      var r = e.getBoundingClientRect(), st = getComputedStyle(e);
      if (!r.width || !r.height || st.visibility === 'hidden') return;
      if (r.left < s.right && r.right > s.left && r.top < s.bottom && r.bottom > s.top)
        bad.push((e.id || e.className || e.tagName) + ': ' + (e.textContent || '').trim().slice(0, 30));
    });
  return bad;
})()"""
# a touch tablet: tap targets under 44 px, rows of the toolbar, an open box over the toolbar, STOP or ⚑, the card and the map
TABLET_JS = """JSON.stringify((function () {
  var box = function (e) { var r = e.getBoundingClientRect(); return [r.left, r.top, r.right, r.bottom]; }, small = [], tops = {}, over = [];
  document.querySelectorAll('button, select, summary, input[type=text], input[type=search], .leaflet-control-zoom a').forEach(function (e) {
    var r = e.getBoundingClientRect();
    if (e.closest('[hidden]') || !r.width || !r.height || r.bottom < 0 || r.top > innerHeight || getComputedStyle(e).visibility === 'hidden') return;
    if (r.height < 43.5 || r.width < 30) small.push((e.id || e.className || e.tagName) + ' ' + Math.round(r.width) + 'x' + Math.round(r.height));
  });
  var tools = Array.prototype.filter.call(document.getElementById('map-tools').children, function (e) { return e.getBoundingClientRect().width > 0; });
  tools.forEach(function (e) { tops[Math.round(e.getBoundingClientRect().top)] = 1; });
  ['lay-panel', 'goto-menu', 'mark-menu'].forEach(function (id) {      // «Capas»: not over the toolbar; any: not over STOP or ⚑
    var p = document.getElementById(id); if (p.hidden) return;
    var q = box(p), keep = [document.getElementById('stop-btn'), document.getElementById('incident-btn')];
    (id === 'lay-panel' ? tools.concat(keep) : keep).forEach(function (e) {
      var r = box(e); if (e.contains(p)) return;
      if (q[0] < r[2] - 1 && q[2] > r[0] + 1 && q[1] < r[3] - 1 && q[3] > r[1] + 1) over.push(id + ' x ' + (e.id || e.className));
    });
  });
  return {small: small, rows: Object.keys(tops).length, over: over, card: box(document.getElementById('card')),
          map: box(document.getElementById('map')), overflow: document.documentElement.scrollWidth > innerWidth + 1};
})())"""
VISIBLE_JS = "(function (id) { var e = document.getElementById(id); return !!e && e.getClientRects().length > 0 && getComputedStyle(e).visibility !== 'hidden'; })('%s')"
PRIMARY_VISIBLE_JS = """(function () {
  var b = document.getElementById('card-primary');
  if (b.hidden) return null;
  var r = b.getBoundingClientRect(), x = r.left + r.width / 2, y = r.top + r.height / 2;
  var top = document.elementFromPoint(x, y);
  return r.top >= 0 && r.bottom <= window.innerHeight && r.left >= 0 && r.right <= window.innerWidth && top === b;
})()"""


# ======================================================================================================== demo back end
@unittest.skipUnless(os.path.isdir(MAP_ROOT), "no map root %s" % MAP_ROOT)
class Demo(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import tempfile
        from nav_gui.app import create_app
        from nav_gui.dummy_backend import DummyBackend
        cls.tmp = tempfile.mkdtemp(prefix="nav_gui_smoke_")
        cls.be = DummyBackend(MAP_ROOT, "LATEST")
        app, sio, em = create_app(cls.be, os.path.join(cls.tmp, "routes"), subtitle="Demo sin ROS — ARVC/EEHA",
                                  annotations_dir=os.path.join(cls.tmp, "annotations"),
                                  log_dir=os.path.join(cls.tmp, "logs"), control_grace_s=1.0)
        cls.log_path = app.extensions["nav_gui_api_log"].path
        cls.port = free_port()
        cls.base = "http://127.0.0.1:%d" % cls.port
        sio.start_background_task(em.run)
        threading.Thread(target=lambda: sio.run(app, host="127.0.0.1", port=cls.port, debug=False, use_reloader=False,
                                                allow_unsafe_werkzeug=True, log_output=False), daemon=True).start()
        for _ in range(100):
            try:
                if http(cls.base + "/", timeout=1)[0] == 200:
                    break
            except Exception:
                time.sleep(0.1)
        cls.em, cls.sio = em, sio

    @classmethod
    def tearDownClass(cls):
        cls.em.running = False
        import shutil
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def reset(self):
        api(self.base, "/api/cancel", {})
        api(self.base, "/api/release", {})
        self.be.script(deadman=True, fast=True, gnss=(2, 0.02), ground="driven", loc="OK", nav=True, person=None, robot=(93.0, -27.2, math.radians(-170.0)),
                       estop=False, battery=25.8, charge=0.8)
        self.be.gate.armed = True
        self.be.route, self.be.state = None, "IDLE"
        time.sleep(1.0)

    def test_1_page_and_map_files(self):
        _, _, page = http(self.base + "/")
        page = page.decode()
        for s in ("<h1>Navegación</h1>", "leaflet-1.9.4/leaflet.js", "js/nav.js", "id=\"stop-btn\"", "NAV_CONFIG",
                  self.be.map_version, "id=\"card\"", "id=\"sec-robot\""):
            self.assertIn(s, page)
        v = self.be.map_version
        st, hd, meta = http(self.base + "/map/%s/meta.json" % v)
        meta = json.loads(meta)
        self.assertEqual((st, meta["format"]), (200, "umh_web_map/1"))
        self.assertEqual(hd.get("Cache-Control"), "no-cache")
        z, layer = meta["zoom_max"], meta["layers"]["base"]
        tiles = os.path.join(MAP_ROOT, v, "products", "web", "base", str(z))
        x = sorted(os.listdir(tiles))[0]
        y = sorted(os.listdir(os.path.join(tiles, x)))[0]
        st, hd, png = http(self.base + "/map/%s/base/%d/%s/%s" % (v, z, x, y))
        self.assertEqual((st, png[:4]), (200, b"\x89PNG"))
        self.assertIn("max-age=31536000", hd.get("Cache-Control", ""))
        st, hd, png = http(self.base + "/map/%s/base/%d/0/0.png" % (v, z))     # outside the map: transparent
        self.assertEqual((st, png[:4]), (200, b"\x89PNG"))
        st, hd, gz = http(self.base + "/map/%s/osm.geojson" % v, headers={"Accept-Encoding": "gzip"})
        self.assertEqual(hd.get("Content-Encoding"), "gzip")
        import gzip
        osm = json.loads(gzip.decompress(gz))
        self.assertIn("OpenStreetMap", osm["attribution"])
        REPORT["osm_geojson_bytes"] = {"raw": len(gzip.decompress(gz)), "gzip": len(gz)}
        with self.assertRaises(urllib.error.HTTPError):
            http(self.base + "/map/%s/../georef.yaml" % v)
        self.assertGreater(layer["tiles"][str(z)] if str(z) in layer["tiles"] else layer["tiles"][z], 0)

    def test_2_socket_full_and_live(self):
        sio = SocketIOPoller(self.base)
        full = sio.next_event("full", 10)
        self.assertEqual(full["map_version"], self.be.map_version)
        self.assertIn("why", full["live"])
        self.assertIn("card", full["live"])
        live = sio.next_event("live", 10, lambda d: d.get("pose"))
        self.assertAlmostEqual(live["pose"]["lat"], 38.2765, delta=0.002)
        self.assertEqual(live["loc"]["status"], "OK")

    def test_3_commands(self):
        b = self.base
        self.reset()
        r = api(b, "/api/plan", {"waypoints": [GOAL]})
        self.assertTrue(r["success"], r)
        self.assertGreater(r["length_m"], 100)
        self.assertEqual(r["route"]["type"], "FeatureCollection")
        self.assertEqual(r["points"][0]["level"], "ok")
        bad = api(b, "/api/plan", {"waypoints": [TOO_FAR]})                       # far from any driven edge
        self.assertFalse(bad["success"])
        self.assertEqual((bad["code"], bad["point"]), ("point_far", 0))
        m = re.match(r"Destino: la marcaste a (\d+) m de la zona conocida \(máx\. 100 m\)", bad["message"])
        self.assertTrue(m and int(m.group(1)) > 250, bad["message"])
        self.assertTrue(api(b, "/api/go", {"waypoints": [GOAL]})["success"])
        wait_state(b, lambda s: s["live"]["mission"].get("state") == "FOLLOWING", 10, "FOLLOWING")
        r = api(b, "/api/stop", {})
        self.assertTrue(r["success"])
        self.assertEqual(r["message"], "STOP activado: autonomía parada (el mando sigue funcionando)")
        st = wait_state(b, lambda s: (s["live"]["gate"].get("stop") or {}).get("latched"), 5, "STOP latched")
        self.assertEqual(st["live"]["mission"]["state"], "PAUSED")
        self.assertEqual(st["live"]["why"][0]["code"], "stop")
        self.assertEqual(st["live"]["card"]["primary"]["action"], "resume")
        r = api(b, "/api/go", {"waypoints": [GOAL]})                               # refused while latched
        self.assertFalse(r["success"])
        self.assertIn("STOP activo", r["message"])
        r = api(b, "/api/resume", {})
        self.assertTrue(r["success"])
        self.assertEqual(r["message"], "STOP liberado")
        wait_state(b, lambda s: s["live"]["mission"].get("state") == "FOLLOWING", 5, "resumed")
        self.assertTrue(api(b, "/api/arm", {"armed": False})["success"])
        wait_state(b, lambda s: s["live"]["gate"].get("armed") is False, 5, "disarmed")
        r = api(b, "/api/arm", {"armed": True})                                    # never while a route is driven
        self.assertFalse(r["success"])
        self.assertIn("Hay una ruta en marcha", r["message"])
        self.assertTrue(api(b, "/api/cancel", {})["success"])
        wait_state(b, lambda s: s["live"]["mission"].get("state") == "CANCELED", 5, "canceled")
        self.assertTrue(api(b, "/api/arm", {"armed": True})["success"])
        ev = api(b, "/api/state")["events"]
        self.assertTrue(any("STOP" in e["text"] for e in ev))

    def test_4_saved_routes(self):
        b = self.base
        p = api(b, "/api/plan", {"waypoints": [GOAL]})
        r = api(b, "/api/routes", {"name": "Plaza → Altabix", "waypoints": [GOAL], "route_geojson": p["route"],
                                   "edge_ids": p["edge_ids"], "length_m": p["length_m"], "map_version": p["map_version"]})
        self.assertTrue(r["success"], r)
        names = [x["name"] for x in api(b, "/api/routes")["routes"]]
        self.assertIn("Plaza → Altabix", names)
        got = api(b, "/api/routes/" + urllib.request.quote("Plaza → Altabix"))
        self.assertEqual(got["request"]["waypoints"], [GOAL])                      # its stops, re-planned from the
        self.assertNotIn("edge_ids", got["request"])                               # robot (not a whole-edge replay)
        pl = api(b, "/api/plan", got["request"])
        self.assertTrue(pl["success"], pl)
        self.assertAlmostEqual(pl["length_m"], p["length_m"], delta=1.0)            # the same route
        self.assertTrue(api(b, "/api/routes/" + urllib.request.quote("Plaza → Altabix"), method="DELETE")["success"])

    def test_4b_snap_robot_and_pois(self):
        """A far click is moved onto the known ground and named; the robot far from it is named; marked points stored
        with the map (seeded with the lab), doors with their geometry."""
        b = self.base
        self.reset()
        s = api(b, "/api/snap", {"lat": FAR[0], "lon": FAR[1]})
        self.assertEqual(s["points"][0]["level"], "adjusted")
        r = api(b, "/api/plan", {"waypoints": [MID, FAR]})
        self.assertTrue(r["success"], r)
        self.assertEqual(r["notes"][0]["text"], far_note(b, "Parada 2"))
        self.assertEqual(r["request"]["waypoints"][1], [r["points"][1]["lat"], r["points"][1]["lon"]])
        self.be.script(robot=tuple(self.be.enu.to_enu(np.array([FAR2[0]]), np.array([FAR2[1]]), np.array([self.be.enu.h0]))[0][:2]))
        time.sleep(1.0)
        r = api(b, "/api/plan", {"waypoints": [GOAL]})
        self.assertEqual((r["success"], r["code"]), (False, "robot_far"))
        m = re.match(r"El robot está a (\d+) m de la zona conocida \(máx\. 15 m\)", r["message"])
        self.assertEqual(m and "%s m" % m.group(1), off_m(b, FAR2), r["message"])
        self.reset()
        pois = api(b, "/api/pois")["pois"]
        self.assertEqual(sorted(p["kind"] for p in pois), ["home"])
        door = api(b, "/api/pois", {"name": "Puerta automática Quorum", "kind": "puerta", "lat": MID[0], "lon": MID[1],
                                    "width_m": 1.6, "heading_deg": 10.0,
                                    "ends": [[MID[0], MID[1] - 1e-5], [MID[0], MID[1] + 1e-5]]})
        self.assertTrue(door["success"], door)
        with open(os.path.join(self.tmp, "annotations", "pois.json")) as f:
            raw = [p for p in json.load(f)["pois"] if p["id"] == door["poi"]["id"]][0]
        self.assertEqual((raw["kind"], raw["width_m"], raw["map_version"]), ("puerta", 1.6, self.be.map_version))
        self.assertTrue(raw["anchors"])                                            # keyframes of the version
        self.assertTrue(api(b, "/api/pois/" + door["poi"]["id"], method="DELETE")["success"])
        self.assertEqual(len(api(b, "/api/pois")["pois"]), 1)
        d = api(b, "/api/diagnostics")
        self.assertTrue(d["success"])
        self.assertIn("state", d)

    def browser(self, w=1400, h=900):
        c = HeadlessChrome(w, h, port=free_port())
        return c

    @unittest.skipUnless(find_chrome(), "no Chrome")
    def test_5_browser(self):
        self.reset()
        for name, w, h in (("demo_desktop", 1400, 900), ("demo_phone", 390, 844)):
            with HeadlessChrome(w, h, port=free_port()) as c:
                c.open(self.base + "/", wait=6)
                st = page_state(c)
                self.assertEqual(c.console, [], name)
                self.assertFalse(st["conn_lost"])
                self.assertEqual(st["loc"], "Localizado")
                self.assertEqual(st["armed"], "ARMADO")
                self.assertFalse(st["overflow"], (name, st["card"]))
                self.assertGreater(st["tiles"], 0)
                self.assertEqual(c.evaluate(STOP_OVERLAP_JS), [], name)
                shot(c, name)

    @unittest.skipUnless(find_chrome(), "no Chrome")
    def test_6_card_states(self):
        """Real use on a desktop browser: each state shows the right main action, in Spanish."""
        b, be = self.base, self.be
        self.reset()
        seen = {}

        def check(c, key, primary, what, timeout=8.0, want=None):
            end = time.monotonic() + timeout
            while True:
                st = page_state(c)
                if (st["card"]["key"] == key and (want is None or want in json.dumps(st["card"], ensure_ascii=False))) \
                        or time.monotonic() > end:
                    break
                c.sleep(0.5)
            self.assertEqual((st["card"]["key"], st["card"]["primary"]), (key, primary), (what, st["card"]))
            self.assertEqual(english(st["text"]), [], (what, st["card"]))
            self.assertEqual(c.evaluate(STOP_OVERLAP_JS), [], what)
            seen[what] = st["card"]
            return st
        with HeadlessChrome(1400, 900, port=free_port()) as c:
            c.open(b + "/", wait=6)
            c.evaluate(NO_DIALOGS)
            check(c, "idle" if be.state == "IDLE" else "canceled", None, "idle")
            # a click off the known ground, on an OSM footway: moved onto it, flagged, «Enviar» on
            c.evaluate("NAV.test.gotoClick(%f, %f); 0" % tuple(FAR))
            st = check(c, "preview", "go", "far click")
            self.assertIn(far_note(b), [x["text"] for x in st["card"]["lines"]])
            self.assertGreaterEqual(c.evaluate("NAV.layers.wps.getLayers().length"), 3)   # click, connector, snapped
            shot(c, "far_click")
            c.evaluate("NAV.test.gotoClick(%f, %f); 0" % tuple(FAR2))                     # another footway, 55 m
            st = check(c, "preview", "go", "far click 2", want=off_m(b, FAR2))
            self.assertIn(off_m(b, FAR2), " ".join(x["text"] for x in st["card"]["lines"]))
            c.evaluate("NAV.test.gotoClick(%f, %f); 0" % tuple(TOO_FAR))                  # 316 m: refused, named
            st = check(c, "plan_error", None, "too far")
            self.assertTrue(st["card"]["text"].startswith("Destino: la marcaste a %s" % off_m(b, TOO_FAR)), st["card"])
            # multi-stop route through the «Ir a ▾» menu
            c.evaluate("document.getElementById('t-goto-menu').click(); 0")
            c.sleep(0.3)
            c.evaluate("document.querySelector('#goto-menu [data-goto=multi]').click(); 0")
            st = check(c, "pick", None, "multi pick")
            c.evaluate("NAV.test.mapClick(%f, %f); 0" % tuple(MID))
            c.sleep(1.0)
            c.evaluate("NAV.test.mapClick(%f, %f); 0" % tuple(GOAL))
            st = check(c, "preview", "go", "multi preview", want="2 paradas")
            self.assertEqual(st["card"]["title"], "Ruta con 2 paradas")
            self.assertIn("undo", st["card"]["secondary"])
            shot(c, "multi_stop")
            c.evaluate("NAV.test.primary(); 0")                                             # ENVIAR RUTA
            wait_state(b, lambda s: s["live"]["mission"].get("state") == "FOLLOWING", 10, "FOLLOWING")
            check(c, "following", "pause", "following")
            be.script(deadman=False)
            st = check(c, "deadman", None, "dead-man released")
            self.assertEqual(st["card"]["title"], "Mantén pulsado L2 o R2")
            be.script(deadman=True)
            check(c, "following", "pause", "dead-man held again")
            be.script(joystick=2.0)
            check(c, "override", None, "joystick takeover")
            st = check(c, "paused_joy", "resume", "paused after takeover", timeout=10)
            api(b, "/api/resume", {})
            check(c, "following", "pause", "resumed")
            c.evaluate("document.getElementById('stop-btn').click(); 0")                    # STOP: no confirmation
            st = check(c, "stop", "resume", "STOP latched")
            self.assertIn("ACTIVO", st["stop"])
            shot(c, "stop_latched")
            c.evaluate("NAV.test.primary(); 0")                                             # «Reanudar»
            check(c, "following", "pause", "STOP released")
            be.script(loc="LOST")
            check(c, "loc_lost", "relocalize", "localization lost")
            c.evaluate("NAV.test.primary(); 0")                                             # → relocalization tool
            check(c, "reloc", None, "relocalize step 1")
            pose = api(b, "/api/state")["live"]["pose"]
            c.evaluate("NAV.test.mapClick(%f, %f); NAV.test.mapClick(%f, %f); 0" % (
                pose["lat"], pose["lon"], pose["lat"] + 0.00002, pose["lon"] - 0.00004))
            check(c, "reloc", "reloc_send", "relocalize ready")
            c.evaluate("NAV.test.primary(); 0")
            be.script(loc="OK")
            check(c, "following", "pause", "localization back")
            be.script(nav=False)
            check(c, "nav_off", "start_nav", "navigation not running", timeout=10)
            c.evaluate("NAV.test.primary(); 0")                                             # «Arrancar navegación»
            check(c, "following", "pause", "navigation started", timeout=10)
            self.assertEqual(c.console, [])
        api(b, "/api/cancel", {})
        REPORT["demo_card_states"] = {k: v["title"] for k, v in seen.items()}

    @unittest.skipUnless(find_chrome(), "no Chrome")
    def test_7_phone(self):
        """390 px: STOP never covers another control; the main action is visible without scrolling."""
        b = self.base
        self.reset()
        with HeadlessChrome(390, 844, port=free_port()) as c:
            c.open(b + "/", wait=6)
            c.evaluate(NO_DIALOGS)
            for what, js in (("idle", None), ("preview", "NAV.test.gotoClick(%f, %f); 0" % tuple(FAR)),
                             ("following", "NAV.test.primary(); 0"),
                             ("stop", "document.getElementById('stop-btn').click(); 0")):
                if js:
                    c.evaluate(js)
                c.sleep(3)
                st = page_state(c)
                self.assertEqual(c.evaluate(STOP_OVERLAP_JS), [], what)
                self.assertFalse(st["overflow"], what)
                if what != "idle":
                    self.assertTrue(c.evaluate(PRIMARY_VISIBLE_JS), (what, st["card"]))
                shot(c, "phone_" + what)
            c.evaluate("NAV.test.openSection('sec-robot', true); NAV.test.openSection('sec-details', true); 0")
            c.sleep(1)
            self.assertEqual(c.evaluate(STOP_OVERLAP_JS), [], "sections open")
        api(b, "/api/release", {})
        api(b, "/api/cancel", {})

    @unittest.skipUnless(find_chrome(), "no Chrome")
    def test_7b_touch_tablet(self):
        """2026-12-18, a tablet with a finger. Sideways: the desktop layout (the card beside the map, never over it), every
        tap target >= 44 px, the toolbar in one row, «Capas» and the menus clear of the toolbar and of STOP. Upright: the
        phone layout (the card under the map). Touch emulation makes (pointer: coarse) match, as on a real tablet."""
        b = self.base
        self.reset()
        for w, h in ((1180, 820), (820, 1180)):
            with HeadlessChrome(w, h, port=free_port()) as c:
                c.call("Emulation.setTouchEmulationEnabled", enabled=True, maxTouchPoints=1)
                c.open(b + "/", wait=6)
                c.evaluate(NO_DIALOGS)
                self.assertTrue(c.evaluate("matchMedia('(pointer: coarse)').matches"), "touch emulation")
                self.assertEqual(c.evaluate("NAV.test.view()"), "op")
                for box in (None, "lay-btn", "t-mark", "t-goto-menu"):
                    if box:
                        c.evaluate("document.getElementById('%s').click(); 0" % box)
                        c.sleep(0.8)
                    g = json.loads(c.evaluate(TABLET_JS))
                    self.assertEqual(g["small"], [], (w, h, box))
                    self.assertEqual(g["rows"], 1, (w, h, box))                                      # the toolbar in one row
                    self.assertEqual(g["over"], [], (w, h, box))                                     # an open box over STOP, ⚑ or the toolbar
                    self.assertFalse(g["overflow"], (w, h, box))
                    self.assertEqual(c.evaluate(STOP_OVERLAP_JS), [], (w, h, box))
                    if w > h:
                        self.assertGreaterEqual(g["card"][0], g["map"][2] - 1, g)                    # the card right of the map
                    else:
                        self.assertGreaterEqual(g["card"][1], g["map"][3] - 1, g)                    # the card under the map
                    if box:
                        c.evaluate("document.getElementById('%s').click(); 0" % box)
                        c.sleep(0.4)
                shot(c, "tablet_%dx%d" % (w, h))

    @unittest.skipUnless(find_chrome(), "no Chrome")
    def test_8_api_log(self):
        """Every command (not the state polls) and the browser's errors in the API debug log."""
        b = self.base
        with HeadlessChrome(1400, 900, port=free_port()) as c:
            c.open(b + "/", wait=5)
            c.evaluate("setTimeout(function () { throw new Error('prueba de error del navegador'); }, 0); 0")
            c.sleep(1.5)
        api(b, "/api/state")
        with open(self.log_path) as f:
            recs = [json.loads(x) for x in f]
        eps = set(r["endpoint"] for r in recs)
        for e in ("/api/plan", "/api/go", "/api/stop", "/api/resume", "/api/arm", "/api/cancel", "/api/pois",
                  "/api/client_log"):
            self.assertIn(e, eps)
        self.assertNotIn("/api/state", eps)
        go = [r for r in recs if r["endpoint"] == "/api/go"][0]
        self.assertEqual(set(go) >= {"t", "client", "body", "response", "ms", "status"}, True)
        self.assertTrue(any("prueba de error" in json.dumps(r["body"]) for r in recs
                            if r["endpoint"] == "/api/client_log"))
        REPORT["api_log_lines"] = len(recs)


    # ---------------------------------------------------------------------------------------------------- v3
    def card_is(self, c, key, timeout=8.0, want=None):
        end = time.monotonic() + timeout
        while True:
            st = page_state(c)
            if (st["card"]["key"] == key and (want is None or want in json.dumps(st["card"], ensure_ascii=False))) \
                    or time.monotonic() > end:
                return st
            c.sleep(0.4)

    def stops(self, c):
        return c.evaluate("Array.prototype.map.call(document.querySelectorAll('#card-stops li[data-i]'), "
                          "function (li) { return li.querySelector('.lb').textContent; })")

    @unittest.skipUnless(find_chrome(), "no Chrome")
    def test_9_help_everywhere(self):
        """Item 11: every visible control has a help text (tooltip / long press) in several states, desktop and
        phone, short and never a native title; the ⓘ buttons open their text; the current mode is shown; unavailable
        controls say why."""
        self.reset()
        for w, h in ((1400, 900), (390, 844)):
            with HeadlessChrome(w, h, port=free_port()) as c:
                c.open(self.base + "/", wait=6)
                c.evaluate(NO_DIALOGS)
                for what, js in (("idle", None),
                                 ("sections", "['sec-route-opts','sec-robot','sec-modes','sec-details','card-debug'].forEach("
                                              "function (k) { NAV.test.openSection(k, true); }); 0"),
                                 ("menu", "document.getElementById('t-goto-menu').click(); 0"),
                                 ("preview", "NAV.test.gotoClick(%f, %f); 0" % tuple(GOAL)),
                                 ("multi", "NAV.test.multiClicks(%s); 0" % json.dumps(STOPS[:3])),
                                 ("poi", "NAV.test.action('poi_new'); NAV.test.mapClick(%f, %f); "
                                         "document.getElementById('poi-kind').value = 'puerta'; "
                                         "document.getElementById('poi-kind').dispatchEvent(new Event('change')); 0"
                                         % tuple(MID))):
                    if js:
                        c.evaluate(js)
                    c.sleep(2.0)
                    self.assertEqual(c.evaluate("NAV.test.helpAudit()"), [], (w, what))
                    self.assertEqual(c.console, [], (w, what))
                c.evaluate("NAV.test.action('poi_cancel'); NAV.test.view('adv'); NAV.test.openSection('sec-modes', true); 0")
                c.sleep(1.0)
                self.assertIn("Modo actual:", c.evaluate("document.getElementById('mode-now').textContent"))
                c.evaluate("document.querySelector('[data-info=modes]').click(); 0")
                c.sleep(0.5)
                txt = c.evaluate("var b = document.getElementById('help-bubble'); b.hidden ? '' : b.textContent")
                self.assertIn("Grabar mapa", txt)
                # the current mode's button is unavailable and says why when tapped
                off = c.evaluate("var b = document.querySelector('#mode-btns [data-mode=nav]'); "
                                 "[b.getAttribute('aria-disabled'), b.getAttribute('data-why'), NAV.test.help('#mode-btns [data-mode=nav]')]")
                self.assertEqual(off[:2], ["true", "Ya está así."])
                self.assertIn("mantengas L2 o R2.\nAhora no: Ya está así.", off[2])
                if w == 1400:
                    shot(c, "v3_robot_section")

    @unittest.skipUnless(find_chrome(), "no Chrome")
    def test_9b_route_editing(self):
        """Items 1, 2, 7, 9: stop list (✕, ↑↓), add-or-replace prompt, undo (Ctrl+Z), Supr, final heading."""
        b = self.base
        self.reset()
        with HeadlessChrome(1400, 900, port=free_port()) as c:
            c.open(b + "/", wait=6)
            c.evaluate(NO_DIALOGS + " NAV.test.takeControl(); 0")
            c.evaluate("NAV.test.multiClicks(%s); 0" % json.dumps(STOPS))
            st = self.card_is(c, "preview", want="4 paradas")
            self.assertEqual(st["card"]["title"], "Ruta con 4 paradas")
            self.assertEqual(len(self.stops(c)), 4)
            shot(c, "v3_stop_list")
            c.evaluate("document.querySelector('#card-stops [data-stop=del][data-i=\"1\"]').click(); 0")   # ✕ stop 2
            st = self.card_is(c, "preview", want="3 paradas")
            self.assertEqual(c.evaluate("NAV.test.plan().n"), 3)
            p3 = c.evaluate("JSON.stringify(NAV.state.plan.pts.map(function (p) { return p.ll; }))")
            self.assertEqual(json.loads(p3), [STOPS[0], STOPS[2], STOPS[3]])
            c.evaluate("document.querySelector('#card-stops [data-stop=down][data-i=\"0\"]').click(); 0")  # ↓ stop 1
            c.sleep(1.0)
            self.assertEqual(json.loads(c.evaluate("JSON.stringify(NAV.state.plan.pts.map(function (p) { return p.ll; }))")),
                             [STOPS[2], STOPS[0], STOPS[3]])
            # «Volver al laboratorio» while building it: asks, does not replace silently
            c.evaluate("document.getElementById('t-lab').click(); 0")                              # «Volver al lab»
            st = self.card_is(c, "choose")
            self.assertEqual((st["card"]["primary"], st["card"]["secondary"]), ("choose_add", ["choose_replace", "choose_cancel"]))
            self.assertEqual(c.evaluate("NAV.test.plan().n"), 3)                                   # untouched so far
            shot(c, "v3_add_or_replace")
            c.evaluate("NAV.test.action('choose_add'); 0")
            st = self.card_is(c, "preview", want="4 paradas")
            self.assertIn("Laboratorio ARVC", self.stops(c)[-1])
            c.evaluate("NAV.test.key('z', true); 0")                                                # Ctrl+Z
            st = self.card_is(c, "preview", want="3 paradas")
            c.evaluate("document.getElementById('t-lab').click(); 0")
            self.card_is(c, "choose")
            c.evaluate("NAV.test.action('choose_replace'); 0")
            st = self.card_is(c, "preview", want="laboratorio")
            self.assertEqual(c.evaluate("NAV.test.plan().n"), 1)
            c.evaluate("NAV.test.action('undo'); 0")                                                # «Deshacer»
            st = self.card_is(c, "preview", want="3 paradas")
            c.evaluate("NAV.test.key('Delete'); 0")                                                 # Supr: the last
            st = self.card_is(c, "preview", want="2 paradas")
            # final heading on the destination (the handle; here set directly) travels with the route
            c.evaluate("NAV.test.setHeading(90); 0")
            st = self.card_is(c, "preview", want="gira en el sitio a 90")
            self.assertIn("Rumbo final 90", " ".join(self.stops(c)) + c.evaluate("document.getElementById('card-stops').textContent"))
            self.assertEqual(c.evaluate("NAV.test.helpAudit()"), [])
            c.evaluate("NAV.test.primary(); 0")                                                     # ENVIAR (armed)
            wait_state(b, lambda s: s["live"]["mission"].get("state") == "FOLLOWING", 10, "FOLLOWING")
            self.assertEqual(api(b, "/api/state")["live"]["mission"].get("final_yaw_deg"), 90.0)
            self.assertEqual(c.console, [])
        api(b, "/api/cancel", {})

    @unittest.skipUnless(find_chrome(), "no Chrome")
    def test_9c_arming(self):
        """Item 3: disarmed preview = «ARMAR Y ENVIAR» (+ «Enviar en seco»); a dry-run route running: «Armar» pauses,
        arms and resumes (one confirmation); the gate's rule (no arming while driven) is unchanged."""
        b, be = self.base, self.be
        self.reset()
        be.gate.armed = False
        with HeadlessChrome(1400, 900, port=free_port()) as c:
            c.open(b + "/", wait=6)
            c.evaluate(NO_DIALOGS + " NAV.test.takeControl(); 0")
            c.evaluate("NAV.test.gotoClick(%f, %f); 0" % tuple(GOAL))
            st = self.card_is(c, "preview", want="ARMAR Y ENVIAR")
            self.assertEqual(st["card"]["primary"], "arm_go")
            self.assertEqual(st["card"]["secondary"][0], "go_dry")
            shot(c, "v3_preview_disarmed")
            c.evaluate("NAV.test.action('go_dry'); 0")                                               # dry run
            wait_state(b, lambda s: s["live"]["mission"].get("state") == "FOLLOWING", 10, "dry run")
            self.assertFalse(api(b, "/api/state")["live"]["gate"]["armed"])
            r = api(b, "/api/arm", {"armed": True})                                                 # the gate refuses
            self.assertIn("Hay una ruta en marcha", r["message"])
            st = self.card_is(c, "following", want="arm_run")
            self.assertIn("arm_run", st["card"]["secondary"])
            shot(c, "v3_dry_run_arm")
            c.evaluate("NAV.test.action('arm_run'); 0")
            st = wait_state(b, lambda s: s["live"]["gate"].get("armed") is True and
                            s["live"]["mission"].get("state") == "FOLLOWING", 10, "armed and resumed")
            with open(self.log_path) as f:
                rec = [json.loads(x) for x in f if '"/api/arm_and"' in x][-1]
            self.assertEqual(rec["response"]["success"], True)
            api(b, "/api/cancel", {})
            wait_state(b, lambda s: s["live"]["mission"].get("state") == "CANCELED", 5, "canceled")
            be.gate.armed = False
            c.evaluate("NAV.test.gotoClick(%f, %f); 0" % tuple(GOAL))
            self.card_is(c, "preview", want="ARMAR Y ENVIAR")
            c.evaluate("NAV.test.primary(); 0")                                                     # ARMAR Y ENVIAR
            wait_state(b, lambda s: s["live"]["gate"].get("armed") is True and
                       s["live"]["mission"].get("state") == "FOLLOWING", 10, "armed and sent")
            self.assertEqual(c.console, [])
        api(b, "/api/cancel", {})

    @unittest.skipUnless(find_chrome(), "no Chrome")
    def test_9d_control_ownership(self):
        """Item 8: one browser has the control; the other only watches (its controls say why) until «Tomar el
        control» (the first one is told); STOP works from both; a request from a non-owner is refused."""
        b = self.base
        self.reset()
        with HeadlessChrome(1400, 900, port=free_port()) as a, HeadlessChrome(390, 844, port=free_port()) as m:
            a.open(b + "/", wait=6)
            a.evaluate(NO_DIALOGS + " NAV.test.takeControl(); 0")
            m.open(b + "/", wait=6)
            m.evaluate(NO_DIALOGS)
            m.sleep(2.5)
            self.assertTrue(m.evaluate("document.querySelector('#st-ctl .l').textContent").startswith("Solo vista"))
            self.assertEqual(a.evaluate("document.querySelector('#st-ctl .l').textContent"), "Tienes el control")
            m.evaluate("NAV.test.gotoClick(%f, %f); 0" % tuple(GOAL))                               # previews work
            st = self.card_is(m, "preview")
            self.assertIn("take", st["card"]["secondary"])
            self.assertEqual(m.evaluate("document.getElementById('card-primary').getAttribute('aria-disabled')"), "true")
            m.evaluate("NAV.test.primary(); 0")                                                     # says why, no send
            m.sleep(1.0)
            self.assertNotEqual(api(b, "/api/state")["live"]["mission"].get("state"), "FOLLOWING")
            shot(m, "v3_phone_view_only")
            tok = m.evaluate("localStorage.getItem('navClientToken')")
            r = json.loads(http(b + "/api/go", {"waypoints": [GOAL]}, headers={"X-Nav-Client": tok})[2])
            self.assertEqual(r["code"], "not_owner")
            m.evaluate("document.getElementById('stop-btn').click(); 0")                            # STOP: always
            wait_state(b, lambda s: (s["live"]["gate"].get("stop") or {}).get("latched"), 5, "STOP from a viewer")
            api(b, "/api/release", {})
            m.evaluate("NAV.test.takeControl(); 0")
            m.sleep(2.0)
            self.assertEqual(m.evaluate("document.querySelector('#st-ctl .l').textContent"), "Tienes el control")
            self.assertTrue(a.evaluate("document.querySelector('#st-ctl .l').textContent").startswith("Solo vista"))
            self.assertIn("tomó el control", a.evaluate("document.getElementById('toast-container').textContent"))
            shot(a, "v3_desktop_control_lost")
            m.evaluate("NAV.test.primary(); 0")                                                     # now it sends
            wait_state(b, lambda s: s["live"]["mission"].get("state") == "FOLLOWING", 10, "sent by the new owner")
            self.assertEqual(a.console + m.console, [])
        api(b, "/api/cancel", {})
        time.sleep(1.5)                                       # grace: the closed browsers free the control

    @unittest.skipUnless(find_chrome(), "no Chrome")
    def test_9e_husky_and_doors(self):
        """Item 6: battery in the header, the hardware e-stop as a card; items 4 and 5: doors (automatic, glass,
        width warning), points by kind and zoom."""
        b, be = self.base, self.be
        self.reset()
        door = api(b, "/api/pois", {"name": "Entrada Valverde", "kind": "puerta", "door": "auto", "glass": True,
                                    "lat": MID[0], "lon": MID[1], "width_m": 0.72, "heading_deg": 14.0,
                                    "ends": [[MID[0], MID[1] - 4e-6], [MID[0], MID[1] + 4e-6]]})
        self.assertTrue(door["success"])
        self.assertIn("¿Has marcado bien los lados?", door["warn"])
        with HeadlessChrome(1400, 900, port=free_port()) as c:
            c.open(b + "/", wait=6)
            c.evaluate(NO_DIALOGS + " NAV.test.takeControl(); 0")
            c.sleep(2.0)
            self.assertIn("25.", c.evaluate("document.getElementById('st-bat').textContent"))
            c.evaluate("NAV.map.setView([%f, %f], 19.5); 0" % tuple(MID))
            c.sleep(2.0)
            n = c.evaluate("document.querySelectorAll('.poi-icon.kind-puerta.door-auto.glass.warn').length")
            self.assertEqual(n, 1)
            shot(c, "v3_door_glass_narrow")
            c.evaluate("NAV.map.setView([%f, %f], 17); 0" % tuple(MID))
            c.sleep(1.5)
            self.assertEqual(c.evaluate("document.querySelectorAll('.poi-icon.kind-puerta').length"), 1)   # zoomed out too
            # a second door 5 m away: one group when zoomed out, two doors from z19, and the group again on the way out
            near = api(b, "/api/pois", {"name": "Puerta contigua", "kind": "puerta", "lat": MID[0] + 0.000045,
                                        "lon": MID[1], "width_m": 1.5})
            marks = ("[document.querySelectorAll('.poi-icon.kind-puerta').length, "
                     "document.querySelectorAll('.poi-cluster').length, document.querySelectorAll('.poi-icon.kind-home').length]")
            c.evaluate("NAV.map.setView([%f, %f], 18.5); 0" % tuple(MID))
            c.sleep(1.5)
            self.assertEqual(c.evaluate(marks)[:2], [0, 1])
            for z, want in ((19.5, [2, 0]), (17.5, [0, 1]), (16, [0, 1]), (14.5, [0, 1])):
                c.evaluate("NAV.map.setZoom(%s); 0" % z)
                c.sleep(1.2)
                self.assertEqual(c.evaluate(marks)[:2], want, z)
            self.assertEqual(c.evaluate(marks)[2], 1)                                              # the lab: on its own
            c.evaluate("document.querySelector('.poi-cluster').click(); 0")                        # tap: to its points
            c.sleep(1.5)
            self.assertEqual(c.evaluate(marks)[:2], [2, 0])
            api(b, "/api/pois/" + near["poi"]["id"], method="DELETE")
            c.evaluate("NAV.editPoi(%s); 0" % json.dumps(door["poi"]["id"]))
            c.sleep(1.0)
            self.assertFalse(c.evaluate("document.getElementById('poi-warn').hidden"))
            self.assertEqual(c.evaluate("document.querySelectorAll('.door-end').length"), 2)       # sides editable
            self.assertEqual(c.evaluate("document.getElementById('poi-door').value"), "auto")
            self.assertTrue(c.evaluate("document.getElementById('poi-glass').checked"))
            shot(c, "v3_door_edit")
            c.evaluate("NAV.test.action('poi_cancel'); 0")
            be.script(estop=True)
            st = self.card_is(c, "hw_stop_idle", timeout=6)
            self.assertFalse(c.evaluate("document.getElementById('st-estop').hidden"))
            c.evaluate("NAV.test.gotoClick(%f, %f); 0" % tuple(GOAL))
            self.card_is(c, "preview")
            c.evaluate("NAV.test.primary(); 0")
            st = self.card_is(c, "hw_stop", timeout=8)
            self.assertEqual((st["card"]["title"], st["card"]["primary"]), ("Seta de emergencia pulsada", "pause"))
            shot(c, "v3_estop_pressed")
            be.script(estop=False, battery=23.0)
            c.sleep(2.5)
            self.assertEqual(c.evaluate("document.getElementById('st-bat').getAttribute('data-level')"), "bad")
            shot(c, "v3_battery_critical")
            self.assertEqual(c.console, [])
        api(b, "/api/cancel", {})
        api(b, "/api/pois/" + door["poi"]["id"], method="DELETE")
        be.script(battery=25.8)


    @unittest.skipUnless(find_chrome(), "no Chrome")
    def test_9g_narrow_doors_incident(self):
        """nav2: narrow-passage mode card, door waiting / operator confirmation / crossing cards, the long re-route
        card («Rodeo muy largo», accepted from the card), «⚑ Incidencia» (without the black-box
        service the GUI snapshot is still saved: a success, code `partial`), narrow-zone points."""
        b, be = self.base, self.be
        self.reset()
        r = api(b, "/api/incident", {"note": "prueba"})
        self.assertEqual((r["success"], r["code"]), (True, "partial"), r)
        self.assertIn("el grabador de datos del robot no está arrancado", r["message"])
        self.assertTrue(os.path.exists(os.path.join(os.path.dirname(self.log_path), "incident_%s.json" % r["id"])))
        be.script(incident_ok=True)
        r = api(b, "/api/incident", {"note": "prueba 2"})
        self.assertTrue(r["success"], r)
        self.assertIn("Incidencia guardada", r["message"])
        be.script(incident_ok=False)
        self.assertFalse(api(b, "/api/door_confirm", {})["success"])               # no door waited for
        with HeadlessChrome(1400, 900, port=free_port()) as c:
            c.open(b + "/", wait=6)
            c.evaluate(NO_DIALOGS + " window.prompt = function () { return 'nota'; }; NAV.test.takeControl(); 0")
            c.sleep(2.0)
            c.evaluate("NAV.test.gotoClick(%f, %f); 0" % tuple(GOAL))
            self.card_is(c, "preview")
            c.evaluate("NAV.test.primary(); 0")
            self.card_is(c, "following", timeout=8)
            be.script(narrow=True)
            st = self.card_is(c, "narrow", timeout=6)
            self.assertEqual(st["card"]["title"], "Modo estrecho")
            shot(c, "nav2_narrow")
            be.script(narrow=False, door={"name": "Puerta del pasillo", "type": "auto", "glass": True})
            st = self.card_is(c, "door_wait", timeout=6)
            self.assertIn("Puerta del pasillo", st["card"]["title"])
            shot(c, "nav2_door_wait")
            be.script(door={"name": "Puerta del pasillo", "type": "manual", "glass": True, "needs_confirm": True})
            st = self.card_is(c, "door_ask", timeout=6)
            self.assertEqual(st["card"]["primary"], "door_confirm")
            shot(c, "nav2_door_confirm")
            c.evaluate("NAV.test.primary(); 0")
            st = self.card_is(c, "door_cross", timeout=6)
            self.assertIn("Cruzando la puerta", st["card"]["title"])
            shot(c, "nav2_door_cross")
            be.script(door=None)
            self.card_is(c, "following", timeout=6)
            self.assertFalse(api(b, "/api/accept_reroute", {})["success"])          # nothing to accept
            be.script(long_reroute={"length_m": 1074.0, "remaining_m": 104.0})   # re-route over the limit
            st = self.card_is(c, "long_reroute", timeout=6)
            self.assertEqual((st["card"]["key"], st["card"]["primary"]), ("long_reroute", "accept_reroute"))
            self.assertIn("(1074 m)", st["card"]["title"])
            shot(c, "nav2_long_reroute")
            c.evaluate("NAV.test.primary(); 0")
            self.assertEqual(self.card_is(c, "following", timeout=6)["card"]["key"], "following")   # accepted
            c.evaluate("document.getElementById('incident-btn').click(); 0")                   # only the GUI snapshot in the demo
            c.sleep(1.5)
            self.assertIn("Incidencia guardada", c.evaluate("document.getElementById('toast-container').textContent"))
            shot(c, "nav2_incident_partial")
            self.assertEqual(c.console, [])
        api(b, "/api/cancel", {})
        be.script(door=None, narrow=False, long_reroute=None)

    @unittest.skipUnless(find_chrome(), "no Chrome")
    def test_9f_poi_edit_refs_failed(self):
        """Coordinator round 2: explicit point edit mode (banner, unsaved changes asked, Esc in the form cancels),
        reference routes (upload, drawn with numbered legs, never planned), a failed route says what failed and what
        to do (Reintentar / Nuevo destino / sim teleport), the map version is visible."""
        b, be = self.base, self.be
        self.reset()
        F = os.path.join(os.environ.get("NAV_DEV_OUT", "/nonexistent"), "o_sessions/figures/friday_route.geojson")
        if os.path.exists(F):
            with open(F) as f:
                gj = json.load(f)
        else:
            gj = {"type": "FeatureCollection", "features": [{"type": "Feature", "properties": {"kind": "leg"}, "geometry": {
                "type": "LineString", "coordinates": [[MID[1], MID[0]], [GOAL[1], GOAL[0]]]}}]}
        r = api(b, "/api/refroutes", {"name": "friday_route", "geojson": gj})
        self.assertTrue(r["success"], r)
        bad = api(b, "/api/refroutes", {"name": "x", "geojson": {"type": "Point", "coordinates": [0, 0]}})
        self.assertFalse(bad["success"])
        with HeadlessChrome(1400, 900, port=free_port()) as c:
            c.open(b + "/", wait=6)
            c.evaluate(NO_DIALOGS + " NAV.test.takeControl(); 0")
            self.assertIn(be.map_version, c.evaluate("document.getElementById('hd-map').textContent"))
            # reference route: listed, drawn with its numbered legs, no «Ir» / no planning
            c.evaluate("NAV.test.openSection('sec-route-opts', true); 0")
            c.sleep(1.5)
            c.evaluate("NAV.test.showRef('friday_route'); 0")
            c.sleep(2.0)
            self.assertEqual(c.evaluate("NAV.test.refs().shown"), ["friday_route"])
            self.assertEqual(c.evaluate("document.querySelectorAll('.ref-leg').length"), r["route"]["legs"])
            self.assertGreater(c.evaluate("document.querySelectorAll('.ref-arrow').length"), 5)
            shot(c, "v3_reference_route")
            # point edit mode: banner, unsaved changes asked before leaving, Esc in the form cancels
            lab = [p for p in api(b, "/api/pois")["pois"] if p["kind"] == "home"][0]
            c.evaluate("NAV.editPoi(%s); 0" % json.dumps(lab["id"]))
            c.sleep(1.0)
            self.assertIn("Editando: «Laboratorio ARVC»", c.evaluate("document.getElementById('edit-title').textContent"))
            c.evaluate("NAV.test.mapClick(%f, %f); 0" % (lab["lat"] + 0.00002, lab["lon"]))
            c.sleep(0.5)
            self.assertIn("sin guardar", c.evaluate("document.getElementById('edit-title').textContent"))
            shot(c, "v3_poi_edit_banner")
            c.evaluate("window.confirm = function (t) { window.__asked = t; return false; }; "
                       "document.getElementById('t-goto').click(); 0")
            c.sleep(0.5)
            self.assertIn("tiene cambios sin guardar. ¿Descartarlos?", c.evaluate("window.__asked || ''"))      # (17-dic wording: says what each button does)
            self.assertEqual(c.evaluate("NAV.state.ui"), "poi")                       # stayed in the edit
            c.evaluate(NO_DIALOGS + " var n = document.getElementById('poi-name'); n.focus(); "
                       "n.dispatchEvent(new KeyboardEvent('keydown', {key: 'Escape', bubbles: true})); 0")
            c.sleep(0.8)
            self.assertEqual((c.evaluate("NAV.state.ui"), c.evaluate("document.getElementById('edit-banner').hidden")),
                             (None, True))
            self.assertFalse((api(b, "/api/state")["live"]["gate"].get("stop") or {}).get("latched"))   # no STOP
            self.assertAlmostEqual([p for p in api(b, "/api/pois")["pois"] if p["id"] == lab["id"]][0]["lat"],
                                   lab["lat"], places=7)                                  # not saved
            # a failed route: what failed, what to do next
            c.evaluate("NAV.test.gotoClick(%f, %f); 0" % tuple(GOAL))
            self.card_is(c, "preview")
            c.evaluate("NAV.test.primary(); 0")
            wait_state(b, lambda s: s["live"]["mission"].get("state") == "FOLLOWING", 10, "FOLLOWING")
            with be.lock:
                be.state, be.code = "FAILED", "dest_blocked"
            st = self.card_is(c, "failed")
            self.assertEqual(st["card"]["title"], "Ruta fallida: el único camino conocido hasta el destino está bloqueado")
            self.assertIn("Qué puedes hacer", st["card"]["text"])
            self.assertEqual(st["card"]["primary"], "retry")
            self.assertIn("pick_new", st["card"]["secondary"])
            self.assertIn("sim_teleport", st["card"]["secondary"])
            shot(c, "v3_failed_next_steps")
            c.evaluate("NAV.test.action('sim_teleport'); NAV.test.mapClick(%f, %f); NAV.test.mapClick(%f, %f); 0"
                       % (MID[0], MID[1], MID[0] + 0.00002, MID[1]))
            self.card_is(c, "reloc", want="sim_send")
            c.evaluate("NAV.test.primary(); 0")
            c.sleep(1.5)
            pose = api(b, "/api/state")["live"]["pose"]
            self.assertLess(abs(pose["lat"] - MID[0]) + abs(pose["lon"] - MID[1]), 2e-5)
            c.evaluate("NAV.test.primary(); 0")                                               # «Reintentar»
            st = self.card_is(c, "preview")
            self.assertEqual(st["card"]["primary"], "go")
            self.assertEqual(c.evaluate("NAV.test.helpAudit()"), [])
            self.assertEqual(c.console, [])
        api(b, "/api/cancel", {})
        api(b, "/api/refroutes/friday_route", method="DELETE")


    # ---------------------------------------------------------------------------------------------------- v4
    @unittest.skipUnless(find_chrome(), "no Chrome")
    def test_9h_views_and_layers(self):
        """v4 (2026-12-03 GUI round): «Operación» by default on a phone (follows the robot; the developer's controls
        hidden; touch targets >= 44 px), «Avanzado» on a desktop, the choice remembered; ONE «Fondo» (robot map / PNOA /
        OSM / none), «Puntos», the analysis layers only in Avanzado, a legend of what is on the map."""
        b = self.base
        self.reset()
        with HeadlessChrome(390, 844, port=free_port()) as c:
            c.open(b + "/", wait=6)
            c.evaluate(NO_DIALOGS)
            self.assertEqual(c.evaluate("NAV.test.view()"), "op")
            self.assertTrue(c.evaluate("NAV.test.following().follow"))                       # «Seguir robot» on
            for i in ("sec-details", "card-debug", "sec-modes", "btn-arm", "sim-tools", "ref-list"):
                self.assertFalse(c.evaluate(VISIBLE_JS % i), i)
            for i in ("stop-btn", "incident-btn", "t-goto", "t-lab", "t-mark", "lay-btn", "t-center", "help-btn"):
                self.assertTrue(c.evaluate(VISIBLE_JS % i), i)
                w, h = c.evaluate("var r = document.getElementById('%s').getBoundingClientRect(); [r.width, r.height]" % i)
                self.assertGreaterEqual(min(w, h), 44, i)
            c.evaluate("document.getElementById('lay-btn').click(); 0")
            c.sleep(0.5)
            lay = json.loads(c.evaluate("JSON.stringify(NAV.test.layers())"))
            self.assertEqual(c.evaluate("document.querySelectorAll('#lay-panel input[name=lay-base]').length"),
                             4 if c.evaluate("!!NAV_CONFIG.osm_online") else 3)              # «OSM»: with online tiles
            self.assertIn("Puntos marcados", lay["panel"])
            self.assertNotIn("Transitabilidad", lay["panel"])                                 # analysis: Avanzado
            self.assertEqual((lay["base"], lay["on"]["umh"], lay["on"]["conf"], lay["on"]["occ"]), ("umh", True, True, True))
            known = c.evaluate("NAV_ES.layers.legend.conf[0][0]")
            self.assertIn(known, lay["legend"])
            self.assertEqual(c.evaluate(STOP_OVERLAP_JS), [], "layer panel open")
            shot(c, "v4_phone_layers")
            c.evaluate("document.querySelector('#lay-panel input[name=lay-base][value=pnoa]').click(); 0")
            c.sleep(1.0)
            on = json.loads(c.evaluate("JSON.stringify(NAV.test.layers().on)"))
            self.assertEqual((on["pnoa"], on["umh"], on["conf"]), (True, False, True))       # on any background
            c.evaluate("document.querySelector('#lay-panel input[name=lay-base][value=none]').click(); 0")
            c.sleep(0.5)
            on = json.loads(c.evaluate("JSON.stringify(NAV.test.layers().on)"))
            self.assertEqual((on["pnoa"], on["umh"], on["osm"], on["conf"]), (False, False, False, True))
            # «Por dónde puede ir» off: neither drawn nor in the legend, and a tap still plans a route along them
            c.evaluate("document.querySelector('#lay-panel [data-lay=paths]').click(); 0")
            c.sleep(0.5)
            lay = json.loads(c.evaluate("JSON.stringify(NAV.test.layers())"))
            self.assertEqual((lay["paths"], lay["on"]["conf"]), (False, False))
            self.assertNotIn(known, lay["legend"])
            shot(c, "v4_phone_layers_no_paths")
            c.evaluate("NAV.test.mapClick(%f, %f); 0" % tuple(MID))
            self.assertEqual(self.card_is(c, "preview")["card"]["key"], "preview")
            c.evaluate("NAV.test.action('clear'); 0")
            c.sleep(0.5)
            c.evaluate("NAV.map.setView([%f, %f], 18); 0" % (STOPS[0][0], STOPS[0][1]))
            c.sleep(1.0)
            self.assertGreater(c.evaluate("NAV.test.layers().marks"), 0)                     # the lab, at least
            c.evaluate("document.querySelector('#lay-panel [data-lay=points]').click(); 0")
            c.sleep(0.5)
            self.assertEqual(c.evaluate("NAV.test.layers().marks"), 0)
            # «Avanzado» from the foot of the side panel: remembered by this browser; analysis layers appear
            c.evaluate("document.querySelector('.view-switch [data-view=adv]').click(); 0")
            c.sleep(0.8)
            self.assertEqual(c.evaluate("NAV.test.view()"), "adv")
            self.assertTrue(c.evaluate(VISIBLE_JS % "sec-details"))
            c.open(b + "/", wait=5)
            self.assertEqual(c.evaluate("NAV.test.view()"), "adv")
            lay = json.loads(c.evaluate("JSON.stringify(NAV.test.layers())"))
            self.assertEqual((lay["base"], lay["paths"], lay["points"], lay["on"]["conf"]),
                             ("none", False, False, False))                                   # remembered too
            c.evaluate("document.getElementById('lay-btn').click(); 0")
            c.sleep(0.5)
            c.evaluate("document.querySelector('#lay-panel [data-lay=paths]').click(); 0")
            c.sleep(0.5)
            self.assertTrue(c.evaluate("NAV.test.layers().on.conf"))                         # and back
            c.evaluate("document.getElementById('lay-btn').click(); 0")
            c.evaluate("NAV.test.layers({base: 'umh', points: true, adv: {trav: true, cover: true}}); "
                       "document.getElementById('lay-btn').click(); 0")
            c.sleep(1.5)
            lay = json.loads(c.evaluate("JSON.stringify(NAV.test.layers())"))
            self.assertIn("Transitabilidad", lay["panel"])
            self.assertEqual((lay["on"]["trav"], lay["on"]["cover"]), (True, True))
            self.assertIn("no transitable por el suelo (césped, arena)", lay["legend"])               # trav legend
            c.evaluate("NAV.test.view('op'); 0")
            c.sleep(0.5)
            on = json.loads(c.evaluate("JSON.stringify(NAV.test.layers().on)"))
            self.assertEqual((on["trav"], on["cover"]), (False, False))                      # Operación: never
            c.evaluate("NAV.test.layers({adv: {trav: false, cover: false}}); 0")
            self.assertEqual(c.console, [])
        with HeadlessChrome(1400, 900, port=free_port()) as c:
            c.open(b + "/", wait=6)
            self.assertEqual(c.evaluate("NAV.test.view()"), "adv")
            self.assertFalse(c.evaluate("NAV.test.following().follow"))
            self.assertTrue(c.evaluate(VISIBLE_JS % "sec-details"))
            c.evaluate("document.querySelector('.view-switch [data-view=op]').click(); 0")
            c.sleep(0.8)
            self.assertFalse(c.evaluate(VISIBLE_JS % "sec-details"))
            self.assertFalse(c.evaluate("document.getElementById('allow-inferred').checked"))   # Op: driven paths only
            self.assertEqual(c.evaluate("NAV.test.helpAudit()"), [])
            c.evaluate("NAV.test.view('adv'); 0")
            self.assertEqual(c.console, [])

    @unittest.skipUnless(find_chrome(), "no Chrome")
    def test_9i_marking_incident_finish(self):
        """v4: «Marcar → Puerta» = tap one side (A), then the other (B): centre, width and heading from the two taps;
        «Marcar → Obstáculo»; «⚑ Incidencia» always on screen, saved at once (the GUI snapshot even without the black
        box), then «Añadir nota»; «Volver al lab» one tap; stuck 0.9 m from the goal: «Terminar aquí», not a 1 km
        detour."""
        b, be = self.base, self.be
        self.reset()
        with HeadlessChrome(390, 844, port=free_port()) as c:
            c.open(b + "/", wait=6)
            c.evaluate(NO_DIALOGS + " window.prompt = function () { return 'nota de campo'; }; NAV.test.takeControl(); 0")
            c.sleep(1.0)
            # a door: Marcar ▾ → Puerta; the map zooms in; A, then B (1.1 m apart), then the form
            c.evaluate("NAV.map.fire('dragstart'); NAV.map.setView([%f, %f], 19); 0" % tuple(MID))
            c.sleep(1.0)
            c.evaluate("document.getElementById('t-mark').click(); 0")
            c.sleep(0.3)
            self.assertTrue(c.evaluate(VISIBLE_JS % "mark-menu"))
            c.evaluate("document.querySelector('#mark-menu [data-mark=puerta]').click(); 0")
            c.sleep(0.8)
            p = json.loads(c.evaluate("JSON.stringify(NAV.test.poi())"))
            self.assertEqual((p["step"], p["kind"]), ("doorA", "puerta"))
            self.assertGreaterEqual(c.evaluate("NAV.map.getZoom()"), 20)
            self.assertIn("toca un lado", self.card_is(c, "poi_door")["card"]["title"].lower())
            a, bb = [MID[0], MID[1] - 6.3e-6], [MID[0], MID[1] + 6.3e-6]                         # ~1.1 m E-W
            c.evaluate("NAV.test.mapClick(%.8f, %.8f); 0" % tuple(a))
            self.assertEqual(json.loads(c.evaluate("JSON.stringify(NAV.test.poi())"))["step"], "doorB")
            c.evaluate("NAV.test.mapClick(%.8f, %.8f); 0" % tuple(bb))
            c.sleep(0.5)
            p = json.loads(c.evaluate("JSON.stringify(NAV.test.poi())"))
            self.assertEqual(p["step"], "form")
            self.assertAlmostEqual(p["ll"][1], MID[1], places=7)                              # the centre
            c.evaluate("NAV.test.mapClick(%f, %f); 0" % (MID[0] + 1e-5, MID[1]))              # a stray tap: ignored
            self.assertEqual(json.loads(c.evaluate("JSON.stringify(NAV.test.poi().ends)")), [a, bb])
            c.evaluate("document.getElementById('poi-name').value = 'Puerta de prueba'; 0")
            shot(c, "v4_door_sides")
            c.evaluate("NAV.test.primary(); 0")                                                     # «Guardar»
            c.sleep(1.5)
            d = [x for x in api(b, "/api/pois")["pois"] if x["name"] == "Puerta de prueba"][0]
            self.assertEqual(d["kind"], "puerta")
            self.assertAlmostEqual(d["width_m"], 1.1, delta=0.03)
            self.assertAlmostEqual(abs(d["heading_deg"]), 0.0, delta=1.0)                     # the doorway line: E-W
            api(b, "/api/pois/" + d["id"], method="DELETE")
            # an obstacle: Marcar ▾ → Obstáculo, one tap, «Guardar»
            c.evaluate("document.getElementById('t-mark').click(); document.querySelector('#mark-menu [data-mark=obstaculo]').click(); 0")
            c.evaluate("NAV.test.mapClick(%f, %f); 0" % (MID[0] + 2e-5, MID[1]))
            c.sleep(0.5)
            self.assertEqual(c.evaluate("document.getElementById('poi-name').value"), "Obstáculo")
            c.evaluate("NAV.test.primary(); 0")
            c.sleep(1.5)
            o = [x for x in api(b, "/api/pois")["pois"] if x["kind"] == "obstaculo"]
            self.assertEqual(len(o), 1)
            api(b, "/api/pois/" + o[0]["id"], method="DELETE")
            # «⚑ Incidencia»: saved at once; the black box is not running in the demo: the GUI snapshot still is
            c.evaluate("document.getElementById('incident-btn').click(); 0")
            c.sleep(1.5)
            toast = c.evaluate("document.getElementById('toast-container').textContent")
            self.assertIn("Incidencia guardada", toast)
            self.assertNotIn("no disponible", toast)
            c.evaluate("document.querySelector('#toast-container .toast-act').click(); 0")          # «Añadir nota»
            c.sleep(1.0)
            with open(self.log_path) as f:
                recs = [json.loads(x) for x in f]
            inc = [r for r in recs if r["endpoint"] == "/api/incident"][-1]
            self.assertEqual((inc["response"]["success"], inc["response"].get("code")), (True, "partial"))
            note = [r for r in recs if r["endpoint"] == "/api/incident_note"][-1]
            self.assertTrue(note["response"]["success"], note)
            fn = os.path.join(os.path.dirname(self.log_path), "incident_%s.json" % inc["response"]["id"])
            with open(fn) as f:
                self.assertIn("nota de campo", json.load(f)["note"])
            # «Volver al lab»: one tap, a preview to the lab (no pick mode left behind)
            c.evaluate("document.getElementById('t-lab').click(); 0")
            st = self.card_is(c, "preview", want="laboratorio")
            self.assertEqual(st["card"]["primary"], "go")
            self.assertNotEqual(c.evaluate("NAV.test.ui()"), "pick")
            # stuck 0.9 m from the goal with only a 1091 m re-route: «Terminar aquí» first
            c.evaluate("NAV.test.gotoClick(%f, %f); 0" % tuple(GOAL))
            self.card_is(c, "preview")
            c.evaluate("NAV.test.primary(); 0")
            self.card_is(c, "following", timeout=8)
            # a detour around an obstacle: drawn (solid orange) and in the legend while it is driven, then gone
            be.script(detour=3.0)
            self.card_is(c, "following", want="Rodeando un obstáculo")
            lay = json.loads(c.evaluate("JSON.stringify(NAV.test.layers())"))
            self.assertEqual(lay["detour"], "driving")
            self.assertIn("rodeo en marcha (esquiva un obstáculo)", lay["legend"])
            shot(c, "v4_phone_detour")
            self.card_is(c, "following", want="En marcha", timeout=20)
            self.assertIsNone(c.evaluate("NAV.test.layers().detour"))
            be.script(long_reroute={"length_m": 1091.0, "remaining_m": 0.9, "cap_m": 151.0})
            st = self.card_is(c, "near_goal", timeout=6)
            self.assertEqual(st["card"]["primary"], "finish")
            self.assertIn("accept_reroute", st["card"]["secondary"])
            self.assertTrue(c.evaluate(PRIMARY_VISIBLE_JS))
            self.assertEqual(c.evaluate(STOP_OVERLAP_JS), [])
            shot(c, "v4_phone_near_goal")
            c.evaluate("NAV.test.primary(); 0")                                                     # «Terminar aquí»
            wait_state(b, lambda s: s["live"]["mission"].get("state") == "CANCELED", 6, "finished here")
            with open(self.log_path) as f:
                fin = [json.loads(x) for x in f if '"/api/finish"' in x][-1]
            self.assertTrue(fin["response"]["success"])
            self.assertEqual(c.console, [])
        be.script(long_reroute=None)
        api(b, "/api/cancel", {})

    @unittest.skipUnless(find_chrome(), "no Chrome")
    def test_9j_stale_and_sync(self):
        """v4: a 1 s heartbeat; the page greys out and says «Sin datos · N s» 3 s after the last message (the server
        stops emitting here); points, routes and the last route sent are pushed to every browser."""
        b = self.base
        self.reset()
        sio = SocketIOPoller(b)
        names = [e[0] for e in sio.events(3.0)]
        self.assertGreaterEqual(names.count("hb"), 2)
        with HeadlessChrome(1400, 900, port=free_port()) as c, HeadlessChrome(390, 844, port=free_port()) as m:
            c.open(b + "/", wait=6)
            m.open(b + "/", wait=6)
            c.evaluate(NO_DIALOGS + " NAV.test.takeControl(); 0")
            st = json.loads(m.evaluate("JSON.stringify(NAV.test.stale())"))
            self.assertEqual((st["stale"], st["hb"], st["chip"]), (False, True, None))
            # a point saved in one browser appears in the other without reloading
            z = api(b, "/api/pois", {"name": "Punto sincronizado", "kind": "punto", "lat": MID[0], "lon": MID[1]})
            m.sleep(1.5)
            self.assertIn(z["poi"]["id"], m.evaluate("JSON.stringify(NAV.state.pois.map(function (p) { return p.id; }))"))
            api(b, "/api/pois/" + z["poi"]["id"], method="DELETE")
            # the last route sent (with what the page needs to «Reintentar» it) reaches every browser
            c.evaluate("NAV.test.gotoClick(%f, %f); 0" % tuple(GOAL))
            self.card_is(c, "preview")
            c.evaluate("NAV.test.primary(); 0")
            wait_state(b, lambda s: s["live"]["mission"].get("state") == "FOLLOWING", 10, "FOLLOWING")
            m.sleep(1.0)
            lg = json.loads(m.evaluate("JSON.stringify(NAV.test.lastGo())"))
            self.assertEqual((len(lg["ui"]["pts"]), "by" in lg), (1, True))                  # the server's copy
            self.assertIn("last_go", api(b, "/api/state"))
            api(b, "/api/cancel", {})
            # the server stops emitting (WiFi gone / process stalled): grey + «Sin datos · N s» within ~3-4 s
            self.em.running = False
            m.sleep(4.5)
            st = json.loads(m.evaluate("JSON.stringify(NAV.test.stale())"))
            self.assertTrue(st["stale"], st)
            self.assertTrue(st["chip"] and st["chip"].startswith("Sin datos"), st)
            self.assertTrue(m.evaluate("document.body.classList.contains('stale')"))
            self.assertEqual(m.evaluate(STOP_OVERLAP_JS), [])
            self.assertTrue(m.evaluate(VISIBLE_JS % "stop-btn"))                                 # STOP stays usable
            shot(m, "v4_phone_stale")
            self.em.running = True
            self.sio.start_background_task(self.em.run)
            m.sleep(3.0)
            st = json.loads(m.evaluate("JSON.stringify(NAV.test.stale())"))
            self.assertEqual((st["stale"], st["chip"]), (False, None))
            self.assertFalse(m.evaluate("document.body.classList.contains('stale')"))
            self.assertEqual(c.console + m.console, [])


    # ---------------------------------------------------------------------------------------------------- v5
    def latched(self):
        return bool((api(self.base, "/api/state")["live"]["gate"].get("stop") or {}).get("latched"))

    def stops_sent(self):
        if not os.path.exists(self.log_path):
            return 0
        with open(self.log_path) as f:
            return sum('"/api/stop"' in x for x in f)

    @unittest.skipUnless(find_chrome(), "no Chrome")
    def test_9k_boxes_and_esc(self):
        """Every box over the page (the «?» one, an ⓘ, the menus, «Capas») closes with its button, its ✕, a click anywhere
        else and Esc, never sending a STOP; Esc with nothing open is STOP, whatever has the focus; nothing covers STOP."""
        b = self.base
        self.reset()
        with HeadlessChrome(1440, 900, port=free_port()) as c:
            c.open(b + "/", wait=6)
            c.evaluate(NO_DIALOGS + " NAV.test.openSection('sec-robot', true); 0")
            c.sleep(1.0)
            n = self.stops_sent()
            for box, opener, cross in (("help-pop", "#help-btn", "#help-close"), ("help-bubble", "[data-info=arm]", "#bubble-close"),
                                       ("goto-menu", "#t-goto-menu", None), ("mark-menu", "#t-mark", None), ("lay-panel", "#lay-btn", None)):
                for how in ("its button", "✕", "outside", "another control", "the map", "Esc"):
                    if how == "✕" and not cross:
                        continue
                    click(c, opener)
                    self.assertTrue(c.evaluate(VISIBLE_JS % box), box)
                    self.assertFalse(overlap(c, "#" + box, "#stop-btn"), box)
                    if how == "Esc":
                        press(c, "Escape")
                    else:
                        click(c, {"its button": opener, "✕": cross, "outside": "#card-title", "another control": "#btn-theme",
                                  "the map": (300, 650)}[how])
                    self.assertFalse(c.evaluate(VISIBLE_JS % box), (box, how))
                    self.assertFalse(c.evaluate("!!NAV.state.plan"), (box, how))             # that click on the map only closed it
            self.assertEqual((self.stops_sent(), self.latched()), (n, False))                          # not one STOP
            click(c, "#help-btn")
            shot(c, "v5_help")
            click(c, "#stop-btn", 1.0)                                                       # STOP works with a box open
            self.assertTrue(self.latched())
            api(b, "/api/release", {})
            click(c, (300, 650), 1.5)
            self.assertTrue(c.evaluate("!!NAV.state.plan"))                                  # nothing open: a destination again
            c.evaluate("NAV.test.action('clear'); NAV.test.openSection('sec-route-opts', true); 0")
            # Esc with nothing open: STOP, also with the focus on a button, a checkbox or a closed list, and with a passive text
            for what in ("document.activeElement.blur()", "document.getElementById('btn-arm').focus()",
                         "document.getElementById('allow-inferred').focus()", "document.getElementById('max-speed').focus()"):
                c.evaluate(what + "; 0")
                press(c, "Escape", 0.8)
                self.assertTrue(self.latched(), what)
                api(b, "/api/release", {})
            move(c, *at(c, "#t-lab"), wait=1.2)
            self.assertTrue(c.evaluate(VISIBLE_JS % "help-bubble"))
            press(c, "Escape", 0.8)
            self.assertTrue(self.latched(), "Esc with a passive text")
            api(b, "/api/release", {})
            # writing: the first Esc leaves the field, the next one is STOP
            c.evaluate("document.getElementById('search').focus(); 0")
            press(c, "Escape", 0.8)
            self.assertEqual((self.latched(), c.evaluate("document.activeElement.tagName")), (False, "BODY"))
            press(c, "Escape", 0.8)
            self.assertTrue(self.latched())
            self.assertEqual(c.console, [])
        api(b, "/api/release", {})

    @unittest.skipUnless(find_chrome(), "no Chrome")
    def test_9l_explanations(self):
        """The text of a control: after resting on it, beside it and inside the window, gone on leaving, clicking or when
        its menu closes. With a finger: a long press; a tap closes it; STOP held down is a STOP, not its help."""
        b = self.base
        self.reset()
        shown = VISIBLE_JS % "help-bubble"
        with HeadlessChrome(1440, 900, port=free_port()) as c:
            c.open(b + "/", wait=6)
            c.evaluate(NO_DIALOGS)
            for sel in ("#t-goto", "#stop-btn", "#incident-btn", "#help-btn", "#st-bat", "#vt-gnss", "#sum-robot", "#t-center", "#lay-btn"):
                move(c, 700, 500)
                move(c, *at(c, sel), wait=0.25)
                self.assertFalse(c.evaluate(shown), sel)                                      # not at once
                c.sleep(0.9)
                self.assertTrue(c.evaluate(shown), sel)
                self.assertEqual(c.evaluate("document.getElementById('bubble-text').textContent"), c.evaluate("NAV.test.help('%s')" % sel))
                self.assertFalse(overlap(c, "#help-bubble", sel), sel)
                if sel != "#stop-btn":
                    self.assertFalse(overlap(c, "#help-bubble", "#stop-btn"), sel)
                r = c.evaluate("(function () { var r = document.getElementById('help-bubble').getBoundingClientRect(); return [r.left, r.top, r.right, r.bottom]; })()")
                self.assertTrue(r[0] >= 0 and r[1] >= 0 and r[2] <= 1440 and r[3] <= 900, (sel, r))
                move(c, 700, 500)
                self.assertFalse(c.evaluate(shown), sel)
            move(c, *at(c, "#t-goto-menu"), wait=1.2)
            self.assertTrue(c.evaluate(shown))
            click(c, "#t-goto-menu", 1.3)
            self.assertFalse(c.evaluate(shown))                                               # none stays after clicking
            move(c, *at(c, "#goto-menu [data-goto=multi]"), wait=1.2)
            self.assertTrue(c.evaluate(shown))
            self.assertFalse(overlap(c, "#help-bubble", "#goto-menu"))                        # beside the whole menu
            shot(c, "v5_menu_text")
            click(c, "#goto-menu [data-goto=multi]", 1.3)
            self.assertFalse(c.evaluate(shown))                                               # gone with its menu
            c.evaluate("NAV.test.action('pick_cancel'); 0")
            # an ⓘ text goes along with its control when the panel scrolls or the window changes, until that is out of view
            c.evaluate("NAV.test.view('adv'); ['sec-robot', 'sec-modes', 'sec-details', 'card-debug'].forEach(function (k) { NAV.test.openSection(k, true); }); 0")
            at(c, "[data-info=arm]")
            c.sleep(1.0)
            click(c, "[data-info=arm]", 0.5)
            gap = ("document.getElementById('bubble-text').getBoundingClientRect().top - "
                   "document.querySelector('[data-info=arm]').getBoundingClientRect().top")
            g0 = c.evaluate(gap)
            self.assertTrue(c.evaluate(shown))
            c.evaluate("document.getElementById('side').scrollBy(0, 40); 0")
            c.sleep(0.5)
            self.assertTrue(c.evaluate(shown))
            self.assertAlmostEqual(c.evaluate(gap), g0, delta=2)
            c.evaluate("window.dispatchEvent(new Event('resize')); 0")
            self.assertTrue(c.evaluate(shown))
            c.evaluate("document.getElementById('side').scrollTop = 1e5; 0")
            c.sleep(0.5)
            self.assertFalse(c.evaluate(shown))
            # a notice does not take the click of what is under it
            c.evaluate("document.querySelector('[aria-disabled=true]').click(); 0")
            c.sleep(0.6)                                                                      # it slides in
            self.assertIs(c.evaluate("(function () { var t = document.querySelector('.toast'), r = t.getBoundingClientRect();"
                                     " return !document.elementFromPoint(r.left + r.width / 2, r.top + r.height / 2).closest('.toast'); })()"), True)
            self.assertEqual(c.console, [])
        with HeadlessChrome(390, 844, port=free_port()) as c:
            c.call("Emulation.setTouchEmulationEnabled", enabled=True, maxTouchPoints=1)
            c.open(b + "/", wait=6)
            c.evaluate(NO_DIALOGS)
            for sel in ("#t-lab", "#vt-gnss", "#st-loc"):
                touch(c, sel, hold=0.9)
                self.assertTrue(c.evaluate(shown), sel)
                self.assertFalse(overlap(c, "#help-bubble", "#stop-btn"), sel)
                self.assertFalse(c.evaluate("!!NAV.state.plan"), sel)                         # the press did not act
                touch(c, (250, 300))
                self.assertEqual((c.evaluate(shown), c.evaluate("!!NAV.state.plan")), (False, False), sel)
            touch(c, (250, 300), wait=1.5)
            self.assertTrue(c.evaluate("!!NAV.state.plan"))                                   # the next tap is not swallowed
            c.evaluate("NAV.test.action('clear'); 0")
            touch(c, "#help-btn")
            self.assertFalse(overlap(c, "#help-pop", "#stop-btn"))
            shot(c, "v5_phone_help")
            touch(c, "#help-btn")
            self.assertFalse(c.evaluate(VISIBLE_JS % "help-pop"))
            touch(c, "#stop-btn", hold=0.9, wait=0.8)
            self.assertEqual((self.latched(), c.evaluate(shown)), (True, False))
            self.assertEqual(c.console, [])
        api(b, "/api/release", {})

    @unittest.skipUnless(find_chrome(), "no Chrome")
    def test_9m_basic_view_strip(self):
        """«Operación» on a phone, without opening anything: the speed and its limit, the trigger held, why it goes slowly,
        what is left, GNSS, the map session, the battery in volts. Two triggers, and one as before."""
        b, be = self.base, self.be
        self.reset()

        def why(text, timeout=6.0):
            end = time.monotonic() + timeout
            while c.evaluate("document.getElementById('vt-why').hidden ? '' : document.getElementById('vt-why').textContent") != text:
                self.assertLess(time.monotonic(), end, (text, vital(c, "speed", "limit", "why")))
                c.sleep(0.3)
        with HeadlessChrome(390, 844, port=free_port()) as c:
            c.open(b + "/", wait=6)
            c.evaluate(NO_DIALOGS)
            self.assertEqual(c.evaluate("NAV.test.view()"), "op")
            self.assertEqual(vital(c, "speed", "limit", "left", "time"), ["0.00 m/s", "R2 pulsado", "—", "sin ruta"])
            self.assertEqual(vital(c, "gnss", "gnss2", "rec"), ["RTK fijo", "± 2 cm", "Grabando"])
            self.assertRegex(c.evaluate("document.getElementById('st-bat').textContent"), r"^🔋 25\.\d V$")     # volts: the Husky's % is wrong
            c.evaluate("NAV.test.gotoClick(%f, %f); 0" % tuple(GOAL))
            self.assertIn("con R2, ", self.card_is(c, "preview")["card"]["text"])                  # the time with each trigger
            c.evaluate("NAV.test.primary(); 0")
            self.card_is(c, "following")
            c.sleep(3.0)
            v = vital(c, "speed", "limit", "left", "time", "why")
            self.assertRegex(v[0], r"^0\.[67]\d m/s$")
            self.assertEqual((v[1], v[4]), ("R2 · máx. 0.70", ""))
            self.assertRegex(v[2] + v[3], r"^1\d\d m~\d min$")
            be.script(fast=False, gnss=(2, 3.6))
            why("Máx. 0.30 m/s: L2 va despacio; R2, rápido")
            self.assertEqual(vital(c, "limit", "gnss", "gnss2"), ["L2 · máx. 0.30", "RTK flotante", "± 4 m"])
            shot(c, "v5_phone_slow_trigger")
            be.script(fast=True, ground="seen", gnss=(0, 4.4))
            why("Máx. 0.30 m/s: camino no recorrido")
            be.script(ground="driven", narrow=True, gnss=(-1, 0.0))
            why("Máx. 0.25 m/s: paso estrecho")
            self.assertEqual(vital(c, "gnss"), ["Sin señal"])
            r = be.route
            k = r.index_at(min(be.s + 3.0, r.length))
            be.script(narrow=False, person=(r.x[k] + 1.7, r.y[k] + 1.7))
            end = time.monotonic() + 6
            while "persona u obstáculo a " not in vital(c, "why")[0]:
                self.assertLess(time.monotonic(), end, vital(c, "why"))
                c.sleep(0.2)
            be.script(person=None)
            for e in c.evaluate("Array.prototype.map.call(document.querySelectorAll('.vit > *'), function (e) { return [e.id, e.scrollWidth - e.clientWidth]; })"):
                self.assertLessEqual(e[1], 0, e)                                                  # no text cut at 390 px
            self.assertEqual(c.evaluate(STOP_OVERLAP_JS), [])
            be.script(deadman=False)
            st = self.card_is(c, "deadman")["card"]
            self.assertEqual(st["title"], "Mantén pulsado L2 o R2")
            self.assertIn("L2 = despacio (0,3 m/s) · R2 = rápido (0,7 m/s)", st["text"])
            self.assertIn("L2 = despacio (0,3 m/s) · R2 = rápido (0,7 m/s)", c.evaluate("document.getElementById('help-triggers').textContent"))
            fast, be.gate.p["deadman_fast_axis"] = be.gate.p["deadman_fast_axis"], -1                  # a robot with one speed
            try:
                st = self.card_is(c, "deadman", want='"Mantén pulsado L2"')["card"]
                self.assertEqual(st["title"], "Mantén pulsado L2")
                self.assertNotIn("R2", st["text"] + c.evaluate("document.getElementById('help-pop').textContent"))
            finally:
                be.gate.p["deadman_fast_axis"] = fast
            self.assertEqual(c.console, [])
        self.reset()

    def test_9n_lidar_layer(self):
        """«LiDAR» in «Capas»: off by default and nothing subscribed; on, the near zone drawn by height (2 Hz) with its
        legend; off again (or the page gone), the backend lets the topic go."""
        b, be = self.base, self.be
        self.reset()
        with HeadlessChrome(1400, 900, port=free_port()) as c:
            c.open(b + "/", wait=6)
            c.evaluate("document.getElementById('lay-btn').click(); 0")
            c.sleep(0.5)
            lay = json.loads(c.evaluate("JSON.stringify(NAV.test.layers())"))
            self.assertIn("LiDAR (alrededor del robot)", lay["panel"])
            self.assertEqual((lay["lidar"], lay["on"]["lidar"], bool(getattr(be, "lidar_on", False))), (False, False, False))
            c.evaluate("document.querySelector('#lay-panel [data-lay=lidar]').click(); 0")
            end = time.monotonic() + 8.0
            while not c.evaluate("NAV.test.layers().on.lidar"):
                self.assertLess(time.monotonic(), end, "no LiDAR image")
                c.sleep(0.3)
            self.assertTrue(be.lidar_on)
            lay = json.loads(c.evaluate("JSON.stringify(NAV.test.layers())"))
            self.assertIn("30-60 cm", lay["legend"])
            c.evaluate("NAV.test.follow(NAV.map.getMaxZoom()); 0")
            c.sleep(1.0)
            shot(c, "v6_lidar_layer")
            c.evaluate("document.querySelector('#lay-panel [data-lay=lidar]').click(); 0")
            c.sleep(1.0)
            self.assertEqual((c.evaluate("NAV.test.layers().on.lidar"), be.lidar_on), (False, False))
            self.assertEqual(c.console, [])
        self.reset()


# ======================================================================================================== simulation
@unittest.skipUnless(SIM, "NAV_GUI_SIM not set (sim_run.sh interactive with NAV_GUI_PORT)")
class Sim(unittest.TestCase):
    """One sequence (the tests share the running simulation): numbered to run in order."""

    @classmethod
    def setUpClass(cls):
        import rospy
        from std_msgs.msg import String
        rospy.init_node("nav_gui_smoke", anonymous=True, disable_signals=True)
        cls.pub = rospy.Publisher("/sim/command", String, queue_size=5, latch=False)
        time.sleep(1.0)
        cls.base = SIM.rstrip("/")
        api(cls.base, "/api/cancel", {})
        api(cls.base, "/api/release", {})
        for _ in range(3):              # the S1 start (the route to GOAL is 135 m), wherever an earlier session left it
            cls.pub.publish(String(data=json.dumps({"teleport": [93.0, -27.2, -2.967], "clear_people": True,
                                                    "estop": False, "deadman": True})))
            time.sleep(0.1)
        time.sleep(3.0)

    def sim(self, **cmd):
        from std_msgs.msg import String
        for _ in range(3):
            self.pub.publish(String(data=json.dumps(cmd)))
            time.sleep(0.1)

    @contextlib.contextmanager
    def browser(self, w=1400, h=900):
        with HeadlessChrome(w, h, port=free_port()) as c:
            c.open(self.base + "/", wait=5)
            c.evaluate(NO_DIALOGS + " NAV.test.takeControl(); 0")      # each test is a new browser (control lease)
            c.sleep(0.5)
            yield c

    def follow(self, c, zoom=19.5, debug=False):
        c.evaluate("NAV.test.follow(%s); NAV.test.openSection('card-debug', %s); 0" % (
            zoom, "true" if debug else "false"))
        c.sleep(3)

    def card(self, c, key, primary, what, timeout=10.0, want=None):
        end = time.monotonic() + timeout
        while True:
            st = page_state(c)
            if (st["card"]["key"] == key and (want is None or want in json.dumps(st["card"], ensure_ascii=False))) \
                    or time.monotonic() > end:
                break
            c.sleep(0.5)
        self.assertEqual((st["card"]["key"], st["card"]["primary"]), (key, primary), (what, st["card"]))
        self.assertEqual(english(st["text"]), [], (what, st["card"]))
        self.assertEqual(c.evaluate(STOP_OVERLAP_JS), [], what)
        return st

    def test_1_idle(self):
        st = wait_state(self.base, lambda s: s["live"]["loc"].get("status") == "OK" and s["live"].get("pose"), 60, "idle")
        self.assertIn(st["live"]["mission"].get("state"), ("IDLE", "CANCELED", "SUCCEEDED", "FAILED", None))  # no route
        with self.browser() as c:
            c.sleep(2)
            self.assertEqual(c.console, [])
            s = page_state(c)
            self.assertEqual((s["conn_lost"], s["loc"]), (False, "Localizado"))
            self.card(c, s["card"]["key"], None, "idle")
            shot(c, "idle")

    def test_2_preview_and_drive(self):
        api(self.base, "/api/arm", {"armed": True})
        with self.browser() as c:
            c.evaluate("NAV.test.gotoClick(%f, %f); 0" % tuple(FAR))          # off the known ground: moved onto it
            st = self.card(c, "preview", "go", "far click")
            self.assertIn(far_note(self.base), [x["text"] for x in st["card"]["lines"]])
            shot(c, "route_preview_far_click")
            c.evaluate("NAV.test.action('clear'); 0")                          # «Quitar», then the real goal
            c.sleep(1.0)
            c.evaluate("NAV.test.gotoClick(%f, %f); 0" % tuple(GOAL))
            st = self.card(c, "preview", "go", "preview")
            self.assertEqual([x for x in st["card"]["lines"] if "marcaste" in x["text"]], [])
            shot(c, "route_preview")
            c.evaluate("NAV.test.primary(); 0")                                # ENVIAR RUTA
            st = wait_state(self.base, lambda s: s["live"]["mission"].get("state") == "FOLLOWING" and
                            (s["live"]["mission"].get("progress_m") or 0) > 15, 90, "driving 15 m")
            self.assertEqual(st["live"]["mission"]["state"], "FOLLOWING")
            self.follow(c)
            self.card(c, "following", "pause", "following")
            self.assertEqual(c.console, [])
            shot(c, "driving")

    def gui_cpu(self):
        from xmlrpc.client import ServerProxy
        from nav_gui.health import node_pids, proc_cpu
        pid = node_pids(ServerProxy(os.environ["ROS_MASTER_URI"]), {"/nav_gui"}).get("/nav_gui")
        return (lambda: proc_cpu(pid)[0]) if pid else (lambda: float("nan"))

    def test_3_bandwidth_and_cpu(self):
        if os.environ.get("NAV_GUI_SMOKE_QUICK"):
            self.skipTest("NAV_GUI_SMOKE_QUICK")
        cpu = self.gui_cpu()
        c0, t0 = cpu(), time.monotonic()
        time.sleep(30.0)                                       # driving, no browser connected
        idle = (cpu() - c0) / (time.monotonic() - t0)
        sio = SocketIOPoller(self.base)
        sio.events(2.0)
        b0, c0, t0 = sio.bytes, cpu(), time.monotonic()
        sio.events(60.0)
        dt = time.monotonic() - t0
        kbs = (sio.bytes - b0) / dt / 1000.0
        h = api(self.base, "/api/state")["health"]
        REPORT["bandwidth_driving"] = {"socket_kB_s": round(kbs, 2), "window_s": round(dt, 1), "events": sio.counts,
                                       "bytes_by_event": sio.sizes, "server": h.get("traffic")}
        REPORT["gui_cpu_cores"] = {"no_browser": round(idle, 3), "one_client": round((cpu() - c0) / dt, 3)}
        self.assertLess(kbs, 50.0)

    def ahead_on_route(self, dist):
        """Map xy of the active route `dist` m ahead of the robot's progress (lat/lon -> map with the robot's pose as
        the local reference: equirectangular, cm-accurate over tens of metres)."""
        s = api(self.base, "/api/state")
        p, prog = s["live"]["pose"], s["live"]["mission"].get("progress_m") or 0.0
        C = s["route"]["geojson"]["features"][0]["geometry"]["coordinates"]
        k = math.cos(math.radians(p["lat"]))
        xy = [(p["x"] + (lon - p["lon"]) * 111320 * k, p["y"] + (lat - p["lat"]) * 110540) for lon, lat in C]
        acc = 0.0
        for a, b in zip(xy[:-1], xy[1:]):
            acc += math.hypot(b[0] - a[0], b[1] - a[1])
            if acc >= prog + dist:
                return list(b)
        return list(xy[-1])

    def test_4_person_on_route(self):
        self.sim(person=self.ahead_on_route(9.0), radius=0.4)
        st = wait_state(self.base, lambda s: s["live"]["mission"].get("state") in ("DETOUR", "BLOCKED"), 40,
                        "detour / blocked")
        REPORT["person_state"] = st["live"]["mission"]["state"]
        with self.browser() as c:
            self.follow(c, 20)
            s = page_state(c)
            self.assertIn(s["card"]["key"], ("following", "blocked", "stuck"))
            self.assertEqual(english(s["text"]), [])
            shot(c, "person_" + st["live"]["mission"]["state"].lower())
        wait_state(self.base, lambda s: s["live"]["mission"].get("state") == "FOLLOWING", 120, "back on the route")
        self.sim(clear_people=True)

    def test_5_localization_lost(self):
        with self.browser() as c:                              # the page first: LOST only lasts 20 s
            self.follow(c)
            self.sim(loc="LOST", duration=20)
            st = wait_state(self.base, lambda s: s["live"]["mission"].get("state") == "STOPPED_LOCALIZATION", 10,
                            "LOST")
            self.assertEqual(st["live"]["why"][0]["level"], "bad")
            self.card(c, "loc_lost", "relocalize", "localization lost")
            shot(c, "stopped_lost")
        wait_state(self.base, lambda s: s["live"]["mission"].get("state") == "FOLLOWING", 40, "resumed after OK")

    def test_6_deadman(self):
        self.sim(deadman=False)
        st = wait_state(self.base, lambda s: s["live"]["mission"].get("state") == "HELD", 10, "HELD")
        self.assertTrue(any(w["code"] == "deadman" for w in st["live"]["why"]))
        time.sleep(3)
        with self.browser() as c:
            self.follow(c)
            st = self.card(c, "deadman", None, "dead-man released")
            self.assertTrue(st["card"]["title"].startswith("Mantén pulsado L2"))             # «L2 o R2» with two speeds
            shot(c, "stopped_deadman")
        self.sim(deadman=True)
        wait_state(self.base, lambda s: s["live"]["mission"].get("state") == "FOLLOWING", 10, "dead-man held again")

    def test_6b_takeover_and_deadman_repress(self):
        self.sim(joystick=3.0)                                 # L1 + stick: twist_mux gives the joystick priority
        st = wait_state(self.base, lambda s: s["live"]["mission"].get("state") == "PAUSED", 15, "paused by takeover")
        self.assertEqual(st["live"]["mission"]["paused_by"], "joystick")
        time.sleep(3)
        st = api(self.base, "/api/state")["live"]
        self.assertEqual(st["mission"]["state"], "PAUSED")       # L2 still held: no restart by surprise
        self.assertIn("paused_joy", [w["code"] for w in st["why"]])
        with self.browser() as c:
            self.follow(c)
            self.card(c, "paused_joy", "resume", "paused after takeover")
            shot(c, "paused_takeover")
        self.sim(deadman=False)                                  # release L2 ...
        time.sleep(1.0)
        self.sim(deadman=True)                                   # ... and press it again: continues
        wait_state(self.base, lambda s: s["live"]["mission"].get("state") == "FOLLOWING", 15, "resumed by L2")

    def test_7_stop_latched(self):
        with self.browser() as c:
            self.follow(c)
            c.evaluate("document.getElementById('stop-btn').click(); 0")
            st = wait_state(self.base, lambda s: (s["live"]["gate"].get("stop") or {}).get("latched"), 5, "STOP")
            self.assertEqual(st["live"]["gate"]["reason"], "stop_latched")
            st = wait_state(self.base, lambda s: (s["live"].get("speed") or {}).get("v", 1) < 0.05, 5, "stopped")
            self.assertEqual(st["live"]["mission"]["state"], "PAUSED")
            c.sleep(2)
            s = self.card(c, "stop", "resume", "STOP latched")
            self.assertIn("ACTIVO", s["stop"])
            shot(c, "stop_latched")
        # the joystick is not locked out: nobody publishes twist_mux's e_stop lock
        import rosgraph
        pubs, _, _ = rosgraph.Master("/nav_gui_smoke").getSystemState()
        self.assertEqual([n for t, n in pubs if t == "/e_stop"], [])
        self.assertTrue(api(self.base, "/api/resume", {})["success"])
        wait_state(self.base, lambda s: s["live"]["mission"].get("state") == "FOLLOWING", 15, "resumed after STOP")

    def test_8_relocalize(self):
        st = api(self.base, "/api/state")["live"]["pose"]
        with self.browser() as c:
            self.follow(c, 20)
            c.evaluate("NAV.test.openSection('sec-robot', true); 0")
            c.evaluate("document.querySelector('#sec-robot [data-action=relocalize]').click(); "
                       "NAV.test.mapClick(%f, %f); NAV.test.mapClick(%f, %f); 0"
                       % (st["lat"], st["lon"], st["lat"] + 0.00002, st["lon"] - 0.00004))
            self.card(c, "reloc", "reloc_send", "relocalize")
            shot(c, "relocalize")
            c.evaluate("NAV.test.primary(); 0")
            wait_state(self.base, lambda s: s["live"]["loc"].get("status") in ("LOST", "DEGRADED"), 10, "relocalizing")
        wait_state(self.base, lambda s: s["live"]["mission"].get("state") == "FOLLOWING", 40, "resumed after reloc")

    def test_9_phone(self):
        if api(self.base, "/api/state")["live"]["mission"].get("state") != "FOLLOWING":     # the route may have ended
            api(self.base, "/api/go", {"waypoints": [MID]})
            wait_state(self.base, lambda s: s["live"]["mission"].get("state") == "FOLLOWING", 60, "following")
        with self.browser(390, 844) as c:
            c.sleep(3)
            s = page_state(c)
            self.assertFalse(s["overflow"], s["card"])
            self.assertEqual(c.evaluate(STOP_OVERLAP_JS), [])
            self.assertTrue(c.evaluate(PRIMARY_VISIBLE_JS), s["card"])            # «Pausa» while following
            self.assertEqual(c.console, [])
            shot(c, "phone")
        api(self.base, "/api/cancel", {})
        page = http(self.base + "/")[2].decode()
        log = json.loads(page.split("window.NAV_CONFIG = ")[1].split(";</script>")[0])["api_log"]
        if os.path.exists(log):                                # the GUI runs on this PC: its API log has the commands
            with open(log) as f:
                eps = set(json.loads(x)["endpoint"] for x in f)
            for e in ("/api/plan", "/api/go", "/api/stop", "/api/resume", "/api/relocalize", "/api/cancel"):
                self.assertIn(e, eps)
            REPORT["sim_api_log"] = log


if __name__ == "__main__":
    try:
        unittest.main()
    finally:
        if os.environ.get("GUI_SMOKE_REPORT") and REPORT:
            with open(os.environ["GUI_SMOKE_REPORT"], "w") as f:
                json.dump(REPORT, f, indent=1)
