"""Flask + Flask-SocketIO application of the navigation GUI (no ROS here; the back end gives the data and runs the
commands): the page, the map version's web products (static, cached once by the browser), the REST commands and the
Socket.IO emitter that sends only what changed.

Back-end interface (ros_backend.RosBackend, dummy_backend.DummyBackend):
  model (model.NavModel), map_root, map_version, web_meta (products/web/meta.json or None), config (dict for the page)
  tick(now)                         called by the emitter at 4 Hz (poll TF, mode state...)
  occ_payload()                     latest local occupancy payload (livemap.occupancy_payload) or None
  set_lidar(on), lidar_payload()    optional: the «LiDAR» layer (livemap.lidar_payload), wanted / built only while
                                    some page shows it
  health_extra()                    CPU per node, disks... (dict merged into the health payload)
  mode_status(), mode_start(mode), mode_stop()
  router, enu                       the version's planner (nav_bringup.grid_router.load_router, None until loaded)
                                    and EnuFrame: destinations are snapped with it (goals.py) before planning
  plan(req), go(req)                req: {waypoints: [[lat, lon], ...] | route_geojson | edge_ids + map_version,
                                    allow_inferred}; -> {success, message, route (GeoJSON), length_m, ...}
  pause(), resume(), cancel(), stop(), release(), arm(bool), relocalize(lat, lon, yaw_deg | None)
Every command returns {"success": bool, "message": str, [code], ...}; the page gets the Spanish wording (wording()) and
the back end's own message as "detail". Every /api command is also appended to the API debug log (apilog.py).

Socket.IO events: full (on connect), live, route, trail, event, occ, health, control, mode, hb (every second: the
page's stale-data watchdog), lastgo (the last route sent, for «Reintentar» in every browser), sync {what: pois |
routes | refs} (another browser changed them: reload), lidar (2 Hz, only to the pages that sent lidar {on: true}).

Control ownership (control.py): the commands in CONTROLLED are accepted only from the browser that has the control
(token in the X-Nav-Client header; the first command takes a free lease); the others get code "not_owner" until they
POST /api/control {action: take}. STOP (/api/stop) is never subject to it.
"""
import gzip
import json
import os
import threading
import time
from urllib.parse import unquote

from flask import Flask, Response, abort, g, jsonify, render_template, request, send_from_directory
from flask_socketio import SocketIO, join_room, leave_room

from nav_bringup.grid_router import load_perimeter
from nav_gui import basemap
from nav_gui.apilog import ApiLog, summarize_body, summarize_response
from nav_gui.control import ControlLease
from nav_gui.goals import Destinations, eta_s, planner_failure
from nav_gui.listen import listen_host
from nav_gui.model import clean
from nav_gui.pois import PoiStore
from nav_gui.refroutes import RefRoutes
from nav_gui.routes_store import RouteStore, route_request

HERE = os.path.dirname(os.path.abspath(__file__))
EMPTY_PNG = bytes.fromhex("89504e470d0a1a0a0000000d49484452000000010000000108060000001f15c4890000000b49444154789c"
                          "6360000200000500017a5eab3f0000000049454e44ae426082")       # 1x1 transparent


class Traffic(object):
    """Bytes emitted per Socket.IO event (payload size; every connected browser receives the same broadcast)."""

    def __init__(self, window_s=10.0):
        self.window = window_s
        self.items = []            # (t, channel, bytes)
        self.total = {}

    def add(self, channel, n, t=None):
        t = time.monotonic() if t is None else t
        self.items.append((t, channel, n))
        self.total[channel] = self.total.get(channel, 0) + n
        while self.items and t - self.items[0][0] > self.window:
            self.items.pop(0)

    def rates(self, t=None):
        t = time.monotonic() if t is None else t
        by = {}
        for ti, ch, n in self.items:
            if t - ti <= self.window:
                by[ch] = by.get(ch, 0) + n
        kbps = {ch: round(n / self.window / 1000.0, 2) for ch, n in by.items()}
        return {"kB_s": round(sum(by.values()) / self.window / 1000.0, 2), "by_event_kB_s": kbps,
                "total_kB": {ch: round(n / 1000.0, 1) for ch, n in self.total.items()}}


def payload_size(obj):
    if isinstance(obj, (bytes, bytearray)):
        return len(obj)
    if isinstance(obj, dict):
        b = sum(len(v) for v in obj.values() if isinstance(v, (bytes, bytearray)))
        rest = {k: v for k, v in obj.items() if not isinstance(v, (bytes, bytearray))}
        return b + len(json.dumps(rest, separators=(",", ":")))
    return len(json.dumps(obj, separators=(",", ":")))


class Emitter(object):
    """Background loop: emits live / route / trail / event / occ / health / mode to the connected browsers, only when
    they changed (live: at most live_hz, keepalive every keepalive_s)."""

    def __init__(self, socketio, backend, live_hz=2.0, occ_hz=1.0, health_s=5.0, keepalive_s=5.0, hb_s=1.0, lidar_hz=2.0):
        self.sio, self.be = socketio, backend
        self.live_dt, self.occ_dt, self.health_dt, self.keepalive = 1.0 / live_hz, 1.0 / occ_hz, health_s, keepalive_s
        self.lidar_dt = 1.0 / lidar_hz
        self.lidar_sids = set()         # pages that show the «LiDAR» layer (Socket.IO room "lidar")
        self.lidar_stamp = None
        self.clients = 0
        self.lock = threading.Lock()
        self.traffic = Traffic()
        self.last = {}
        self.last_t = {}
        self.route_id = None
        self.event_seq = 0
        self.occ_stamp = None
        self.running = True
        self.control = None             # (ControlLease, emit function) from create_app
        self.control_sig = None
        self.hb_s, self.hb_n = hb_s, 0

    def emit(self, event, data, to=None):
        data = clean(data)
        self.sio.emit(event, data, to=to)
        if to is None:
            self.traffic.add(event, payload_size(data))

    def changed(self, key, data, now, keepalive=None):
        s = json.dumps(data, sort_keys=True, separators=(",", ":"))
        if s != self.last.get(key) or (keepalive and now - self.last_t.get(key, -1e9) >= keepalive):
            self.last[key], self.last_t[key] = s, now
            return True
        return False

    def due(self, key, dt, now):
        if now - self.last_t.get(key + "_due", -1e9) >= dt:
            self.last_t[key + "_due"] = now
            return True
        return False

    def health(self):
        h = self.be.model.health_payload(self.be.health_extra())
        h["traffic"] = self.traffic.rates()
        h["clients"] = self.clients
        return h

    def run(self):
        m = self.be.model
        while self.running:
            t0 = time.monotonic()
            try:
                self.be.tick(t0)
                if self.clients > 0:
                    self.step(m, t0)
            except Exception as e:                                       # keep the loop alive
                print("[nav_gui] emitter: %r" % (e,), flush=True)
            self.sio.sleep(max(0.05, 0.25 - (time.monotonic() - t0)))

    def step(self, m, now):
        if self.hb_s and self.due("hb", self.hb_s, now):
            self.hb_n += 1                                   # the page's watchdog: data older than 3 s is grey
            self.emit("hb", self.hb_n)
        if self.due("live", self.live_dt, now):
            live = m.live()
            if self.changed("live", live, now, self.keepalive):
                self.emit("live", live)
        if hasattr(self.be, "near_payload"):
            near = self.be.near_payload()
            if self.changed("near", near, now):
                self.emit("near", near)
        r = m.route_payload()
        if r["id"] != self.route_id:
            self.route_id = r["id"]
            self.emit("route", r)
        tr = m.trail_payload()
        if tr:
            self.emit("trail", tr)
        ev = [e for e in m.events.last(50) if e["seq"] > self.event_seq]
        if ev:
            self.event_seq = ev[-1]["seq"]
            self.emit("event", ev)
        if self.due("occ", self.occ_dt, now):
            occ = self.be.occ_payload()
            if occ is not None and occ.get("stamp") != self.occ_stamp:
                self.occ_stamp = occ.get("stamp")
                self.emit("occ", occ)
        if self.lidar_sids and hasattr(self.be, "lidar_payload") and self.due("lidar", self.lidar_dt, now):
            ld = self.be.lidar_payload()
            if ld is not None and ld.get("stamp") != self.lidar_stamp:
                self.lidar_stamp = ld.get("stamp")
                self.sio.emit("lidar", clean(ld), to="lidar")
                self.traffic.add("lidar", payload_size(ld) * len(self.lidar_sids))
        if self.due("health", self.health_dt, now):
            self.emit("health", self.health())
        if self.control is not None and self.due("control", 2.0, now):
            lease, emit = self.control
            st = lease.state(now)
            sig = (st["owner"], st["since"])
            if sig != self.control_sig:
                self.control_sig = sig
                emit(False)
        if self.due("mode", 2.0, now):
            md = self.be.mode_status()
            m.set_mode(md)
            if self.changed("mode", md, now):
                self.emit("mode", md)


# commands that need the control (control.py); /api/stop never does
CONTROLLED = ("/api/go", "/api/pause", "/api/resume", "/api/release", "/api/cancel", "/api/arm", "/api/arm_and",
              "/api/mode", "/api/relocalize", "/api/pois", "/api/routes", "/api/refroutes", "/api/sim/teleport",
              "/api/door_confirm", "/api/accept_reroute", "/api/finish")
ROUTE_DRIVEN = ("FOLLOWING", "DETOUR", "ALIGNING", "DOOR_CROSSING", "PARKING", "LEAVING")


def controlled(path, method):
    if method not in ("POST", "DELETE"):
        return False
    return path in CONTROLLED or path.startswith(("/api/pois/", "/api/routes/", "/api/refroutes/"))


ARM_ES = (("arming at run time is not allowed", "Armar desde la GUI no está permitido (robot.launch allow_arm:=true)"),
          ("arming needs an autonomy dead-man", "Armar necesita un dead-man configurado (deadman_axis)"),
          ("STOP latched", "Libera el STOP («Reanudar») antes de armar"),
          ("a route is being driven", "Hay una ruta en marcha: páusala o cancélala antes de armar o desarmar"),
          ("already armed", "Ya estaba armado"), ("already disarmed", "Ya estaba desarmado (en seco)"))


def wording(name, res, ctx=None):
    """Spanish message of a command result (the back ends pass the stack's own, often English, service messages:
    they stay in `detail`, the API log and the event log)."""
    ok, ctx = bool(res.get("success")), ctx or {}
    code = res.get("code")
    if res.get("es"):
        return res["es"]
    if code == "nav_off":
        return "El gestor de rutas no responde: ¿navegación arrancada?"
    if code == "exception":
        return "%s: el servicio no responde (¿está arrancado?)" % ctx.get("label", name)
    if name == "go":
        if ok:
            return "Ruta enviada"
        if code == "stop_latched":
            return "STOP activo: pulsa «Reanudar» antes de enviar una ruta"
        return "El gestor de rutas rechazó la ruta (detalle en Depuración)"
    if name == "pause":
        return "Ruta en pausa" if ok else "No hay ninguna ruta que pausar"
    if name in ("resume", "release"):
        if ctx.get("stop"):
            return "STOP liberado" if ok else "No se pudo liberar el STOP"
        return "Ruta reanudada" if ok else "No hay ninguna ruta en pausa"
    if name == "cancel":
        return ("Cancelación enviada" if ctx.get("ros") else "Ruta cancelada") if ok else "No hay ninguna ruta activa"
    if name == "stop":
        if ok:
            return "STOP activado: autonomía parada (el mando sigue funcionando)"
        if code == "no_gate_paused":
            return "El limitador de velocidad no responde: ruta pausada"
        return "Ni el limitador de velocidad ni el gestor de rutas responden: no hay autonomía en marcha"
    if name == "arm":
        msg = str(res.get("message") or "")
        for k, es in ARM_ES:
            if msg.startswith(k):
                return es
        if ok:
            return "ARMADO: la autonomía mueve el robot (solo con %s pulsado)" % ctx.get("deadman", "el dead-man") \
                if ctx.get("armed") else "Desarmado: en seco (los comandos no llegan al robot)"
        return "No se pudo %s (detalle en Depuración)" % ("armar" if ctx.get("armed") else "desarmar")
    if name == "finish":
        return "Ruta terminada aquí" if ok else "No hay ninguna ruta activa"
    if name == "door_confirm":
        return "Puerta confirmada: el robot cruza despacio" if ok else "No hay ninguna puerta esperando confirmación"
    if name == "accept_reroute":
        return "Rodeo aceptado: el robot sigue por la ruta alternativa" if ok else \
            "No hay ningún rodeo esperando a que lo aceptes"
    if name == "incident":
        if code == "partial":
            return "Incidencia guardada (estado de la GUI; el grabador de datos del robot no está arrancado)"
        return "Incidencia guardada (estado de la GUI y datos del robot)" if ok else \
            "No se pudo guardar la incidencia (detalle en Depuración)"
    if name == "teleport":
        return "Robot recolocado (simulación); si había una ruta, «Reanudar» o envía otra" if ok else \
            "No se pudo recolocar el robot (¿simulador en marcha?)"
    if name == "relocalize":
        if not ok:
            return "No se pudo relocalizar (¿localización arrancada?)"
        return "Pose enviada: la localización busca alrededor de ese punto" if ctx.get("pose") else \
            "Relocalización global pedida (unos segundos sin localización: el robot para)"
    return str(res.get("message") or ("Hecho" if ok else "No se pudo"))


def create_app(backend, routes_dir, title="Navegación", subtitle="Husky A200 — ARVC/EEHA", annotations_dir=None,
               log_dir=None, snap_max_m=100.0, control_timeout_s=600.0, control_grace_s=60.0):
    """routes_dir: saved routes; annotations_dir: the map's marked points (pois.json; default
    <map_root>/annotations, shared by all versions); log_dir: the API debug log nav_gui_api.jsonl (default <parent of
    routes_dir>/nav_gui_logs); snap_max_m: farthest a clicked point is moved onto the graph (goals.Destinations)."""
    app = Flask(__name__, template_folder=os.path.join(HERE, "templates"), static_folder=os.path.join(HERE, "static"))
    app.config["SEND_FILE_MAX_AGE_DEFAULT"] = 3600          # vendored JS / CSS: an hour, as the cameras GUI
    if hasattr(app, "json") and hasattr(app.json, "ensure_ascii"):     # Flask >= 2.2
        app.json.ensure_ascii = False
    else:
        app.config["JSON_AS_ASCII"] = False
    # ping 5 s / timeout 5 s: a phone that lost the network is noticed (and its control lease released) in ~10 s
    sio = SocketIO(app, async_mode="threading", max_http_buffer_size=1_000_000, ping_interval=5, ping_timeout=5)
    em = Emitter(sio, backend)
    store = RouteStore(routes_dir)
    parent = os.path.dirname(os.path.abspath(routes_dir))
    ann_dir = annotations_dir or os.path.join(backend.map_root, "annotations")
    pois = PoiStore(os.path.join(ann_dir, "pois.json"), backend.map_root, backend.map_version, backend.enu)
    refs = RefRoutes(os.path.join(ann_dir, "reference_routes"))
    log = ApiLog(os.path.join(log_dir or os.path.join(parent, "nav_gui_logs"), "nav_gui_api.jsonl"))
    lease = ControlLease(control_timeout_s, control_grace_s)
    pois.robot_width_m = float(backend.config.get("robot_width_m", pois.robot_width_m))
    threading.Thread(target=pois.keyframes, args=(backend.map_version,), daemon=True).start()     # anchors
    gz_cache = {}
    dest_cache = {}
    client_ev = {"t": 0.0}
    last_go = {}                       # the last route sent: «Reintentar» in every browser (event lastgo)
    m = backend.model
    m.robot_width_m = pois.robot_width_m

    def asset_v():
        """Newest script / style of the page, read at every page load: a browser never keeps a cached old one (they are
        cached for an hour) after the files changed under a running GUI."""
        if not os.path.isdir(app.static_folder):
            return "0"
        return str(int(max(os.path.getmtime(os.path.join(r, f)) for r, _, fs in os.walk(app.static_folder)
                           for f in fs if f.endswith((".js", ".css")))))

    def ok(res, code=200):
        return jsonify(res), code

    def destinations():
        r = getattr(backend, "router", None)
        if r is None:
            return None
        if dest_cache.get("router") is not r:
            dest_cache.update(router=r, d=Destinations(r, backend.enu, snap_max_m, load_perimeter(
                os.path.join(backend.map_root, backend.map_version), backend.enu)))
        return dest_cache["d"]

    def robot_xy():
        p = m.pose
        if p is None or m.clock() - p[3] > 2.0:
            return None
        return p[0], p[1]

    def gate_latched():
        g = m.gate or {}
        return bool((g.get("stop") or {}).get("latched")) and m.clock() - g.get("t", -1e9) <= 3.0

    @app.route("/")
    def index():
        r = getattr(backend, "router", None)
        cfg = dict(backend.config, map_version=backend.map_version, web=backend.web_meta, snap_max_m=snap_max_m,
                   max_snap_m=r.max_snap_m if r is not None else 15.0, api_log=log.path, pois_file=pois.path,
                   robot_width_m=pois.robot_width_m, control_timeout_s=lease.timeout_s,
                   map_built=(backend.web_meta or {}).get("created_utc"), refroutes_dir=refs.dir,
                   sim_teleport=bool(backend.config.get("sim")) and hasattr(backend, "sim_teleport"),
                   pnoa=basemap.cache_info(backend.map_root) or basemap.online_info(), hb_s=em.hb_s,
                   cover=(backend.web_meta or {}).get("cover"))
        return render_template("index.html", title=title, subtitle=subtitle, config=json.dumps(cfg), v=asset_v())

    @app.route("/basemap/pnoa/<int:z>/<int:x>/<int:y>.jpg")
    def pnoa_tile(z, x, y):
        """The aerial photo's offline cache (basemap.py); a tile outside it: 404 (the page shows the map without it)."""
        root = basemap.cache_dir(backend.map_root)
        return send_from_directory(root, os.path.join(str(z), str(x), "%d.jpg" % y), max_age=31536000)

    @app.route("/map/<version>/<path:fname>")
    def map_file(version, fname):
        """products/web of a map version: tiles (immutable: their URL carries the version's build stamp), GeoJSON
        gzipped in memory, meta.json revalidated."""
        if "/" in version or version.startswith(".") or ".." in fname:
            abort(404)
        root = os.path.join(backend.map_root, version, "products", "web")
        path = os.path.join(root, fname)
        if not os.path.isfile(path):
            if fname.endswith(".png"):                              # empty tile (nothing mapped there)
                return Response(EMPTY_PNG, mimetype="image/png",
                                headers={"Cache-Control": "public, max-age=31536000, immutable"})
            abort(404)
        if fname.endswith((".json", ".geojson")):
            mt = os.path.getmtime(path)
            ent = gz_cache.get(path)
            if ent is None or ent[0] != mt:
                with open(path, "rb") as f:
                    raw = f.read()
                ent = (mt, raw, gzip.compress(raw, 6))
                gz_cache[path] = ent
            gz = "gzip" in request.headers.get("Accept-Encoding", "")
            r = Response(ent[2] if gz else ent[1], mimetype="application/json")
            if gz:
                r.headers["Content-Encoding"] = "gzip"
            r.headers["Cache-Control"] = "no-cache" if fname == "meta.json" else "public, max-age=31536000, immutable"
            return r
        return send_from_directory(root, fname, max_age=31536000)

    # ------------------------------------------------------------------ API debug log
    def client_token():
        return (request.headers.get("X-Nav-Client") or "").strip()[:64]

    def client_label():
        lb = unquote(request.headers.get("X-Nav-Label") or "").strip()[:40] or "navegador"
        return "%s (%s)" % (lb, request.remote_addr)

    def emit_control(to_all=True, sid=None):
        now = time.monotonic()
        targets = [sid] if sid else list(lease.sockets.keys())
        for s_ in targets:
            sio.emit("control", lease.state(now, lease.sockets.get(s_)), to=s_)
        if to_all:
            em.control_sig = None

    @app.before_request
    def t_start():
        g.t0 = time.monotonic()
        if controlled(request.path, request.method):
            tok = client_token()
            before = lease.state(g.t0)
            allowed, owner = lease.check(tok, client_label(), g.t0)
            if not allowed:
                return jsonify({"success": False, "code": "not_owner", "owner": owner, "message":
                                "Solo vista: %s tiene el control. Pulsa «Tomar el control» para mandar (el STOP "
                                "funciona siempre)." % owner})
            if tok and before.get("owner") != lease.state(g.t0).get("owner"):
                m.user_event("Control: lo tiene %s" % client_label())
                emit_control()

    @app.after_request
    def log_command(resp):
        p = request.path
        if p.startswith("/api/") and request.method != "GET":
            b = request.get_json(silent=True)
            if not (p == "/api/snap" and isinstance(b, dict) and b.get("hover")):
                log.add({"client": request.remote_addr, "method": request.method, "endpoint": p,
                         "body": summarize_body(b if b is not None else {}),
                         "response": summarize_response(resp.get_json(silent=True)) if resp.is_json else
                         resp.status_code, "status": resp.status_code,
                         "ms": round((time.monotonic() - g.get("t0", time.monotonic())) * 1000.0, 1)})
        return resp

    @app.route("/api/state")
    def api_state():
        return ok(clean(dict(m.snapshot(), last_go=last_go or None)))

    def sync(what):
        sio.emit("sync", {"what": what})

    def remember_go(b, ui, res):
        """A route accepted by the route manager: kept (and sent to every browser) for «Reintentar». b: the page's
        request; ui: the page's own description of it (stops, target, final heading), not sent to the robot."""
        if not res.get("success"):
            return
        last_go.clear()
        last_go.update(request=dict(b), ui=ui if isinstance(ui, dict) else None, by=client_label(),
                       time=time.strftime("%H:%M:%S"))
        sio.emit("lastgo", clean(dict(last_go)))

    def body():
        return request.get_json(silent=True) or {}

    def command(name, fn, label, *a, **ctx):
        try:
            res = fn(*a)
        except Exception as e:                                     # a dead service, a bad request ...
            res = {"success": False, "message": "%s: %s" % (label, e), "code": "exception"}
        ctx.setdefault("label", label)
        res = dict(res, detail=res.get("message"), message=wording(name, res, ctx))
        m.user_event("%s: %s" % (label, res["message"]), "info" if res.get("success") else "warn")
        if not res.get("success") and res.get("detail") and res["detail"] != res["message"]:
            m.user_event("  detalle: %s" % res["detail"], "info")
        return ok(res)

    # ------------------------------------------------------------------ control ownership
    @app.route("/api/control", methods=["GET", "POST"])
    def api_control():
        now = time.monotonic()
        tok = client_token()
        if request.method == "GET":
            return ok(dict(lease.state(now, tok), success=True))
        a = body().get("action")
        if a == "take":
            prev = lease.take(tok, client_label(), now)
            m.user_event("Control: lo toma %s%s" % (client_label(), (" (antes %s)" % prev["label"]) if prev else ""))
            if prev:
                for s_ in lease.sids_of(prev["token"]):
                    sio.emit("control_lost", {"by": client_label()}, to=s_)
            emit_control()
            return ok(dict(lease.state(now, tok), success=True, message="Tienes el control" + (
                " (%s pasa a solo vista)" % prev["label"] if prev else "")))
        if a == "release":
            done = lease.release(tok, now)
            if done:
                m.user_event("Control: liberado por %s" % client_label())
                emit_control()
            return ok(dict(lease.state(now, tok), success=done, message="Control liberado" if done else
                           "No tenías el control"))
        if a == "ping":
            lease.touch(tok, now)
            return ok(dict(lease.state(now, tok), success=True))
        return ok({"success": False, "message": "acción desconocida"})

    # ------------------------------------------------------------------ destinations, routes
    def prepared(b):
        """The request with its points snapped to the graph, or an error response dict."""
        d = destinations()
        if d is None:
            return None, {"success": False, "code": "no_graph", "message": "Los caminos del mapa aún no están cargados: "
                          "espera unos segundos"}
        prep = d.prepare(b, robot_xy())
        base = {k: prep[k] for k in ("points", "robot", "notes", "line_off", "offer")}
        if not prep["ok"]:
            return None, dict(base, success=False, code=prep["code"], point=prep["point"], message=prep["message"])
        return prep, base

    @app.route("/api/snap", methods=["POST"])
    def api_snap():
        b = body()
        d = destinations()
        if d is None:
            return ok({"success": False, "code": "no_graph", "message": "Los caminos del mapa aún no están cargados"})
        ai = bool(b.get("allow_inferred"))
        pts = b.get("points") or ([[b["lat"], b["lon"]]] if "lat" in b else [])
        return ok({"success": True, "points": [d.snap(p[0], p[1], ai) for p in pts], "robot": d.robot(robot_xy(), ai),
                   "max_snap_m": d.silent_m, "snap_max_m": d.max_m})

    @app.route("/api/plan", methods=["POST"])
    def api_plan():
        b = body()
        prep, base = prepared(b)
        if prep is None:
            return ok(base)
        try:
            res = backend.plan(prep["request"])
        except Exception as e:
            res = {"success": False, "message": str(e), "code": "exception"}
        if not res.get("success"):
            es = wording("plan", res) if res.get("code") in ("nav_off", "exception") else planner_failure(
                res, len(b.get("waypoints") or []), b.get("labels"))
            m.user_event("Previsualizar: %s (%s)" % (es, res.get("message")), "warn")
            return ok(dict(base, success=False, code=res.get("code") or "planner", message=es,
                           detail=res.get("message")))
        out = dict(res, **base)
        out.update(request=prep["request"], detail=res.get("message"), eta_s=eta_s(res.get("length_m"), b.get(
            "max_speed") or (m.gate or {}).get("max_speed")), message="Ruta de %.0f m" % (res.get("length_m") or 0))
        return ok(out)

    @app.route("/api/go", methods=["POST"])
    def api_go():
        b = body()
        ui = b.pop("ui", None)
        if gate_latched():
            return command("go", lambda: {"success": False, "code": "stop_latched", "message": "STOP latched"},
                           "Enviar ruta")
        prep, base = prepared(b)
        if prep is None:
            m.user_event("Enviar ruta: %s" % base["message"], "warn")
            return ok(base)
        resp = command("go", backend.go, "Enviar ruta", prep["request"])
        remember_go(b, ui, resp[0].get_json())
        return resp

    for name, label in (("pause", "Pausa"), ("cancel", "Cancelar"), ("stop", "STOP")):
        app.add_url_rule("/api/" + name, "api_" + name,
                         (lambda n, lb: lambda: command(n, getattr(backend, n), lb, ros=hasattr(backend, "ns_rm")))(
                             name, label), methods=["POST"])

    @app.route("/api/finish", methods=["POST"])
    def api_finish():
        """«Terminar aquí» (a few metres from the goal and unable to get closer): the route ends where the robot is
        (a cancel for the route manager; the event log says the operator ended it there)."""
        rem = (m.mission or {}).get("remaining_m")
        return command("finish", backend.cancel, "Terminar aquí%s" % (" (a %.1f m del destino)" % rem if rem else ""))

    def api_resume():
        return command("resume", backend.resume, "Reanudar", stop=gate_latched())
    app.add_url_rule("/api/resume", "api_resume", api_resume, methods=["POST"])
    app.add_url_rule("/api/release", "api_release", api_resume, methods=["POST"])

    @app.route("/api/relocalize", methods=["POST"])
    def api_relocalize():
        b = body()
        return command("relocalize", backend.relocalize, "Relocalizar", b.get("lat"), b.get("lon"), b.get("yaw_deg"),
                       pose=b.get("lat") is not None)

    @app.route("/api/arm_and", methods=["POST"])
    def api_arm_and():
        """Arm, also while a dry-run route is running (the gate refuses arming while a route is driven: the route is
        paused first, then armed, then resumed — one request, one confirmation in the page), and optionally send a
        new route afterwards. body: {then: "resume" | "go" | "none", request: <as /api/go>}."""
        b = body()
        then = b.get("then") or "none"
        ui = (b.get("request") or {}).pop("ui", None) if isinstance(b.get("request"), dict) else None
        dl = m.deadman_names()
        if gate_latched():
            return command("arm", lambda: {"success": False, "message": "STOP latched"}, "Armar", armed=True)
        prep = None
        if then == "go":
            prep, base = prepared(b.get("request") or {})
            if prep is None:
                m.user_event("Armar y enviar: %s" % base["message"], "warn")
                return ok(base)
        st = (m.mission or {}).get("state")
        steps, paused = [], False
        if (m.gate or {}).get("armed") is not True:
            if st in ROUTE_DRIVEN and m.clock() - (m.mission or {}).get("t", -1e9) <= 3.0:
                r = backend.pause()
                paused = bool(r.get("success"))
                steps.append("pausa" if paused else "pausa fallida")
            t_end = time.monotonic() + 4.0
            while True:
                try:
                    r = backend.arm(True)
                except Exception as e:
                    r = {"success": False, "message": str(e), "code": "exception"}
                if r.get("success") or not str(r.get("message") or "").startswith("a route is being driven") \
                        or time.monotonic() > t_end:
                    break
                time.sleep(0.25)                        # the gate sees the pause through the 5 Hz heartbeat
            if not r.get("success"):
                if paused:
                    backend.resume()                    # as it was: the route goes on in dry run
                res = dict(r, detail=r.get("message"), message=wording("arm", r, {"armed": True}) + (
                    " (la ruta sigue en seco)" if paused else ""))
                m.user_event("Armar: %s" % res["message"], "warn")
                return ok(res)
            steps.append("armado")
        if then == "resume" or (then == "none" and paused):
            r = backend.resume()
            steps.append("reanudada" if r.get("success") else "no se pudo reanudar")
            msg = "ARMADO y ruta reanudada: se mueve con %s pulsado" % dl if r.get("success") else \
                "ARMADO, pero la ruta no se reanudó: pulsa «Reanudar»"
            res = {"success": bool(r.get("success")), "message": msg, "steps": steps, "detail": r.get("message")}
        elif then == "go":
            try:
                r = backend.go(prep["request"])
            except Exception as e:
                r = {"success": False, "message": str(e), "code": "exception"}
            steps.append("ruta enviada" if r.get("success") else "ruta rechazada")
            res = dict(r, detail=r.get("message"), steps=steps, message=(
                "ARMADO y ruta enviada: se mueve con %s pulsado" % dl) if r.get("success") else
                "ARMADO, pero " + wording("go", r).lower())
            remember_go(b.get("request") or {}, ui, r)
        else:
            res = {"success": True, "steps": steps, "message": wording("arm", {"success": True}, {
                "armed": True, "deadman": dl})}
        m.user_event("Armar (%s): %s" % (", ".join(steps) or "ya armado", res["message"]),
                     "info" if res["success"] else "warn")
        return ok(res)

    @app.route("/api/arm", methods=["POST"])
    def api_arm():
        a = bool(body().get("armed"))
        return command("arm", backend.arm, "Armar" if a else "Desarmar", a, armed=a,
                       deadman=m.deadman_names())

    @app.route("/api/mode", methods=["GET", "POST"])
    def api_mode():
        if request.method == "GET":
            return ok(backend.mode_status())
        b = body()
        if b.get("action") == "stop":
            return command("mode", backend.mode_stop, "Parar todo")
        return command("mode", backend.mode_start, "Arrancar mode:=%s" % b.get("mode"), b.get("mode"))

    @app.route("/api/routes", methods=["GET", "POST"])
    def api_routes():
        if request.method == "GET":
            return ok({"success": True, "routes": store.list()})
        b = body()
        try:
            doc = store.save(b.get("name", ""), b.get("waypoints") or [], b.get("route_geojson"), b.get("edge_ids"),
                             b.get("map_version") or backend.map_version, b.get("length_m"),
                             {"allow_inferred": bool(b.get("allow_inferred"))})
        except (ValueError, OSError) as e:
            return ok({"success": False, "message": "No se pudo guardar: %s" % e})
        m.user_event("Ruta guardada: %s" % doc["name"])
        sync("routes")
        return ok({"success": True, "message": "Ruta «%s» guardada" % doc["name"], "route": doc})

    @app.route("/api/routes/<name>", methods=["GET", "DELETE"])
    def api_route(name):
        try:
            if request.method == "DELETE":
                done = store.delete(name)
                if done:
                    sync("routes")
                return ok({"success": done, "message": "Ruta «%s» borrada" % name if done else "No existe"})
            doc = store.load(name)
            req, how = route_request(doc, backend.map_version)
        except (ValueError, OSError) as e:
            return ok({"success": False, "message": "No se pudo leer la ruta: %s" % e})
        return ok({"success": True, "route": doc, "request": req, "how": how})

    # ------------------------------------------------------------------ points of interest
    @app.route("/api/pois", methods=["GET", "POST"])
    def api_pois():
        if request.method == "GET":
            return ok({"success": True, "pois": pois.list()})
        b = body()
        try:
            doc = pois.save(b, request.remote_addr)
        except (KeyError, TypeError, ValueError, OSError) as e:
            return ok({"success": False, "message": "No se pudo guardar el punto: %s" % e})
        m.user_event("Punto guardado: %s (%s)" % (doc["name"], doc["kind"]))
        sync("pois")
        return ok({"success": True, "message": "Punto «%s» guardado" % doc["name"] + (
            ". Aviso: " + doc["warn"] if doc.get("warn") else ""), "poi": doc, "warn": doc.get("warn")})

    @app.route("/api/pois/<pid>", methods=["DELETE"])
    def api_poi(pid):
        try:
            done = pois.delete(pid, request.remote_addr)
        except (ValueError, OSError) as e:
            return ok({"success": False, "message": "No se pudo borrar: %s" % e})
        if done:
            m.user_event("Punto borrado: %s" % pid)
            sync("pois")
        return ok({"success": done, "message": "Punto borrado" if done else "No existe"})

    # ------------------------------------------------------------------ reference routes (drawn only, never planned)
    @app.route("/api/refroutes", methods=["GET", "POST"])
    def api_refroutes():
        if request.method == "GET":
            return ok({"success": True, "routes": refs.list(), "dir": refs.dir})
        b = body()
        try:
            r = refs.save(b.get("name") or "", b.get("geojson"))
        except (ValueError, TypeError, KeyError, OSError) as e:
            return ok({"success": False, "message": "No se pudo guardar la ruta guía: %s" % e})
        m.user_event("Ruta guía guardada: %s (%d tramos, %.0f m)" % (r["name"], r["legs"], r["length_m"]))
        sync("refs")
        return ok({"success": True, "message": "Ruta guía «%s» guardada (%d tramos, %.0f m)" % (
            r["name"], r["legs"], r["length_m"]), "route": r})

    @app.route("/api/refroutes/<name>", methods=["GET", "DELETE"])
    def api_refroute(name):
        try:
            if request.method == "DELETE":
                done = refs.delete(name)
                if done:
                    sync("refs")
                return ok({"success": done, "message": "Ruta guía «%s» quitada" % name if done else "No existe"})
            return ok({"success": True, "name": name, "geojson": refs.load(name)})
        except (ValueError, OSError) as e:
            return ok({"success": False, "message": str(e)})

    # ------------------------------------------------------------------ simulation only: put the robot elsewhere
    @app.route("/api/sim/teleport", methods=["POST"])
    def api_sim_teleport():
        if not backend.config.get("sim") or not hasattr(backend, "sim_teleport"):
            return ok({"success": False, "message": "Solo en simulación"})
        b = body()
        return command("teleport", backend.sim_teleport, "Recolocar robot (simulación)", b.get("lat"), b.get("lon"),
                       b.get("yaw_deg"))

    # ------------------------------------------------------------------ diagnostics
    @app.route("/api/client_log", methods=["POST"])
    def api_client_log():
        """Errors of a browser (window.onerror, failed requests): the API log has the whole record; the event log a
        line at most every 10 s."""
        b = body()
        now = time.monotonic()
        if now - client_ev["t"] >= 10.0:
            client_ev["t"] = now
            m.user_event("Error en el navegador %s: %s" % (request.remote_addr, str(b.get("message"))[:160]), "warn")
        return ok({"success": True})

    @app.route("/api/door_confirm", methods=["POST"])
    def api_door_confirm():
        return command("door_confirm", backend.door_confirm, "Puerta abierta: cruzar")

    @app.route("/api/accept_reroute", methods=["POST"])
    def api_accept_reroute():
        return command("accept_reroute", backend.accept_reroute, "Aceptar rodeo")

    @app.route("/api/incident", methods=["POST"])
    def api_incident():
        """«⚑ Incidencia» (always on screen, any browser, no control needed): saved at once — the GUI's diagnostics
        snapshot to <log_dir>/incident_<time>.json, then the black-box recorder's service (backend.save_incident).
        The GUI file is the incident: without the recorder the answer is success with code «partial». A note can be
        added afterwards (/api/incident_note with the returned id)."""
        b = body()
        note = str(b.get("note") or "")[:500]
        gui_file = None
        try:
            snap = diagnostics()
            snap["note"], snap["card"] = note, b.get("card")
            d = os.path.dirname(log.path) if log.path else None
            if d:
                os.makedirs(d, exist_ok=True)
                gui_file = os.path.join(d, "incident_%s.json" % time.strftime("%Y%m%d_%H%M%S"))
                with open(gui_file, "w") as f:
                    json.dump(clean(snap), f, indent=1, default=str)
        except (OSError, ValueError, TypeError):
            gui_file = None
        fn = getattr(backend, "save_incident", None) or (lambda n: {"success": False, "code": "unavailable"})

        def save(n):
            r = fn(n)
            if not r.get("success") and gui_file:
                r = dict(r, success=True, code="partial", recorder=r.get("message") or r.get("code"))
            return r
        resp = command("incident", save, "Guardar incidencia", note)
        if gui_file:
            out = resp[0].get_json()
            out["id"] = os.path.basename(gui_file)[len("incident_"):-len(".json")]
            return ok(out)
        return resp

    @app.route("/api/incident_note", methods=["POST"])
    def api_incident_note():
        """The operator's note of an incident saved a moment ago (any browser): into its GUI file and the event log."""
        b = body()
        iid, note = str(b.get("id") or ""), str(b.get("note") or "").strip()[:500]
        d = os.path.dirname(log.path) if log.path else None
        if not note:
            return ok({"success": True, "message": "Sin nota"})
        if not d or not iid.replace("_", "").isdigit():
            return ok({"success": False, "message": "Incidencia desconocida"})
        path = os.path.join(d, "incident_%s.json" % iid)
        try:
            with open(path) as f:
                doc = json.load(f)
            doc["note"] = ((doc.get("note") or "") + "\n" + note).strip()
            tmp = path + ".tmp"
            with open(tmp, "w") as f:
                json.dump(doc, f, indent=1, default=str)
            os.replace(tmp, path)
        except (OSError, ValueError) as e:
            return ok({"success": False, "message": "No se pudo añadir la nota: %s" % e})
        m.user_event("Nota de la incidencia %s: %s" % (iid, note))
        return ok({"success": True, "message": "Nota añadida a la incidencia"})

    def diagnostics():
        snap = m.snapshot()
        snap["health"] = em.health()
        snap["mode"] = backend.mode_status()
        lines = []
        for ln in log.last(60):
            try:
                lines.append(json.loads(ln))
            except ValueError:
                lines.append(ln)
        return {"success": True, "time": time.strftime("%Y-%m-%d %H:%M:%S"), "map_version": backend.map_version,
                "config": backend.config, "api_log_file": log.path, "api_log_error": log.error, "state": snap,
                "api_log": lines}

    @app.route("/api/diagnostics")
    def api_diagnostics():
        return ok(clean(diagnostics()))

    @sio.on("connect")
    def on_connect(auth=None):
        with em.lock:
            em.clients += 1
        tok = str((auth or {}).get("token") or "")[:64] if isinstance(auth, dict) else ""
        lease.connect(request.sid, tok, time.monotonic())
        snap = m.snapshot()
        snap["health"] = em.health()
        snap["mode"] = backend.mode_status()
        snap["last_go"] = dict(last_go) or None
        sio.emit("full", clean(snap), to=request.sid)
        occ = backend.occ_payload()
        if occ is not None:
            sio.emit("occ", occ, to=request.sid)
        emit_control(False, request.sid)

    def lidar_want(sid, on):
        with em.lock:
            had = bool(em.lidar_sids)
            if on:
                em.lidar_sids.add(sid)
            else:
                em.lidar_sids.discard(sid)
            now_any = bool(em.lidar_sids)
        if had != now_any and hasattr(backend, "set_lidar"):
            backend.set_lidar(now_any)
            em.lidar_stamp = None

    @sio.on("lidar")
    def on_lidar(d=None):
        on = bool(d.get("on")) if isinstance(d, dict) else bool(d)
        (join_room if on else leave_room)("lidar")
        lidar_want(request.sid, on)

    @sio.on("disconnect")
    def on_disconnect(*a):
        with em.lock:
            em.clients = max(0, em.clients - 1)
        lease.disconnect(request.sid, time.monotonic())
        lidar_want(request.sid, False)

    em.control = (lease, emit_control)
    app.extensions["nav_gui_emitter"] = em
    app.extensions["nav_gui_control"] = lease
    app.extensions["nav_gui_api_log"] = log
    return app, sio, em


def serve(app, sio, em, host="::", port=5053):
    """The web server (blocks). "::" = dual stack, or IPv4 only on a host without IPv6 (listen.listen_host)."""
    host = listen_host(host)
    sio.start_background_task(em.run)
    sio.run(app, host=host, port=port, debug=False, use_reloader=False, allow_unsafe_werkzeug=True)
