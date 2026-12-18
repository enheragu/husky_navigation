"""State of the navigation GUI (ROS-free; Python 3.8+): the latest inputs of the stack, the compact payloads sent to the
browsers and the explanation of why the robot is stopped. The ROS back end (ros_backend.py) and the demo back end
(dummy_backend.py) feed it; app.py emits what it returns.

Payloads (Socket.IO events; every one is also part of the full snapshot a browser gets when it (re)connects):
  live    ~2 Hz while something changes (keepalive 5 s): pose (lat/lon, heading, sigma), localization, mission,
          velocity gate (reason, armed, STOP, dead-man), speeds commanded / actual, joystick, the "why" list, the vital
          signs of the strip over the card (vitals())
  route   on change: the active route (GeoJSON, lat/lon) and its id
  trail   on change: driven trail points appended since the last emit (lat/lon, every trail_step_m)
  occ     1 Hz: local occupancy image around the robot (livemap.py)
  health  every 5 s: FAST-LIO, CPU per node, disks, map-session logger, GUI traffic
  event   on every new event line; mode: robot.launch / mode control state
Times: the model uses the injected clock (monotonic seconds) for ages, unix time for the event log.
"""
import collections
import json
import math
import threading
import time

LEVELS = ("ok", "info", "warn", "bad")

MISSION_ES = {
    "IDLE": "Sin ruta", "WAIT_LOCALIZATION": "Esperando localización", "FOLLOWING": "Siguiendo ruta",
    "DETOUR": "Rodeando obstáculo", "BLOCKED": "Bloqueado", "PAUSED": "En pausa", "OVERRIDE": "Mando en uso",
    "STOPPED_LOCALIZATION": "Parado: localización", "HELD": "Retenido", "SUCCEEDED": "Ruta completada",
    "FAILED": "Ruta fallida", "CANCELED": "Ruta cancelada", "REFUSED": "Ruta rechazada",
    "ALIGNING": "Orientándose", "DOOR_WAIT": "Esperando puerta", "DOOR_CROSSING": "Cruzando puerta",
    "PARKING": "Aparcando", "LEAVING": "Saliendo del aparcamiento",
}
LOC_ES = {"OK": "Localizado", "DEGRADED": "Degradada", "OUT_OF_MAP": "Fuera del mapa", "LOST": "Perdida",
          "STALE": "Sin datos", None: "Sin datos"}
ACTIVE = ("FOLLOWING", "DETOUR", "ALIGNING", "DOOR_CROSSING", "PARKING", "LEAVING")
TERMINAL = ("SUCCEEDED", "FAILED", "CANCELED", "REFUSED")
HOLD_ES = {"deadman_released": "dead-man suelto", "e_stop": "bloqueo e_stop del twist_mux",
           "obstacle_layer_stale": "capa de obstáculos sin datos", "stop_latched": "STOP activo",
           "localization_stale": "localización sin datos", "route_manager_stale": "gestor de rutas sin datos"}
STOP_SRC_ES = {"service": "GUI / servicio", "joystick": "mando"}
FAIL_ES = {"loc_timeout": "sin localización válida durante demasiado tiempo",
           "blocked": "camino bloqueado y sin alternativa por la zona conocida",
           "alternative_inferred": "la única alternativa usa caminos no recorridos",
           "needs_inferred": "necesita caminos no recorridos (actívalos en «Opciones de ruta»)",
           "far_from_start": "el robot está lejos del inicio de la ruta",
           "no_pose": "posición del robot desconocida",
           "no_route": "no hay ruta por la zona conocida",
           "dest_blocked": "el único camino conocido hasta el destino está bloqueado",
           "internal_error": "error interno del gestor de rutas (guarda la incidencia; detalle en Depuración)",
           "long_reroute": "la única alternativa es un rodeo muy largo (espera a que lo aceptes)",
           "near_goal": "bloqueada a pocos metros del destino (no se buscan rodeos para los últimos metros)",
           "goal_blocked": "algo ocupa el propio destino (ninguna otra ruta llega)",
           "leave_failed": "no pudo salir del aparcamiento"}
PARK_NOTE_ES = (("something in the way", "algo en medio de la maniobra"),
                ("localization not precise", "localización poco precisa para el hueco"),
                ("off the line", "se desvió de la línea de entrada"),
                ("not done in", "no terminó a tiempo"),
                ("joystick", "tomaste el mando"),
                ("no room to turn", "no hay sitio para girar delante del hueco"),
                ("from the approach point", "se paró lejos del punto de entrada"),
                ("no pose", "sin posición"))


def park_note_es(note):
    """Spanish reason of a parking maneuver that did not finish (mission park_note, English)."""
    for en, es in PARK_NOTE_ES:
        if note and en in note:
            return es
    return note or "motivo desconocido"
NEXT_ES = ("Qué puedes hacer: «Reintentar» (vuelve a calcular la ruta desde donde está el robot), elegir otro destino "
           "(toca el mapa o busca un edificio), o llevarlo con el mando (L1 + stick) y volver a enviarla.")
HUSKY_TIMEOUT_S = 5.0          # /status is 1 Hz
GNSS_TIMEOUT_S = 3.0           # /gnss/fix is 1 Hz
RTK_FIXED_SIGMA_M = 0.1        # NavSatFix says GBAS for RTK fixed and float alike: the sigma tells them apart (outing of
                               # 2026-12-16: fixed 0.02-0.08 m, float 2.4-19 m; all 2305 + 807 fixes told right)
PROX_SLOW_M = 2.0              # mission prox_slow_m: something closer than this ahead lowers the speed
ROBOT_WIDTH_M = 0.67           # route_core ROUTE_MGR_DEFAULTS robot_width_m (pois.ROBOT_WIDTH_M)
DOOR_MARGIN_M = 0.2            # pois.DOOR_MARGIN_M
STILL_S = 3.0                  # armed, following and not moving for this long: the card says «Parado» (and why)
NEAR_GOAL_M = 5.0              # stuck / blocked this close to the goal: offer «Terminar aquí», not a re-route (the route
                               # manager's reroute_min_remaining_m: no re-route there, code near_goal)
LOCK_KINDS = ("lock_tentative", "lock_confirmed")


def clean(o):
    """JSON-safe copy: non-finite floats -> None (JSON has no NaN / Infinity; the browser's Socket.IO parser rejects
    the whole message)."""
    if isinstance(o, float):
        return o if math.isfinite(o) else None
    if isinstance(o, dict):
        return {k: clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [clean(v) for v in o]
    return o


def _age(now, t):
    return None if t is None else max(0.0, now - t)


def _int(v):
    try:
        return int(float(v))
    except (TypeError, ValueError):
        return None


def _r(v, n=2):
    if v is None:
        return None
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    return round(f, n) if math.isfinite(f) else None


class Trail(object):
    """Driven trail (lat/lon) decimated by distance in the map frame; incremental for the emitter."""

    def __init__(self, step_m=0.5, max_points=6000):
        self.step, self.max = step_m, max_points
        self.pts = []            # [lat, lon]
        self.last_xy = None
        self.base = 0            # index of pts[0] in the whole trail (points dropped from the front)
        self.sent = 0            # absolute index up to which the trail was emitted

    def add(self, xy, latlon):
        if self.last_xy is not None and math.hypot(xy[0] - self.last_xy[0], xy[1] - self.last_xy[1]) < self.step:
            return False
        if self.last_xy is not None and math.hypot(xy[0] - self.last_xy[0], xy[1] - self.last_xy[1]) > 50.0:
            self.pts.append(None)                      # a jump (relocalization): break the line
        self.last_xy = xy
        self.pts.append([round(latlon[0], 7), round(latlon[1], 7)])
        if len(self.pts) > self.max:
            drop = len(self.pts) - self.max
            del self.pts[:drop]
            self.base += drop
        return True

    def new_points(self):
        k = max(self.sent - self.base, 0)
        out = self.pts[k:]
        self.sent = self.base + len(self.pts)
        return out

    def clear(self):
        self.base += len(self.pts)
        self.pts, self.last_xy = [], None


class EventLog(object):
    def __init__(self, maxlen=300):
        self.items = collections.deque(maxlen=maxlen)
        self.seq = 0

    def add(self, src, text, level="info", t=None, es=False):
        """es: a Spanish line for the operator (the page may pop it up); the others are the stack's own (English)
        event lines, shown in the debug panel only."""
        self.seq += 1
        e = {"seq": self.seq, "t": round(t if t is not None else time.time(), 2), "src": src, "level": level,
             "text": str(text)[:300]}
        if es:
            e["es"] = True
        self.items.append(e)
        return e

    def last(self, n=100):
        return list(self.items)[-n:]


def fail_reason(mi):
    """Spanish reason of a failed / refused route from the route manager's codes (mission.feedback "code", "error")."""
    e = mi.get("error") or {}
    if mi.get("code") == "no_route" and e.get("kind") == "snap" and e.get("point") is not None:
        who = "el robot" if e["point"] == 0 else "el punto %d" % e["point"]
        return "%s está a %.0f m de la zona conocida" % (who, e.get("dist_m") or 0.0)
    if mi.get("code") == "no_route" and e.get("kind") == "disconnected":
        return "no se conoce ningún camino desde el robot hasta ese punto"
    return FAIL_ES.get(mi.get("code"), "el gestor de rutas la abandonó (detalle en Depuración)")


def _act(action, label):
    return {"action": action, "label": label}


INCIDENT = {"action": "incident", "label": "Guardar incidencia"}


def _comma(v):
    return ("%g" % v).replace(".", ",")


def triggers_text(gate, slow="L2", fast="R2"):
    """«L2 = despacio (0,3 m/s) · R2 = rápido (0,7 m/s)» with the velocity gate's numbers; "" with one dead-man."""
    if not (gate.get("deadman") or {}).get("two_speeds"):
        return ""
    return "%s = despacio (%s m/s) · %s = rápido (%s m/s)" % (slow, _comma(gate.get("slow_speed") or 0.0), fast,
                                                              _comma(gate.get("max_speed") or 0.0))


def limit_why(s):
    """(speed limit in m/s, why it is below the configured one in plain words, or "") while a route is driven, else
    (None, ""). The limit is the velocity gate's: the lowest of the trigger held, the route manager's and the
    localization's. The route manager does not say which of its own rules binds: every one that applies is named."""
    mi, gate, loc = s.get("mission") or {}, s.get("gate") or {}, s.get("loc") or {}
    lim, reason = gate.get("limit"), gate.get("reason")
    if mi.get("state") not in ACTIVE or not lim:
        return None, ""
    if reason == "ok":
        return lim, ""
    if reason == "slow_trigger":
        return lim, "%s va despacio; %s, rápido" % (s.get("slow_label"), s.get("fast_label"))
    if reason == "degraded":
        return lim, "localización degradada"
    why, dr = [], mi.get("door") or {}
    fc, near = mi.get("front_clearance_m"), mi.get("unexpected_obstacle_m")
    if mi["state"] == "DOOR_CROSSING":
        why.append("cruza una puerta")
    elif dr.get("phase") == "approach":
        why.append("puerta a %.0f m" % max(dr.get("dist_m") or 0.0, 0.0))
    if mi.get("narrow"):
        why.append("paso estrecho")
    if fc is not None and fc < PROX_SLOW_M:
        why.append("algo delante a %.1f m" % fc)
    elif near is not None:
        why.append("persona u obstáculo a %.1f m" % near)
    if mi.get("current_ground") in ("seen", "doubtful", "air"):
        why.append("camino no recorrido")
    if loc.get("status") == "DEGRADED":
        why.append("localización degradada")
    return lim, " y ".join(why[:2]) or "límite de la ruta"


def vitals(s):
    """The strip over the action card, what the operator walking behind the robot needs without opening anything:
    speed (its limit, why it is lower and the trigger held), what is left of the route, GNSS and the map session."""
    mi, gate = s.get("mission") or {}, s.get("gate") or {}
    dm, v = gate.get("deadman") or {}, (s.get("speed") or {}).get("v")
    lim, why = limit_why(s)
    out = {"v": None if v is None else 0.0 if abs(v) < 0.03 else v, "limit": lim, "why": why,
           "trigger": (s.get("fast_label") if dm.get("fast") else s.get("slow_label")) if dm.get("held") else None,
           "left_m": None, "left_s": None, "gnss": s.get("gnss"), "rec": s.get("rec")}
    st, total = mi.get("state"), mi.get("length_m") or 0.0
    if st and st not in TERMINAL and st != "IDLE" and total:
        left = mi.get("remaining_m")
        left = max(total - (mi.get("progress_m") or 0.0), 0.0) if left is None else left
        out["left_m"] = round(left)
        out["left_s"] = int(left / (max(lim or mi.get("speed_limit") or 0.0, 0.3) * 0.85))   # not a momentary limit
    return out


def door_name(d):
    return "«%s»" % d["name"] if d.get("name") else "la puerta"


def door_kind_es(d):
    k = ["automática" if d.get("type") == "auto" else "manual" if d.get("type") == "manual" else ""]
    if d.get("glass"):
        k.append("acristalada")
    return ", ".join(x for x in k if x)


def door_width_line(d, robot_width_m=ROBOT_WIDTH_M):
    """A card line when the door is marked narrower than what the robot needs (the route manager's need_m, else the
    robot + DOOR_MARGIN_M), or None."""
    w = d.get("width_m")
    need = d.get("need_m") or robot_width_m + DOOR_MARGIN_M
    if w is None or (float(w) >= float(need) and not d.get("too_narrow")):
        return None
    return {"level": "bad", "text": "Puerta marcada de %.2f m; el robot necesita %.2f m. Puede no pasar: revisa sus "
            "lados en el mapa (¿mal marcada?)." % (float(w), float(need))}


def narrow_place_text(q):
    """A narrow place the autonomy does not cross unless it measures it wide enough (the route manager's warning
    «narrow_place», measure_m), in the words of the preview (nav.js narrowText)."""
    long_ = (q.get("s1_m") or 0.0) - (q.get("s_m") or 0.0)
    how = "lo mide antes de entrar (necesita %.2f m); si no cabe, crúzalo con el mando" % q["measure_m"] \
        if q.get("measure_m") else "crúzalo con el mando"
    return "Paso estrecho de %.2f m a %.0f m%s: %s" % (
        q.get("width_m") or 0.0, q.get("s_m") or 0.0, " (%.0f m de largo)" % long_ if long_ >= 2.0 else "", how)


def gap_text(g):
    """Clearance on each side in a narrow passage, never negative («muy justo» when the robot barely fits)."""
    if g is None:
        return ""
    if g < 0.02:
        return " (muy justo: el robot apenas cabe)"
    if g < 0.6:
        return " (holgura %.2f m a cada lado)" % g
    return ""


def no_release(s):
    """«L2 no lo libera» (the STOP), with one or two triggers."""
    dl = s.get("deadman_label") or "el dead-man"
    return "Ni %s ni %s lo liberan" % tuple(dl.split(" o ")) if " o " in dl else "%s no lo libera" % dl


def card(s, mode=None):
    """The action card for the live state (the page shows it unless the operator is picking / previewing a route and
    the state is not urgent): {key, level, urgent, title, text, lines, primary (action, label) | None, secondary [..],
    progress {done_m, total_m} | None}. Actions (the page runs them, with its confirmations): start_nav, resume, pause,
    cancel, relocalize (the map tool), reloc_global. s: as for explain(); mode: robot.launch control state."""
    loc, mi, gate, joy = s.get("loc") or {}, s.get("mission") or {}, s.get("gate") or {}, s.get("joy") or {}
    mode = mode or {}
    dl = s.get("deadman_label") or "el dead-man"
    trig = s.get("triggers") or ""
    st = mi.get("state")
    route_on = bool(st) and st not in TERMINAL and st != "IDLE"
    cancel = [_act("cancel", "Cancelar ruta")] if route_on else []
    hk = s.get("husky") or {}
    lst = loc.get("status")
    stale = loc.get("age") is None or loc.get("age") > 2.0
    reason = gate.get("reason")

    def C(key, level, title, text="", primary=None, secondary=None, urgent=False, lines=None, progress=None):
        return {"key": key, "level": level, "urgent": urgent, "title": title, "text": text, "lines": lines or [],
                "primary": primary, "secondary": secondary or [], "progress": progress}
    if (gate.get("stop") or {}).get("latched"):
        return C("stop", "bad", "STOP activado", "La autonomía está parada hasta que pulses «Reanudar». %s; el mando "
                 "(L1 + stick) sigue funcionando." % no_release(s), _act("resume", "Reanudar"), cancel, True)
    if reason == "e_stop":
        return C("e_stop", "bad", "Bloqueo e_stop activo", "El bloqueo de emergencia del twist_mux para todo, también "
                 "la autonomía. Se libera desde donde se activó.", None, cancel, True)
    if hk.get("e_stop") or hk.get("lockout"):
        title = "Seta de emergencia pulsada" if hk.get("e_stop") else "Bloqueo del controlador (lockout)"
        how = "Gira la seta roja del robot para soltarla." if hk.get("e_stop") else \
            "Se libera reiniciando el controlador del Husky (husky_base)."
        if route_on:
            return C("hw_stop", "bad", title, "Los motores no tienen corriente: la ruta no avanza. %s Mientras, pausa "
                     "la ruta." % how, _act("pause", "Pausa") if st != "PAUSED" else None, cancel, True)
        hw_idle = C("hw_stop_idle", "warn", title, "Los motores no tienen corriente: el robot no se moverá hasta "
                    "soltarla. %s Puedes preparar rutas igualmente." % how)
    else:
        hw_idle = None
    if not stale and lst in ("LOST", "OUT_OF_MAP"):
        title = "Localización perdida" if lst == "LOST" else "Fuera del mapa"
        text = ("El robot está parado: aquí no sabe bien dónde está. Llévalo con el mando hacia zona conocida y la ruta "
                "sigue sola.") if route_on and lst == "OUT_OF_MAP" else \
            ("El robot está parado; la ruta sigue sola cuando se recupere la localización. Si no se recupera, "
             "relocalízalo.") if route_on else "Relocalízalo (marca dónde está y hacia dónde mira) para poder " \
            "enviar rutas."
        return C("loc_lost", "bad", title, text, _act("relocalize", "Relocalizar"),
                 [_act("reloc_global", "Relocalización global")] + cancel, True)
    if not s.get("nav_running"):
        ctl = mode.get("backend") not in (None, "none")
        cur = mode.get("mode") if mode.get("running") else None
        text = "El robot se localiza en el mapa: arranca la navegación para enviar rutas." if cur == "localize" else \
            "Se está grabando el mapa: arranca la navegación para enviar rutas." if cur else \
            "Solo se ve la localización (si la hay)."
        if not ctl:
            text += " Arráncala en el robot."
        # not urgent (18-dic): marking points or relocalizing needs no navigation, and an urgent card hid their forms
        return C("nav_off", "info", "Navegación no arrancada", text,
                 _act("start_nav", "Arrancar navegación") if ctl else None, [], False)
    if stale:
        return C("loc_stale", "bad", "Sin datos de localización", "No llega el estado de la localización: sin él no "
                 "se planifican ni se siguen rutas.", None, [_act("reloc_global", "Relocalización global")] + cancel,
                 True)
    if route_on and (st == "OVERRIDE" or joy.get("in_use")):
        return C("override", "warn", "El mando tiene el control", "La ruta queda en pausa. Después: suelta y vuelve a "
                 "pulsar %s para seguir, o «Reanudar»." % dl, None, cancel, True)
    if route_on and (reason == "deadman_released" or (st == "HELD" and mi.get("hold") == "deadman_released")):
        return C("deadman", "warn", "Mantén pulsado %s" % dl, (trig + ". " if trig else "") + "La ruta está retenida: "
                 "sigue sola en cuanto lo pulses (soltarlo para el robot al momento).", None,
                 [_act("pause", "Pausa")] + cancel, True)
    if st == "HELD":
        h = mi.get("hold") or reason
        return C("held", "warn", "Retenida: %s" % HOLD_ES.get(h, "motivo de seguridad"), "El limitador de velocidad "
                 "deja la autonomía a cero; la ruta sigue sola cuando desaparezca el motivo.", None, cancel, True)
    if st == "PAUSED":
        pb = mi.get("paused_by")
        if pb == "joystick":
            return C("paused_joy", "warn", "Pausada: usaste el mando", "Suelta y vuelve a pulsar %s para seguir, o "
                     "pulsa «Reanudar»." % dl, _act("resume", "Reanudar"), cancel)
        if pb == "offroute":
            d = mi.get("cross_track_m")
            return C("offroute", "warn", "Robot fuera de la ruta", "Está%s lejos de la ruta y no hay camino de vuelta "
                     "por la zona conocida: acércalo con el mando y pulsa «Reanudar»." % (
                         " a %.0f m," % d if d is not None else ""), _act("resume", "Reanudar"), cancel)
        return C("paused", "warn", "Ruta en pausa", "Pulsa «Reanudar» para seguir (continúa desde el punto de la ruta "
                 "más cercano por delante).", _act("resume", "Reanudar"), cancel)
    done, total = mi.get("progress_m") or 0.0, mi.get("length_m") or 0.0
    prog = {"done_m": round(done, 1), "total_m": round(total, 1)} if total else None
    rw = float(s.get("robot_width_m") or ROBOT_WIDTH_M)
    remaining = mi.get("remaining_m")
    if remaining is None and total:
        remaining = max(total - done, 0.0)
    near_goal = remaining is not None and remaining < NEAR_GOAL_M
    lab = [_act("goto_lab", "Volver al lab")] if hk.get("battery") == "bad" else []
    if st == "BLOCKED":
        lr = mi.get("long_reroute") or {}
        if lr.get("remaining_m") is not None:
            remaining = lr["remaining_m"]
            near_goal = remaining < NEAR_GOAL_M
        na = mi.get("no_alternative")
        if na == "narrow_place":
            q = mi.get("narrow_place") or {}
            return C("narrow_place", "warn", narrow_place_text(q),
                     "%s tiene menos de %.2f m libres: la autonomía no entra. Pásalo con el mando (L1 + stick) y vuelve a "
                     "pulsar %s: la ruta sigue desde ahí." % ("El destino" if q.get("at") == "goal" else "El paso",
                                                              q.get("need_m") or 0.0, dl),
                     _act("finish", "Terminar aquí") if near_goal else None, [_act("pause", "Pausa")] + cancel, True,
                     progress=prog)
        if na == "goal_blocked" or mi.get("code") == "goal_blocked":
            return C("goal_blocked", "warn", "Algo ocupa el destino%s" % (" (a %.1f m)" % remaining
                                                                         if remaining is not None else ""),
                     "Hay un obstáculo o una persona en el sitio del destino y ninguna otra ruta llega. Espera a que se "
                     "despeje (sigue sola), termina la ruta aquí si vale, o acércalo con el mando (L1 + stick).",
                     _act("finish", "Terminar aquí"), [_act("pause", "Pausa"), INCIDENT] + cancel, True,
                     progress=prog)
        if (near_goal and (na or mi.get("stuck"))) or na == "near_goal" or mi.get("code") == "near_goal":
            # stuck a few metres from the goal: that is arriving; never a long detour for the last metres
            alt = [_act("accept_reroute", "Aceptar rodeo (%.0f m)" % lr["length_m"])] \
                if mi.get("no_alternative") == "long_reroute" and lr.get("length_m") else []
            return C("near_goal", "warn", "A %.1f m del destino: ¿terminar aquí?" % remaining if remaining is not None
                     else "Cerca del destino: ¿terminar aquí?",
                     "El robot no puede acercarse más (algo delante o un paso muy justo). Si ese sitio vale, termina la "
                     "ruta aquí; si no, acércalo con el mando (L1 + stick).",
                     _act("finish", "Terminar aquí"), alt + [_act("pause", "Pausa"), INCIDENT] + cancel, True,
                     progress=prog)
        if mi.get("no_alternative") == "long_reroute":
            L, rem = lr.get("length_m"), lr.get("remaining_m")
            return C("long_reroute", "warn", "Rodeo muy largo%s: ¿aceptar?" % (" (%.0f m)" % L if L else ""),
                     "La ruta está bloqueada y la única alternativa por la zona conocida es un rodeo de %s "
                     "(quedaban %s%s). El robot espera parado: acepta el rodeo, pasa el obstáculo con el mando (L1 + "
                     "stick) y vuelve a pulsar %s, o cancela la ruta. Si se despeja, sigue sola por la ruta original."
                     % ("%.0f m" % L if L else "muchos metros", "%.0f m" % rem if rem is not None else "menos",
                        "; el rodeo, en naranja en el mapa" if lr.get("path_latlon") else "", dl),
                     _act("accept_reroute", "Aceptar rodeo"), [_act("pause", "Pausa"), INCIDENT] + cancel, True,
                     progress=prog)
        if mi.get("no_alternative"):
            dest = mi.get("no_alternative") == "dest_blocked"
            return C("no_alt", "bad", "Sin alternativa: el único camino al destino está bloqueado" if dest else
                     "Sin alternativa: toma el mando o cancela",
                     ("El único camino conocido hasta el destino pasa por el tramo bloqueado. " if dest else
                      "No se conoce otro camino. ") + "Pasa el obstáculo con el mando (L1 + stick) y vuelve a "
                     "pulsar %s para seguir, elige otro destino, o cancela la ruta. Si se despeja, sigue sola." % dl,
                     None, [_act("pause", "Pausa"), INCIDENT] + cancel, progress=prog)
        rin = mi.get("reroute_in_s")
        later = (" en %d s" % int(math.ceil(rin))) if rin is not None and rin > 0.5 else ""
        if mi.get("block_narrow") and not mi.get("stuck"):
            b = mi.get("blockage_m")
            return C("narrow_blocked", "warn", "Modo estrecho: paso bloqueado%s" % (" a %.0f m" % b if b is not None
                                                                                  else ""),
                     "Hay algo en el paso estrecho: el robot espera parado a que se despeje (no rodea fuera del paso). "
                     "Si sigue bloqueado, busca otra ruta%s; si no la hay, pásalo con el mando o cancela." % later,
                     None, [_act("pause", "Pausa"), INCIDENT] + cancel, progress=prog)
        if mi.get("stuck"):
            return C("stuck", "warn", "Sin avance: busco otra ruta%s" % later, "El robot no avanza (¿paso demasiado "
                     "estrecho?): se busca otra ruta por la zona conocida.", None, [_act("pause", "Pausa"),
                                                                                          INCIDENT] + cancel,
                     progress=prog)
        b = mi.get("blockage_m")
        return C("blocked", "warn", "Bloqueado%s: busco otra ruta%s" % (" a %.0f m" % b if b is not None else "",
                                                                          later),
                 "Espera a que se despeje o a un rodeo; si sigue bloqueado, se busca otra ruta por la "
                 "zona conocida (sin pasar por aquí).", None, [_act("pause", "Pausa")] + cancel, progress=prog)
    if st in ("WAIT_LOCALIZATION", "STOPPED_LOCALIZATION"):
        t = "Esperando localización para empezar" if st == "WAIT_LOCALIZATION" else "Parado: esperando localización"
        return C("wait_loc", "info", t, "Sigue sola cuando la localización esté OK unos segundos.", None,
                 [_act("pause", "Pausa")] + cancel, progress=prog)
    if st == "ALIGNING":
        return C("aligning", "ok", "Orientándose al rumbo final", "Gira en el sitio hacia el rumbo que marcaste.",
                 _act("pause", "Pausa"), cancel, progress=prog)
    if st in ("PARKING", "LEAVING"):
        pk = mi.get("parking") or {}
        where = " en «%s»" % pk["spot"] if pk.get("spot") else ""
        if st == "PARKING":
            return C("parking", "ok", "Aparcando%s" % where, "Gira delante del hueco y entra marcha atrás, despacio. "
                     "Si algo se mete en medio se para; con el mando lo acabas tú.", _act("pause", "Pausa"), cancel)
        return C("leaving", "ok", "Saliendo del aparcamiento%s" % where.replace(" en ", " de "),
                 "Sale recto hacia delante, despacio, y luego sigue la ruta.", _act("pause", "Pausa"), cancel)
    dr = mi.get("door") or {}
    wline = door_width_line(dr, rw) if dr else None
    if st == "DOOR_WAIT":
        w = dr.get("waited_s") or 0.0
        lines = [wline] if wline else []
        if dr.get("glass"):
            lines.append({"level": "warn", "text": "Acristalada: el LiDAR puede no ver el cristal cerrado." + (
                " Confirma tú que está abierta." if dr.get("needs_confirm") else
                " Cruza cuando lleve abierta un rato y haya esperado unos segundos, o cuando lo confirmes.")})
        if dr.get("seen_open"):
            lines.append({"level": "info", "text": "El paso se ve libre."})
        if dr.get("timeout") or dr.get("needs_confirm"):
            title = "La puerta %s no se abre" % door_name(dr) if dr.get("timeout") else \
                "Puerta %s: confírmame que está abierta" % door_name(dr)
            return C("door_ask", "warn", title, "El robot espera parado delante (%.0f s). Ábrela o comprueba que está "
                     "abierta y pulsa «Puerta abierta: cruzar» (o suelta y vuelve a pulsar %s). Si no se puede, "
                     "cancela la ruta." % (w, dl), _act("door_confirm", "Puerta abierta: cruzar"),
                     [_act("pause", "Pausa"), INCIDENT] + cancel, True, lines=lines, progress=prog)
        kind = door_kind_es(dr)
        return C("door_wait", "info", "Esperando la puerta %s" % door_name(dr), "Parado a %.1f m de la puerta%s: "
                 "cruza cuando se vea abierta (%.0f s esperando)." % (max(dr.get("dist_m") or 0.0, 0.0),
                                                                       " (%s)" % kind if kind else "", w),
                 None, [_act("door_confirm", "Puerta abierta: cruzar"), _act("pause", "Pausa")] + cancel,
                 lines=lines, progress=prog)
    if st == "DOOR_CROSSING":
        return C("door_cross", "ok", "Cruzando la puerta %s" % door_name(dr), "Despacio y recto, sin rodeos%s." % (
            " · %.2f m/s" % mi["speed_limit"] if mi.get("speed_limit") else ""), _act("pause", "Pausa"), cancel,
            lines=[wline] if wline else [], progress=prog)
    if st in ACTIVE:
        lines = []
        if hk.get("battery") == "bad":
            lines.append(("bad", "Batería crítica (%.1f V): vuelve al laboratorio." % (hk.get("v") or 0.0)))
        if gate.get("armed") is False:
            lines.append(("warn", "EN SECO (desarmado): los comandos no llegan al robot, no se mueve."))
        fc = mi.get("front_clearance_m")
        still = s.get("still_s")
        stopped = gate.get("armed") is True and st in ("FOLLOWING", "DETOUR") and still is not None and \
            still >= STILL_S
        if dr.get("phase") == "approach":
            lines.append(("info", "Puerta %s a %.0f m: se acerca despacio y se parará delante." % (
                door_name(dr), max(dr.get("dist_m") or 0.0, 0.0))))
            if wline:
                lines.append((wline["level"], wline["text"]))
        text, level, sec = "", "ok", lab + cancel             # speed, limit and what is left: the strip over the card
        if stopped:
            level = "warn"
            why = ("obstáculo delante a %.1f m" % fc) if fc is not None and fc < 1.5 else \
                "el controlador no avanza (¿paso estrecho?)"
            text = "Parado %.0f s: %s. Espera, o pásalo con el mando (L1 + stick)." % (still, why)
        if mi.get("narrow"):
            lines.insert(0, ("info", "Paso estrecho: por el centro del hueco, despacio%s, sin rodeos fuera del paso; "
                                     "si algo lo bloquea, espera." % gap_text(mi.get("narrow_gap_m"))))
            title = "Modo estrecho" + (": parado" if stopped else ": rodeando dentro del paso" if st == "DETOUR"
                                       else "")
            return C("narrow", level, title, text, _act("pause", "Pausa"), sec,
                     lines=[{"level": a, "text": b} for a, b in lines], progress=prog)
        title = ("Parado: obstáculo delante" if fc is not None and fc < 1.5 else "Parado: no avanza") if stopped else \
            "Rodeando un obstáculo" if st == "DETOUR" else "En marcha"
        return C("following", level, title, text, _act("pause", "Pausa"), sec,
                 lines=[{"level": a, "text": b} for a, b in lines], progress=prog)
    idle_text = "Toca el mapa donde quieras ir (mejor sobre la zona verde) o busca un edificio."
    if hw_idle is not None:
        return hw_idle
    if st == "SUCCEEDED":
        if mi.get("code") == "goal_reached_near":       # stuck within goal_stuck_tol_m (1.5 m) of the end: arrived
            return C("done", "ok", "Ruta completada (cerca del destino)", idle_text, lines=[{
                "level": "info", "text": "Se paró a menos de 1.5 m del final (algo delante o un paso justo) y se da por "
                "llegada."}])
        if mi.get("code") == "parked":
            return C("done", "ok", "Ruta completada y aparcado", idle_text)
        if mi.get("code") == "goal_reached_no_park":
            return C("done", "warn", "Ruta completada sin aparcar", idle_text, lines=[{
                "level": "warn", "text": "No aparcó: %s. Acaba de aparcar con el mando (L1 + stick)." % park_note_es(
                    mi.get("park_note"))}])
        return C("done", "ok", "Ruta completada", idle_text, lines=[{"level": "warn", "text": "Rumbo final no aplicado: "
                 "no hay sitio para girar en el sitio."}] if mi.get("code") == "goal_reached_no_turn" else [])
    if st in ("FAILED", "REFUSED"):
        if mi.get("code") == "leave_failed":
            return C("failed", "bad", "No pudo salir del aparcamiento: %s" % park_note_es(mi.get("park_note")),
                     "El robot está parado. Sácalo con el mando (L1 + stick) y vuelve a enviar la ruta.",
                     secondary=[INCIDENT])
        return C("failed", "bad", "%s: %s" % (MISSION_ES[st], fail_reason(mi)), "El robot está parado. " + NEXT_ES,
                 secondary=[INCIDENT] if st == "FAILED" else [])
    if st == "CANCELED":
        return C("canceled", "info", "Ruta cancelada", idle_text)
    lines = [{"level": "warn", "text": "Localización degradada: se navega más despacio."}] if lst == "DEGRADED" else []
    if hk.get("battery") in ("warn", "bad"):
        lines.append({"level": hk["battery"], "text": "Batería %s (%.1f V)." % (
            "crítica: carga el robot antes de salir" if hk["battery"] == "bad" else "baja: rutas cortas",
            hk.get("v") or 0.0)})
    return C("idle", "ok", "Listo", idle_text, lines=lines, secondary=lab)


def explain(now, s):
    """Why the robot does (not) move: list of {level, code, text} (Spanish), most important first.
    s: dict with keys loc, mission, gate, joy, speed, nav_running, armed (see NavModel.inputs)."""
    out = []

    def add(level, code, text):
        out.append({"level": level, "code": code, "text": text})
    loc, mi, gate, joy = s.get("loc") or {}, s.get("mission") or {}, s.get("gate") or {}, s.get("joy") or {}
    st = mi.get("state")
    reason = gate.get("reason")
    if not s.get("nav_running"):
        add("info", "nav_off", "Navegación no arrancada: solo se muestra la localización")
    if (gate.get("stop") or {}).get("latched"):
        src = STOP_SRC_ES.get(gate["stop"].get("source") or "")
        add("bad", "stop", "STOP activo%s: parado hasta «Reanudar» (GUI o botón de reanudar del mando); %s" % (
            " (%s)" % src if src else "", no_release(s).replace("Ni", "ni", 1)))
    if reason == "e_stop":
        add("bad", "e_stop", "Bloqueo e_stop del twist_mux activo")
    if reason == "obstacle_layer_stale":
        add("bad", "layer", "Capa de obstáculos sin datos: autonomía a cero")
    hk = s.get("husky") or {}
    if hk.get("e_stop"):
        add("bad", "hw_estop", "Seta de emergencia del robot pulsada: motores sin corriente")
    elif hk.get("lockout"):
        add("bad", "hw_lockout", "Controlador del Husky bloqueado (lockout): motores sin corriente")
    if hk.get("battery") in ("warn", "bad"):
        add(hk["battery"], "battery", "Batería %s: %.1f V" % ("crítica" if hk["battery"] == "bad" else "baja",
                                                             hk.get("v") or 0.0))
    lst = loc.get("status")
    if loc.get("age") is None or loc.get("age") > 2.0:
        add("bad" if s.get("nav_running") else "warn", "loc_stale", "Sin estado de localización")
    elif lst == "LOST":
        add("bad", "loc_lost", "Localización perdida: parado hasta recuperarla")
    elif lst == "OUT_OF_MAP":
        add("bad", "loc_out", "Fuera del mapa y sin posición segura: parado")
    elif lst == "DEGRADED":
        add("warn", "loc_degraded", "Localización degradada: velocidad limitada")
    if loc.get("in_map") is False and lst in ("OK", "DEGRADED"):
        add("info", "exploring", "Explorando fuera del mapa%s: posición por %s" % (
            " (a %.0f m)" % loc["map_distance"] if loc.get("map_distance") is not None else "",
            "RTK" if "RTK" in str(loc.get("reason")) else "odometría"))
    dl = s.get("deadman_label", "el dead-man")
    if joy.get("in_use") or reason == "joystick" or st == "OVERRIDE":
        add("warn", "joystick", "Mando en uso (L1 + stick): el mando manda y la ruta queda en pausa")
    if reason == "deadman_released" or (st == "HELD" and mi.get("hold") == "deadman_released"):
        add("warn", "deadman", "Dead-man suelto: mantén pulsado %s para avanzar (sigue al volver a pulsarlo)" % dl)
    elif st == "HELD":
        h = mi.get("hold") or reason
        add("warn", "held", "Retenido por el limitador de velocidad (%s)" % HOLD_ES.get(h, "motivo de seguridad"))
    if st == "PAUSED":
        pb = mi.get("paused_by")
        if pb == "joystick":
            add("warn", "paused_joy", "Ruta en pausa tras usar el mando: suelta y vuelve a pulsar %s para continuar "
                "(o «Reanudar»)" % dl)
        elif pb == "offroute":
            add("warn", "offroute", "Robot lejos de la ruta sin camino conocido de vuelta: acércalo con el mando y "
                "reanuda")
        elif pb != "stop":                                  # the STOP line says it
            add("warn", "paused", "Ruta en pausa (GUI): pulsa «Reanudar»")
    if st == "BLOCKED":
        if mi.get("block_narrow") and not mi.get("no_alternative") and not mi.get("stuck"):
            add("warn", "narrow_blocked", "Paso estrecho bloqueado: espera a que se despeje (no rodea fuera del paso)")
        elif mi.get("no_alternative") == "narrow_place":
            add("warn", "narrow_place", narrow_place_text(mi.get("narrow_place") or {}))
        elif mi.get("no_alternative") == "long_reroute":
            L = (mi.get("long_reroute") or {}).get("length_m")
            add("warn", "long_reroute", "Bloqueada; la alternativa es un rodeo muy largo%s: acéptalo, pasa con el mando "
                "o cancela" % (" (%.0f m)" % L if L else ""))
        elif mi.get("no_alternative"):
            add("bad", "no_alt", "Bloqueada y sin otra ruta por la zona conocida: pasa con el mando o cancela")
        elif mi.get("stuck"):
            add("warn", "stuck", "Sin avance desde hace un rato: se busca alternativa")
        else:
            b = mi.get("blockage") or {}
            add("warn", "blocked", "Ruta bloqueada%s: esperando / buscando alternativa" % (
                " a %.1f m" % b["dist_m"] if b.get("dist_m") is not None else ""))
    if st == "DETOUR":
        add("info", "detour", "Rodeando un obstáculo dentro del corredor")
    if st == "ALIGNING":
        add("info", "aligning", "Girando en el sitio hacia el rumbo final")
    if st == "PARKING":
        add("info", "parking", "Aparcando: gira y entra marcha atrás despacio")
    if st == "LEAVING":
        add("info", "leaving", "Saliendo del aparcamiento hacia delante")
    dr = mi.get("door") or {}
    if st == "DOOR_WAIT":
        add("warn" if dr.get("timeout") or dr.get("needs_confirm") else "info", "door_wait",
            "Parado delante de la puerta %s: %s" % (door_name(dr), "confirma que está abierta" if
                                                     dr.get("timeout") or dr.get("needs_confirm") else
                                                     "esperando a que se abra"))
    if st == "DOOR_CROSSING":
        add("info", "door_cross", "Cruzando la puerta %s despacio" % door_name(dr))
    if mi.get("narrow") and st in ACTIVE:
        add("info", "narrow", "Modo estrecho: por el centro del paso, despacio")
    if st == "WAIT_LOCALIZATION":
        add("info", "wait_loc", "Esperando localización OK para empezar")
    if st == "STOPPED_LOCALIZATION":
        add("bad" if lst in ("LOST", "OUT_OF_MAP") else "warn", "stopped_loc",
            "Parado por la localización (%s)" % LOC_ES.get(lst, "sin datos").lower())
    if mi.get("unexpected_obstacle_m") is not None and st in ACTIVE:
        add("info", "near", "Obstáculo imprevisto (persona) a %.1f m: velocidad máx. %.2f m/s" % (
            mi["unexpected_obstacle_m"], mi.get("speed_limit") or 0.0))
    if mi.get("front_clearance_m") is not None and st in ACTIVE and mi["front_clearance_m"] < 2.0:
        add("info", "front", "Obstáculo delante a %.1f m: frenando" % mi["front_clearance_m"])
    if reason in ("route_manager_stale",) and s.get("nav_running"):
        add("warn", "rm_stale", "El gestor de rutas no responde")
    if st in ("FAILED", "REFUSED"):
        add("bad", "failed", "%s: %s" % (MISSION_ES.get(st, st), fail_reason(mi)))
    elif st in ("SUCCEEDED", "CANCELED"):
        add("ok" if st == "SUCCEEDED" else "info", "done", MISSION_ES.get(st, st))
    if st in ACTIVE and gate.get("armed") is False:
        add("info", "dryrun", "En seco (desarmado): los comandos no llegan al robot")
    v = (s.get("speed") or {}).get("v")
    if st in ACTIVE and not out and v is not None and abs(v) < 0.03 and reason in ("ok", "slow_trigger"):
        add("info", "starting", "Arrancando (el controlador aún no mueve el robot)")
    if not out:
        if st in ACTIVE:
            add("ok", "moving", "En marcha")
        elif st in (None, "IDLE") and s.get("nav_running"):
            add("ok", "idle", "Listo: sin ruta")
    out.sort(key=lambda r: -LEVELS.index(r["level"]))
    return out


class NavModel(object):
    """Latest inputs + payload builders. Every on_* is thread-safe (the ROS callbacks run in their own threads)."""

    def __init__(self, enu=None, map_version=None, clock=time.monotonic, deadman_label="L2", fast_label="R2"):
        self.enu, self.map_version = enu, map_version
        self.clock = clock
        self.lock = threading.RLock()
        self.loc = {}                 # status, reason, sigma_xy, sigma_yaw_deg, lock, segment, fastlio, t
        self.pose = None              # (x, y, yaw, t, source) map frame
        self.cov = None               # (sigma_xy, sigma_yaw_deg, t) from /localization/pose
        self.gnss = None              # (lat, lon, sigma, t), valid fixes only
        self.gnss_fix = None          # (NavSatStatus, sigma, t) of the last message, with or without a fix
        self.mission = None           # route manager status dict + "t"
        self.gate = None              # gate state dict + "t"
        self.joy_t = None
        self.joy_cmd_t = None
        self.speed = None             # (v, w, t)
        self.logger = None            # map_session_logger status + "t"
        self.husky = None             # husky.summary() of /status + "t" + "raw"
        self.fastlio = collections.deque(maxlen=50)     # arrival times of /odometry/fastlio
        self.route = {"id": 0, "geojson": None}
        self.trail = Trail()
        self.events = EventLog()
        self.health = {}
        self.mode = {}
        self.occ = None               # {"png": bytes, "bounds": [[s, w], [n, e]], ...}
        self.deadman_label, self.fast_label = deadman_label, fast_label
        self.nav_expected = True
        self.robot_width_m = ROBOT_WIDTH_M
        self.still_since = None       # clock() since the robot stopped moving (|v| < 0.05 m/s), None while moving
        self.loc_lock_event = None    # last lock_tentative / lock_confirmed {kind, score, t}
        self.loc_prior = None         # last operator prior {text, t}
        self.used_wh = 0.0            # energy taken from the battery since the GUI started (its % says nothing: husky.py)

    # ------------------------------------------------------------------ inputs
    def latlon(self, x, y):
        lat, lon, _ = self.enu.to_geodetic([x, y, 0.0])
        return float(lat), float(lon)

    def on_loc_status(self, message, values):
        with self.lock:
            prev = self.loc.get("status")
            v = dict(values)
            self.loc = {"status": message.strip().upper(), "reason": v.get("reason"),
                        "sigma_xy": _r(v.get("sigma_xy"), 3), "sigma_yaw_deg": _r(v.get("sigma_yaw_deg"), 2),
                        "lock": v.get("lock"), "segment": v.get("segment"), "fastlio": v.get("fastlio"),
                        "map_distance": _r(v.get("map_distance"), 1), "registrations_ok": _int(v.get(
                            "registrations_ok")), "registration_failures": _int(v.get("registration_failures")),
                        "last_registration_age": _r(v.get("last_registration_age"), 1),
                        "in_map": {"True": True, "False": False}.get(str(v.get("in_map")), v.get("in_map")),
                        "t": self.clock()}
            if prev != self.loc["status"]:
                lvl = {"OK": "info", "DEGRADED": "warn"}.get(self.loc["status"], "bad")
                self.events.add("loc", "Localización: %s" % LOC_ES.get(self.loc["status"], self.loc["status"]), lvl,
                                es=True)

    def on_pose(self, x, y, yaw, source="tf"):
        with self.lock:
            self.pose = (x, y, yaw, self.clock(), source)
            if self.enu is not None:
                self.trail.add((x, y), self.latlon(x, y))

    def on_pose_cov(self, sigma_xy, sigma_yaw_deg):
        with self.lock:
            self.cov = (sigma_xy, sigma_yaw_deg, self.clock())

    def on_gnss(self, lat, lon, sigma):
        with self.lock:
            self.gnss = (lat, lon, sigma, self.clock())

    def on_gnss_fix(self, status, sigma):
        with self.lock:
            self.gnss_fix = (status, sigma, self.clock())

    def on_mission(self, st):
        with self.lock:
            prev = (self.mission or {}).get("state")
            self.mission = dict(clean(st), t=self.clock())
            if prev != st.get("state") and self.still_since is not None:
                self.still_since = self.clock()          # a new state (e.g. starting a route): a new grace period
            if st.get("map_version") and st["map_version"] != self.map_version and self.map_version is not None:
                self.events.add("ruta", "El gestor de rutas usa el mapa %s (GUI: %s)" % (st["map_version"],
                                                                                    self.map_version), "warn")
            if prev is not None and prev != st.get("state") and st.get("state") in MISSION_ES:
                pass                                         # the route manager's own events say it

    def on_route_event(self, text, t=None):
        with self.lock:
            lvl = "warn" if any(k in text for k in ("BLOCKED", "FAILED", "HELD", "OVERRIDE", "STOP", "blocked")) \
                else "info"
            self.events.add("ruta", text, lvl, t)

    def on_loc_event(self, e):
        with self.lock:
            kind = e.get("kind", "")
            if kind in ("segment",):
                return
            if kind in LOCK_KINDS:
                self.loc_lock_event = {"kind": kind, "score": _r((e.get("data") or {}).get("score"), 2),
                                       "t": self.clock()}
            elif kind == "prior":
                self.loc_prior = {"text": e.get("text", ""), "t": self.clock()}
            lvl = "bad" if kind in ("odometry_failure", "restart_request", "unlock") else \
                "warn" if kind in ("reloc_failed", "out_of_map", "conflict", "gnss_conflict", "fastlio_reset") else "info"
            self.events.add("loc", "%s: %s" % (kind, e.get("text", "")), lvl)

    def on_gate(self, st):
        with self.lock:
            prev = self.gate or {}
            self.gate = dict(clean(st), t=self.clock())
            was, now_l = (prev.get("stop") or {}).get("latched"), (st.get("stop") or {}).get("latched")
            if was is not None and was != now_l:
                self.events.add("limitador", "STOP %s%s" % ("ACTIVADO" if now_l else "liberado", " (%s)" % STOP_SRC_ES[
                    st["stop"].get("source")] if st["stop"].get("source") in STOP_SRC_ES else ""),
                    "bad" if now_l else "info", es=True)
            if "armed" in prev and prev.get("armed") != st.get("armed"):
                self.events.add("limitador", "ARMADO: los comandos van al robot (%s)" % st.get("cmd_out") if st.get(
                    "armed") else "Desarmado: en seco", "warn" if st.get("armed") else "info", es=True)

    def on_joy(self):
        with self.lock:
            self.joy_t = self.clock()

    def on_joy_cmd(self):
        with self.lock:
            self.joy_cmd_t = self.clock()

    def on_speed(self, v, w):
        with self.lock:
            now = self.clock()
            self.speed = (v, w, now)
            if abs(v or 0.0) >= 0.05:
                self.still_since = None
            elif self.still_since is None:
                self.still_since = now

    def on_logger(self, st):
        with self.lock:
            self.logger = dict(clean(st), t=self.clock())

    def on_husky(self, raw):
        """raw: husky.parse() of /status (or the demo's dict)."""
        from nav_gui import husky as HK
        with self.lock:
            prev, now = self.husky or {}, self.clock()
            sm = HK.summary(raw)
            if prev and now - prev["t"] <= HUSKY_TIMEOUT_S:
                self.used_wh += (sm["v"] or 0.0) * sum(sm["currents"]) * (now - prev["t"]) / 3600.0
            sm["used_wh"] = round(self.used_wh)
            self.husky = dict(sm, t=now, raw={k: (round(v, 2) if isinstance(v, float) else v)
                                                        for k, v in raw.items()})
            for k, on, off in (("e_stop", "Seta de emergencia PULSADA: motores sin corriente", "Seta de emergencia "
                                "soltada"), ("lockout", "Controlador del Husky bloqueado (lockout)", "Lockout del "
                                             "controlador liberado")):
                if k in prev and prev[k] != sm[k]:
                    self.events.add("husky", on if sm[k] else off, "bad" if sm[k] else "info", es=True)
            if prev.get("battery") not in (None, sm["battery"]) and sm["battery"] != "ok":
                self.events.add("husky", "Batería %s: %.1f V" % ("crítica" if sm["battery"] == "bad" else "baja",
                                                                 sm["v"] or 0.0), sm["battery"], es=True)

    def on_fastlio(self):
        self.fastlio.append(self.clock())

    def on_route(self, geojson_str):
        with self.lock:
            try:
                gj = json.loads(geojson_str) if geojson_str else None
            except ValueError:
                gj = None
            self.route = {"id": self.route["id"] + 1, "geojson": gj}

    def set_mode(self, mode):
        with self.lock:
            prev = self.mode
            self.mode = dict(mode)
            if prev and (prev.get("running"), prev.get("mode")) != (mode.get("running"), mode.get("mode")):
                names = {"record": "grabar mapa", "localize": "localizar", "nav": "navegar"}
                self.events.add("modo", "modo: %s" % (names.get(mode.get("mode"), mode.get("mode"))
                                                      if mode.get("running") else "parado"), "info")

    def user_event(self, text, level="info"):
        with self.lock:
            return self.events.add("gui", text, level)

    # ------------------------------------------------------------------ payloads
    def deadman_names(self):
        """The trigger to hold, as the operator knows it: «L2», or «L2 o R2» when the gate has two speeds."""
        two = ((self.gate or {}).get("deadman") or {}).get("two_speeds")
        return "%s o %s" % (self.deadman_label, self.fast_label) if two else self.deadman_label

    def gnss_quality(self, now):
        """{q: rtk (fixed) | float | gps | none, sigma_m} of the last GNSS message, or None without messages."""
        if self.gnss_fix is None or now - self.gnss_fix[2] > GNSS_TIMEOUT_S:
            return None
        st, sigma, _ = self.gnss_fix
        if st < 0:
            return {"q": "none", "sigma_m": None}
        q = "gps" if st < 2 else "rtk" if sigma < RTK_FIXED_SIGMA_M else "float"
        return {"q": q, "sigma_m": _r(sigma, 2 if sigma < 1.0 else 0)}

    def session_state(self, now):
        """The map session being recorded: {on, km, disabled (full disk)}, or None when its recorder is not running."""
        lg = self.logger
        if not lg or now - lg["t"] > 5.0:
            return None
        return {"on": bool(lg.get("recording")), "disabled": bool(lg.get("disabled")),
                "km": _r((lg.get("run_path_m") or lg.get("path_m") or 0.0) / 1000.0, 2)}

    def fastlio_rate(self, now=None):
        now = self.clock() if now is None else now
        ts = [t for t in self.fastlio if now - t <= 5.0]
        if len(ts) < 2:
            return 0.0
        return round((len(ts) - 1) / max(ts[-1] - ts[0], 1e-3), 1)

    def inputs(self, now):
        loc = dict(self.loc)
        loc["age"] = _age(now, loc.get("t"))
        mi = dict(self.mission) if self.mission and now - self.mission["t"] <= 3.0 else {}
        gate = dict(self.gate) if self.gate and now - self.gate["t"] <= 3.0 else {}
        joy = {"connected": self.joy_t is not None and now - self.joy_t <= 2.0,
               "in_use": self.joy_cmd_t is not None and now - self.joy_cmd_t <= 0.6}
        speed = {"v": _r(self.speed[0]), "w": _r(self.speed[1])} if self.speed and now - self.speed[2] <= 1.0 else {}
        hk = {k: v for k, v in self.husky.items() if k not in ("t", "raw")} \
            if self.husky and now - self.husky["t"] <= HUSKY_TIMEOUT_S else {}
        still = round(now - self.still_since, 1) if speed and self.still_since is not None else None
        return {"loc": loc, "mission": mi, "gate": gate, "joy": joy, "speed": speed, "husky": hk,
                "nav_running": bool(mi) or bool(gate), "deadman_label": self.deadman_names(), "still_s": still,
                "slow_label": self.deadman_label, "fast_label": self.fast_label, "robot_width_m": self.robot_width_m,
                "triggers": triggers_text(gate, self.deadman_label, self.fast_label),
                "gnss": self.gnss_quality(now), "rec": self.session_state(now)}

    def live(self, now=None):
        with self.lock:
            now = self.clock() if now is None else now
            s = self.inputs(now)
            pose = None
            if self.pose is not None and now - self.pose[3] <= 2.0 and self.enu is not None:
                x, y, yaw = self.pose[:3]
                lat, lon = self.latlon(x, y)
                sxy = self.cov[0] if self.cov and now - self.cov[2] <= 1.5 else s["loc"].get("sigma_xy")
                syaw = self.cov[1] if self.cov and now - self.cov[2] <= 1.5 else s["loc"].get("sigma_yaw_deg")
                pose = {"lat": round(lat, 7), "lon": round(lon, 7), "yaw_deg": round(math.degrees(yaw), 0),
                        "sxy": _r(sxy, 2), "syaw": _r(syaw, 1), "src": self.pose[4], "x": round(x, 1),
                        "y": round(y, 1)}
            elif self.gnss is not None and now - self.gnss[3] <= 3.0:
                pose = {"lat": round(self.gnss[0], 7), "lon": round(self.gnss[1], 7), "yaw_deg": None,
                        "sxy": _r(self.gnss[2], 1), "syaw": None, "src": "gnss"}
            mi, gate = s["mission"], s["gate"]
            m = {k: mi.get(k) for k in ("state", "message", "progress_m", "remaining_m", "length_m", "speed_limit",
                                        "cross_track_m", "current_edge", "unexpected_obstacle_m", "front_clearance_m",
                                        "paused_by", "hold", "travelled_m", "reroutes", "map_version", "code",
                                        "error", "stuck", "reroute_in_s", "no_alternative", "final_yaw_deg",
                                        "narrow", "narrow_gap_m", "block_narrow", "door", "shaped",
                                        "long_reroute", "detour_latlon", "narrow_place", "warnings", "parking",
                                        "park_note")} \
                if mi else {}
            if mi.get("blockage"):
                m["blockage_m"] = _r(mi["blockage"].get("dist_m"), 1)
            if mi:
                s["mission"] = dict(mi, blockage_m=m.get("blockage_m"))
            g = {k: gate.get(k) for k in ("reason", "limit", "armed", "stop", "deadman", "cmd_in", "out",
                                          "cmd_out", "max_speed", "slow_speed")} if gate else {}
            if g.get("out"):
                g["out"] = [_r(v) for v in g["out"]]
            loc = {k: s["loc"].get(k) for k in ("status", "reason", "sigma_xy", "sigma_yaw_deg", "lock", "segment",
                                                "map_distance", "in_map", "registrations_ok", "registration_failures",
                                                "last_registration_age")}
            loc["stale"] = s["loc"].get("age") is None or s["loc"]["age"] > 2.0
            for k, e in (("last_lock", self.loc_lock_event), ("last_prior", self.loc_prior)):
                if e:
                    loc[k] = dict({a: b for a, b in e.items() if a != "t"}, age_s=round(now - e["t"]))
            return {"pose": pose, "loc": loc, "mission": m, "gate": g, "speed": s["speed"], "joy": s["joy"],
                    "husky": s["husky"] or None, "why": explain(now, s), "card": card(s, self.mode),
                    "nav": s["nav_running"], "still_s": s["still_s"], "vitals": vitals(s), "triggers": s["triggers"]}

    def route_payload(self):
        with self.lock:
            return dict(self.route)

    def trail_payload(self, full=False):
        with self.lock:
            if full:                     # a (re)connecting browser; the broadcast pointer is not touched
                return {"full": True, "points": list(self.trail.pts)}
            pts = self.trail.new_points()
            return {"full": False, "points": pts} if pts else None

    def health_payload(self, extra=None):
        with self.lock:
            now = self.clock()
            lg = None
            if self.logger and now - self.logger["t"] <= 5.0:
                lg = {k: self.logger.get(k) for k in ("recording", "session", "keyframes", "path_m", "run_path_m",
                                                      "closed_count", "disabled")}
            h = {"fastlio_hz": self.fastlio_rate(now), "fastlio": self.loc.get("fastlio"),
                 "fastlio_restarts": max(int(self.loc["segment"]) - 1, 0) if str(self.loc.get("segment", "")).isdigit()
                 else None, "loc_sigma_xy": self.loc.get("sigma_xy"), "logger": lg}
            if self.husky and now - self.husky["t"] <= HUSKY_TIMEOUT_S:
                h["husky_raw"] = self.husky.get("raw")
            h.update(self.health)
            if extra:
                h.update(extra)
            return h

    def snapshot(self):
        """Everything a (re)connecting browser needs."""
        with self.lock:
            return {"map_version": self.map_version, "live": self.live(), "route": self.route_payload(),
                    "trail": self.trail_payload(full=True), "events": self.events.last(100),
                    "health": self.health_payload(), "mode": dict(self.mode)}
