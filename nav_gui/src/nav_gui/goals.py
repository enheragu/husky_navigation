"""Destinations of the navigation GUI (ROS-free; Python 3.8+): every point the operator gives (a click, a stop, a
building entrance, a marked point) is snapped to the usable path graph with the route planner's own rule
(nav_bringup.route_core.GraphRouter.snap = umh_map_builder.routing.RoutePlanner.snap: driven edges only unless
"permitir tramos no recorridos", main component) BEFORE the route is planned, so a destination never fails silently:

- snapped <= router.max_snap_m (15 m, the planner's own limit): used as is (the page still shows the snapped point);
- up to max_m (100 m): adjusted to the nearest usable point and flagged («Parada 2: la marcaste a 61 m del camino
  recorrido más cercano; se ajusta a ese punto»);
- farther: refused, naming the point;
- the robot (every route starts at the robot) farther than max_snap_m: refused («el robot está a 23 m del camino»).

The route manager then gets the snapped points (on the graph: its own snap moves them by ~0 m). Codes and fields are
for the page (which marker to highlight); `message` / `notes` are the Spanish wording shown to the operator.
"""
import math

import numpy as np

POINT_KINDS = ("click", "building", "entrance", "poi")


def label_for(i, n, labels=None):
    if labels and i < len(labels) and labels[i]:
        return str(labels[i])
    return "Destino" if n == 1 else "Parada %d" % (i + 1)


def path_word(allow_inferred):
    return "camino más cercano (incluidos tramos no recorridos)" if allow_inferred else \
        "camino recorrido más cercano"


class Destinations(object):
    def __init__(self, router, enu, max_m=100.0):
        """router: nav_bringup.route_core.GraphRouter of the GUI's map version (the route manager's routing params);
        enu: the version's EnuFrame; max_m: farthest a point is adjusted to the graph (farther: refused)."""
        self.router, self.enu, self.max_m = router, enu, float(max_m)

    @property
    def silent_m(self):
        return self.router.max_snap_m

    def xy(self, lat, lon):
        e = np.atleast_2d(self.enu.to_enu(np.array([float(lat)]), np.array([float(lon)]), np.array([self.enu.h0])))
        return e[0, :2]

    def latlon(self, xy):
        lat, lon, _ = self.enu.to_geodetic(np.array([[float(xy[0]), float(xy[1]), 0.0]]))
        return round(float(lat[0]), 7), round(float(lon[0]), 7)

    def snap(self, lat, lon, allow_inferred=False):
        """One point -> {lat, lon (snapped), click [lat, lon], dist_m, edge, driven, level ok | adjusted | far}."""
        s = self.router.snap(self.xy(lat, lon), allow_inferred)
        d = s["dist_m"]
        la, lo = self.latlon(s["xy"])
        return {"lat": la, "lon": lo, "click": [round(float(lat), 7), round(float(lon), 7)], "dist_m": round(d, 1),
                "edge": s["edge"], "driven": s["driven"],
                "level": "ok" if d <= self.silent_m else "adjusted" if d <= self.max_m else "far"}

    def robot(self, robot_xy, allow_inferred=False):
        """The robot's distance to the usable graph (routes start there): {dist_m, ok, max_m} or None (no pose)."""
        if robot_xy is None:
            return None
        s = self.router.snap(np.asarray(robot_xy, float)[:2], allow_inferred)
        return {"dist_m": round(s["dist_m"], 1), "ok": s["dist_m"] <= self.silent_m, "max_m": self.silent_m}

    def prepare(self, req, robot_xy):
        """A plan / go request from the page -> {ok, request (waypoints replaced by the snapped ones), points, robot,
        notes [Spanish], code, point, message}. Requests by edge ids / route GeoJSON (saved routes) keep their form:
        only the robot is checked."""
        ai = bool(req.get("allow_inferred"))
        out = {"ok": True, "request": dict(req), "points": [], "notes": [], "code": None, "point": None,
               "message": ""}
        if req.get("waypoints"):
            wps = req["waypoints"]
            labels, kinds = req.get("labels") or [], req.get("kinds") or []
            pts = []
            for i, p in enumerate(wps):
                sp = self.snap(p[0], p[1], ai)
                sp["label"] = label_for(i, len(wps), labels)
                sp["kind"] = kinds[i] if i < len(kinds) and kinds[i] in POINT_KINDS else "click"
                pts.append(sp)
            out["points"] = pts
            for i, sp in enumerate(pts):
                verb = "la marcaste a" if sp["kind"] == "click" else "está a"
                if sp["level"] == "far" and out["code"] is None:
                    out.update(ok=False, code="point_far", point=i, message=(
                        "%s: %s %.0f m del %s (máx. %.0f m): demasiado lejos. Ponla más cerca de un camino verde%s." % (
                            sp["label"], verb, sp["dist_m"], path_word(ai), self.max_m,
                            "" if ai else " o activa «permitir tramos no recorridos»")))
                elif sp["level"] == "adjusted":
                    out["notes"].append({"point": i, "level": "warn", "text": "%s: %s %.0f m del %s; se ajusta a ese "
                                         "punto" % (sp["label"], verb, sp["dist_m"], path_word(ai))})
            out["request"]["waypoints"] = [[sp["lat"], sp["lon"]] for sp in pts]
        out["request"].pop("labels", None)
        out["request"].pop("kinds", None)
        rb = self.robot(robot_xy, ai)
        out["robot"] = rb
        if out["ok"]:
            if rb is None:
                out.update(ok=False, code="no_pose", message="Posición del robot desconocida (sin localización en el "
                           "mapa): no se puede planificar desde el robot. Relocalízalo.")
            elif not rb["ok"]:
                out.update(ok=False, code="robot_far", message=(
                    "El robot está a %.0f m del %s (máx. %.0f m): acércalo con el mando (L1 + stick) o relocalízalo "
                    "si su posición en el mapa está mal." % (rb["dist_m"], path_word(ai), rb["max_m"])))
        return out


def planner_failure(res, labels_n=0, labels=None):
    """Spanish message for a planner refusal that passed the checks above (the raw message stays in the logs).
    res: the back end's plan / go result; its optional "error" is a structured routing.RouteError (kind, point
    (index in [robot, waypoints...]), dist_m)."""
    e = res.get("error") or {}
    if e.get("kind") == "snap" and e.get("point") is not None:
        k = int(e["point"])
        who = "El robot" if k == 0 else label_for(k - 1, labels_n, labels)
        return "%s está a %.0f m del camino recorrido más cercano (máx. %.0f m)" % (who, e.get("dist_m") or 0.0,
                                                                                   e.get("max_m") or 15.0)
    if e.get("kind") == "disconnected" and e.get("point") is not None:
        k = int(e["point"])
        if k == 0:
            return "El robot está en caminos sin conexión con los del destino"
        return "%s está en caminos sin conexión con donde está el robot" % label_for(k - 1, labels_n, labels)
    code = res.get("code")
    if code == "needs_inferred":
        return "La ruta necesita tramos no recorridos: activa «permitir tramos no recorridos» (Opciones de ruta)"
    if code == "nav_off":
        return res.get("message") or "La navegación no está arrancada"
    return "El planificador no encontró ruta (detalle en Depuración)"


def eta_s(length_m, speed):
    """Rough time to drive length_m at the speed limit (people, curves and waits make it longer)."""
    v = max(float(speed or 0.5) * 0.85, 0.05)
    return int(math.ceil(float(length_m or 0.0) / v))
