"""Destinations of the navigation GUI (ROS-free; Python 3.8+): every point the operator gives (a click, a stop, a
building entrance, a marked point) is snapped to the usable ground with the route planner's own rule (the `snap`
of its router, nav_bringup.grid_router: known ground only unless «permitir caminos no recorridos», the part
connected to the driven one) BEFORE the route is planned, so a destination never fails silently:

- snapped <= router.max_snap_m (15 m, the planner's own limit): used as is (the page still shows the snapped point);
- up to max_m (100 m): adjusted to the nearest usable point and flagged («Parada 2: la marcaste a 61 m de
  la zona conocida; se ajusta al punto más cercano»);
- farther: refused, naming the point;
- outside the campus perimeter (the map's, when it has one): refused, also next to known ground; the robot too;
- the robot (every route starts at the robot) farther than max_snap_m: refused («el robot está a 23 m de la zona conocida»),
  and so is a robot that would cross ground the map does not let it drive to get there (the router's `direct`).

The route manager then gets the snapped points (its own snap moves them by ~0 m). Codes and fields are
for the page (which marker to highlight); `message` / `notes` are the Spanish wording shown to the operator.
"""
import math

import numpy as np

from nav_bringup.grid_router import inside

POINT_KINDS = ("click", "building", "entrance", "poi")
OFFER_M = 3.0               # a point moved more than this: the page offers the permission, if it brings it closer


def label_for(i, n, labels=None):
    if labels and i < len(labels) and labels[i]:
        return str(labels[i])
    return "Destino" if n == 1 else "Parada %d" % (i + 1)


def path_word(allow_inferred):
    return "los caminos permitidos" if allow_inferred else "la zona conocida"


class Destinations(object):
    def __init__(self, router, enu, max_m=100.0, perimeter=None):
        """router: the planner's router of the GUI's map version (nav_bringup.grid_router.load_router, with the route
        manager's routing params); enu: the version's EnuFrame; max_m: farthest a point is adjusted to the usable ground
        (farther: refused); perimeter: grid_router.load_perimeter, the autonomy does not go outside it (None: no limit)."""
        self.router, self.enu, self.max_m = router, enu, float(max_m)
        self.limit = perimeter or []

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
        """One point -> {lat, lon (snapped), click [lat, lon], dist_m, edge, driven, level ok | adjusted | far | outside
        (of the campus perimeter)}."""
        q = self.xy(lat, lon)
        s = self.router.snap(q, allow_inferred)
        d = s["dist_m"]
        la, lo = self.latlon(s["xy"])
        return {"lat": la, "lon": lo, "click": [round(float(lat), 7), round(float(lon), 7)], "dist_m": round(d, 1),
                "edge": s["edge"], "driven": s["driven"],
                "level": "outside" if self.limit and not inside(q, self.limit) else
                         "ok" if d <= self.silent_m else "adjusted" if d <= self.max_m else "far"}

    def robot(self, robot_xy, allow_inferred=False):
        """The robot's distance to the usable ground (routes start there): {dist_m, ok, max_m, outside (of the campus),
        blocked (near it, but not straight to it over ground of the map)} or None (no pose)."""
        if robot_xy is None:
            return None
        q = np.asarray(robot_xy, float)[:2]
        s = self.router.snap(q, allow_inferred)
        out = bool(self.limit) and not inside(q, self.limit)
        near = s["dist_m"] <= self.silent_m
        blocked = near and hasattr(self.router, "direct") and not self.router.direct(q, s["xy"])
        return {"dist_m": round(s["dist_m"], 1), "ok": near and not out and not blocked, "max_m": self.silent_m,
                "outside": out, "blocked": blocked}

    def prepare(self, req, robot_xy):
        """A plan / go request from the page -> {ok, request (waypoints replaced by the snapped ones), points, robot,
        notes [Spanish], code, point, message, line_off (pieces of a drawn line away from the usable ground), offer (the
        permission for ground not driven would bring a point much closer)}. A drawn line ("line", [[lat, lon], ...]) goes
        to the route manager as GeoJSON. Requests by edge ids / route GeoJSON (saved routes) keep their form: only the robot
        is checked."""
        ai = bool(req.get("allow_inferred"))
        out = {"ok": True, "request": dict(req), "points": [], "notes": [], "code": None, "point": None,
               "message": "", "line_off": [], "offer": False}
        if req.get("line"):
            self._line(req["line"], ai, out)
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
                if sp["level"] == "outside" and out["code"] is None:
                    out.update(ok=False, code="point_outside", point=i, message=(
                        "%s: está fuera del límite de la universidad (línea roja). La autonomía no sale de él; con el mando "
                        "sí puedes." % sp["label"]))
                elif sp["level"] == "far" and out["code"] is None:
                    out.update(ok=False, code="point_far", point=i, message=(
                        "%s: %s %.0f m de %s (máx. %.0f m): demasiado lejos. Ponla más cerca de la zona verde%s." % (
                            sp["label"], verb, sp["dist_m"], path_word(ai), self.max_m,
                            "" if ai else " o activa «permitir caminos no recorridos»")))
                elif sp["level"] == "adjusted":
                    out["notes"].append({"point": i, "level": "warn", "text": "%s: %s %.0f m de %s; se ajusta al "
                                         "punto más cercano" % (sp["label"], verb, sp["dist_m"], path_word(ai))})
                if not ai and sp["level"] in ("adjusted", "far") or (not ai and sp["dist_m"] > OFFER_M):
                    q = self.snap(sp["click"][0], sp["click"][1], True)
                    if q["level"] != "outside" and q["dist_m"] < 0.5 * sp["dist_m"]:
                        out["offer"] = True
                        out["notes"].append({"point": i, "level": "info", "text": "%s: con caminos no recorridos quedaría "
                                             "%s" % (sp["label"], "donde la has puesto" if q["dist_m"] < 1.0 else
                                                     "a %.0f m de donde la has puesto" % q["dist_m"])})
            out["request"]["waypoints"] = [[sp["lat"], sp["lon"]] for sp in pts]
        out["request"].pop("labels", None)
        out["request"].pop("kinds", None)
        rb = self.robot(robot_xy, ai)
        out["robot"] = rb
        if out["ok"]:
            if rb is None:
                out.update(ok=False, code="no_pose", message="Posición del robot desconocida (sin localización en el "
                           "mapa): no se puede planificar desde el robot. Relocalízalo.")
            elif rb["outside"]:
                out.update(ok=False, code="robot_outside", message="El robot está fuera del límite de la universidad (línea "
                           "roja): vuelve a entrar con el mando (L1 + stick).")
            elif rb["blocked"]:
                out.update(ok=False, code="robot_blocked", message=(
                    "El robot está a %.1f m de %s, pero en medio hay suelo por donde el mapa no deja pasar: acércalo con el "
                    "mando (L1 + stick) o relocalízalo si su posición en el mapa está mal." % (
                        rb["dist_m"], path_word(ai))))
            elif not rb["ok"]:
                out.update(ok=False, code="robot_far", message=(
                    "El robot está a %.0f m de %s (máx. %.0f m): acércalo con el mando (L1 + stick) o relocalízalo "
                    "si su posición en el mapa está mal." % (rb["dist_m"], path_word(ai), rb["max_m"])))
        return out


    def _line(self, line, ai, out):
        """A drawn line as the request for the route manager (GeoJSON, property drawn: it keeps the order of the drawing),
        with the pieces that do not lie on usable ground."""
        xy = np.array([self.xy(p[0], p[1]) for p in line])
        req = out["request"]
        req.pop("line")
        if len(xy) < 2 or float(np.hypot(*np.diff(xy, axis=0).T).sum()) < 1.0:
            return out.update(ok=False, code="line_short", message="La línea es muy corta: sigue dibujando.")
        if self.limit and not all(inside(q, self.limit) for q in xy):
            return out.update(ok=False, code="point_outside", message="La línea sale del límite de la universidad (línea "
                              "roja). La autonomía no sale de él; con el mando sí puedes.")
        req["route_geojson"] = {"type": "Feature", "properties": {"drawn": True}, "geometry": {
            "type": "LineString", "coordinates": [[float(p[1]), float(p[0])] for p in line]}}
        if not hasattr(self.router, "off_ground"):
            return None
        off = self.router.off_ground(xy, ai)
        out["line_off"] = [[list(self.latlon(q)) for q in P] for P in off]
        m = sum(float(np.hypot(*np.diff(P, axis=0).T).sum()) for P in off)
        if m >= 1.0:
            out["notes"].append({"level": "warn", "text": "%.0f m de tu línea no van por %s (en rojo): la ruta los rodea" % (
                m, path_word(ai))})
            if not ai:
                out["offer"] = sum(float(np.hypot(*np.diff(P, axis=0).T).sum()) for P in self.router.off_ground(
                    xy, True)) < 0.5 * m
        return None


def planner_failure(res, labels_n=0, labels=None):
    """Spanish message for a planner refusal that passed the checks above (the raw message stays in the logs).
    res: the back end's plan / go result; its optional "error" is a structured routing.RouteError (kind, point
    (index in [robot, waypoints...]), dist_m)."""
    e = res.get("error") or {}
    if e.get("kind") == "snap" and e.get("point") is not None:
        k = int(e["point"])
        who = "El robot" if k == 0 else label_for(k - 1, labels_n, labels)
        return "%s está a %.0f m de la zona conocida (máx. %.0f m)" % (who, e.get("dist_m") or 0.0,
                                                                                   e.get("max_m") or 15.0)
    if e.get("kind") == "disconnected" and e.get("point") is not None:
        k = int(e["point"])
        if k == 0:
            return "No se conoce ningún camino desde donde está el robot hasta el destino"
        return "No se conoce ningún camino desde el robot hasta %s" % label_for(k - 1, labels_n, labels)
    if e.get("kind") == "outside" and e.get("point"):
        return "%s: está fuera del límite de la universidad" % label_for(int(e["point"]) - 1, labels_n, labels)
    code = res.get("code")
    if code == "needs_inferred":
        return "La ruta necesita caminos no recorridos: activa «permitir caminos no recorridos» (Opciones de ruta)"
    if code == "nav_off":
        return res.get("message") or "La navegación no está arrancada"
    return "El planificador no encontró ruta (detalle en Depuración)"


def eta_s(length_m, speed):
    """Rough time to drive length_m at the speed limit (people, curves and waits make it longer)."""
    v = max(float(speed or 0.5) * 0.85, 0.05)
    return int(math.ceil(float(length_m or 0.0) / v))
