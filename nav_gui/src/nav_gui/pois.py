"""Points of interest of the GUI (ROS-free; Python 3.8+), stored WITH the map so that everyone sees them and they
survive map updates: <map_root>/annotations/pois.json (umh_map_builder.annotations: every point keeps lat/lon, the map
version and x / y it was marked on and keyframe anchors; on another version it is re-projected through those
keyframes, else through lat/lon, and the page says so).

Kinds: entrada (a building entrance: «Ir a edificio» goes there), puerta (a door zone, e.g. an automatic glass door:
lat / lon = the doorway centre; optional ends [[lat, lon], [lat, lon]] = its two sides as drawn, width_m = their
distance, heading_deg = direction of the doorway line in ENU degrees (E = 0, N = 90; crossing = +-90 deg); door =
"auto" (sliding / automatic) | "manual"; glass = true for a glazed door (the LiDAR sees glass badly: perception
matters; the route manager stops before a door on the route, waits for it to open and crosses slowly); a door narrower
than the robot + DOOR_MARGIN_M is flagged), estrecho (a narrow-passage zone: radius_m around the point, default 5 m;
routes through it run in the route manager's narrow-passage mode), punto, obstaculo (something in the way seen by the
operator, e.g. a bench or works: drawn for everyone, not used by the planner), home (the lab parking spot where outings
start and end), handover (where the operator takes over with the joystick on the way home).

A missing file is created with the ARVC lab (measured on map v0002: both 2026-11-30 sessions start and end within
3-11 cm of the parking spot): «Laboratorio ARVC» (home) and «Laboratorio ARVC — relevo» (handover: ~55 m before it,
where the narrow passage opens). They are ordinary points afterwards (editable; deleting leaves a tombstone, so they
do not come back).
"""
import math
import os
import random
import socket
import threading
import time

import numpy as np

from umh_map_builder import annotations as A

KINDS = ("entrada", "puerta", "punto", "home", "handover", "estrecho", "obstaculo")
ZONE_RADIUS_M = 5.0               # default radius of a narrow-passage zone (route manager path_shape zone_radius_m)
SEEDS = [
    {"id": "lab_arvc", "name": "Laboratorio ARVC", "kind": "home", "lat": 38.2761516, "lon": -0.6891473,
     "map_version": "v0002", "x": 90.35, "y": -65.30, "yaw_deg": 13.0,
     "note": "Aparcamiento del laboratorio: aquí empiezan y acaban las salidas. Pasillo estrecho (0,4-0,6 m de holgura "
             "a cada lado): se aparca con el mando."},
    {"id": "lab_arvc_relevo", "name": "Laboratorio ARVC — relevo", "kind": "handover", "lat": 38.2757102,
     "lon": -0.6889803, "map_version": "v0002", "x": 105.0, "y": -114.3, "home": "lab_arvc",
     "note": "Los últimos ~55 m (pasillo estrecho) y el aparcamiento se hacen con el mando (L1 + stick)."},
]
EDITABLE = ("name", "kind", "note", "home", "building", "heading_deg", "width_m", "yaw_deg", "door", "glass", "radius_m")
DOORS = ("auto", "manual")
ROBOT_WIDTH_M = 0.67              # route_core ROUTE_MGR_DEFAULTS robot_width_m
DOOR_MARGIN_M = 0.2               # a door narrower than the robot + this is suspicious («¿has marcado bien los lados?»)


def door_warning(width_m, robot_width_m=ROBOT_WIDTH_M, margin_m=DOOR_MARGIN_M):
    """Spanish warning for a door too narrow for the robot (or None)."""
    if width_m is None:
        return None
    lim = robot_width_m + margin_m
    if float(width_m) < lim:
        return ("Puerta de %.2f m: más estrecha que el robot (%.2f m) + %.1f m. ¿Has marcado bien los lados? «Rehacer "
                "lados» y toca de nuevo un lado y el otro del hueco." % (float(width_m), robot_width_m, margin_m))
    return None


def _deg_norm(a):
    return (float(a) + 180.0) % 360.0 - 180.0


class PoiStore(object):
    def __init__(self, path, map_root, version, enu, host=None, seeds=SEEDS):
        """path: the annotations file (<map_root>/annotations/pois.json); version / enu: the map version the GUI
        shows."""
        self.path, self.map_root, self.version, self.enu = path, map_root, version, enu
        self.host = host or socket.gethostname()
        self.seeds = seeds
        self.robot_width_m = ROBOT_WIDTH_M
        self.lock = threading.RLock()
        self._kf = {}

    def keyframes(self, version):
        if version not in self._kf:
            self._kf[version] = A.keyframes(os.path.join(self.map_root, version))
        return self._kf[version]

    def _xy(self, lat, lon):
        e = np.atleast_2d(self.enu.to_enu(np.array([float(lat)]), np.array([float(lon)]), np.array([self.enu.h0])))
        return float(e[0, 0]), float(e[0, 1])

    def _ll(self, x, y):
        lat, lon, _ = self.enu.to_geodetic(np.array([[float(x), float(y), 0.0]]))
        return round(float(lat[0]), 7), round(float(lon[0]), 7)

    def _load(self):
        if not os.path.exists(self.path) and self.seeds:
            doc = A.empty()
            t = A.now_iso()
            for s in self.seeds:
                by = self.host + " (inicial)"
                p = dict(s, created=t, edited=t, created_by=by, edited_by=by, builtin=True)
                kv = self.keyframes(p["map_version"]) or {}
                p["anchors"] = A.anchor((p["x"], p["y"]), kv) if kv else []
                doc["pois"].append(p)
            A.save(self.path, doc)
        return A.load(self.path)

    def place(self, p):
        """The point as shown on the GUI's map version: lat / lon and x / y there (re-projected when marked on another
        version: placed = 'keyframes' | 'latlon', shift_m from its stored lat / lon), door ends rotated with it."""
        q = dict(p)
        q.pop("anchors", None)
        if p.get("kind") == "puerta":
            w = door_warning(p.get("width_m"), self.robot_width_m)
            if w:
                q["warn"] = w
        if p.get("map_version") == self.version and p.get("x") is not None:
            q["placed"] = "same"
            return q
        r = A.reproject(p, self.keyframes(self.version), self.enu)
        if r["x"] is None:
            q["placed"] = "latlon"
            if p.get("lat") is not None and p.get("lon") is not None:
                q["x"], q["y"] = (round(float(v), 3) for v in self._xy(p["lat"], p["lon"]))
            return q
        q["x"], q["y"] = round(float(r["x"]), 3), round(float(r["y"]), 3)     # (before 2026-12-03: the old version's)
        q["lat"], q["lon"] = self._ll(r["x"], r["y"])
        q["placed"] = r["how"]
        sx, sy = self._xy(p["lat"], p["lon"])
        q["shift_m"] = round(math.hypot(r["x"] - sx, r["y"] - sy), 2)
        for k in ("heading_deg", "yaw_deg"):
            if p.get(k) is not None:
                q[k] = round(_deg_norm(float(p[k]) + r["dyaw_deg"]), 2)
        if p.get("width_m") and q.get("heading_deg") is not None:
            h, w = math.radians(q["heading_deg"]), float(p["width_m"]) / 2.0
            q["ends"] = [list(self._ll(r["x"] - w * math.cos(h), r["y"] - w * math.sin(h))),
                         list(self._ll(r["x"] + w * math.cos(h), r["y"] + w * math.sin(h)))]
        return q

    def list(self):
        with self.lock:
            try:
                doc = self._load()
            except (OSError, ValueError):
                return []
        return [self.place(p) for p in doc["pois"] if not p.get("deleted")]

    def save(self, body, client=""):
        """body: name, kind, lat, lon (on the GUI's map version) [, id (edit), building {osm_id, name}, note,
        heading_deg, width_m, ends, yaw_deg]. Returns the stored point (as placed)."""
        name = str(body.get("name") or "").strip()[:80]
        if not name:
            raise ValueError("el punto necesita un nombre")
        kind = body.get("kind") or "punto"
        if kind not in KINDS:
            raise ValueError("tipo de punto desconocido: %s" % kind)
        lat, lon = float(body["lat"]), float(body["lon"])
        if not (-90 <= lat <= 90 and -180 <= lon <= 180):
            raise ValueError("coordenadas no válidas")
        ends = body.get("ends")
        if ends and len(ends) != 2:
            raise ValueError("una puerta se marca con sus dos lados")
        with self.lock:
            doc = self._load()
            by = {p["id"]: p for p in doc["pois"]}
            pid = body.get("id")
            old = by.get(pid) if pid else None
            if old is None:
                pid = "p_%s_%04x" % (time.strftime("%Y%m%d%H%M%S"), random.getrandbits(16))
                old = {"id": pid, "created": A.now_iso(), "created_by": "%s (%s)" % (self.host, client)}
            p = {k: v for k, v in old.items() if k not in EDITABLE and k not in ("deleted", "ends")}
            x, y = self._xy(lat, lon)
            p.update(name=name, kind=kind, lat=round(lat, 7), lon=round(lon, 7), map_version=self.version,
                     x=round(x, 3), y=round(y, 3), anchors=A.anchor((x, y), self.keyframes(self.version)),
                     edited=A.now_iso(), edited_by="%s (%s)" % (self.host, client))
            for k in ("note", "home"):
                if body.get(k) not in (None, ""):
                    p[k] = str(body[k])[:300]
            for k in ("heading_deg", "width_m", "yaw_deg"):
                if body.get(k) not in (None, ""):
                    p[k] = round(float(body[k]), 2)
            if kind == "estrecho":
                r = float(body.get("radius_m") or ZONE_RADIUS_M)
                if not 0.5 <= r <= 50.0:
                    raise ValueError("radio de la zona fuera de rango (0,5-50 m)")
                p["radius_m"] = round(r, 1)
            if kind == "puerta":
                door = body.get("door") or None
                if door is not None and door not in DOORS:
                    raise ValueError("tipo de puerta desconocido: %s" % door)
                if door:
                    p["door"] = door
                if body.get("glass"):
                    p["glass"] = True
            if ends:
                p["ends"] = [[round(float(a), 7), round(float(b), 7)] for a, b in ends]
            b = body.get("building")
            if isinstance(b, dict) and b.get("osm_id") is not None:
                p["building"] = {"osm_id": int(b["osm_id"]), "name": str(b.get("name") or "")[:80]}
            by[pid] = p
            doc["pois"] = [by[k] for k in [q["id"] for q in doc["pois"]] + ([pid] if pid not in
                                                                            [q["id"] for q in doc["pois"]] else [])]
            A.save(self.path, doc)
        return self.place(p)

    def delete(self, pid, client=""):
        """A tombstone (so that a merge with another copy does not bring the point back)."""
        with self.lock:
            doc = self._load()
            for p in doc["pois"]:
                if p.get("id") == pid and not p.get("deleted"):
                    p.update(deleted=True, edited=A.now_iso(), edited_by="%s (%s)" % (self.host, client))
                    A.save(self.path, doc)
                    return True
        return False
