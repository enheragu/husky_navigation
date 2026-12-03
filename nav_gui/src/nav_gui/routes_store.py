"""Named routes of the GUI (ROS-free; Python 3.8+): one JSON file per route in a folder.

A route is stored as what survives a new map version: the clicked waypoints (lat/lon), the planned line (GeoJSON,
lat/lon) and the path-graph edge sequence with the map version it belongs to. Loading it builds the route manager
request (route_request): the stored waypoints, re-planned from the robot on the current version (the edge sequence is
kept for reference; the line only for files without waypoints).
"""
import json
import os
import re
import time
import unicodedata

FORMAT = "nav_gui_route/1"


def slug(name):
    s = unicodedata.normalize("NFKD", str(name)).encode("ascii", "ignore").decode()
    s = re.sub(r"[^A-Za-z0-9._-]+", "_", s).strip("._-")
    return s[:60]


class RouteStore(object):
    def __init__(self, folder):
        self.folder = folder

    def _path(self, name):
        s = slug(name)
        if not s:
            raise ValueError("nombre de ruta vacío o no válido")
        return os.path.join(self.folder, s + ".json")

    def list(self):
        out = []
        if not os.path.isdir(self.folder):
            return out
        for fn in sorted(os.listdir(self.folder)):
            if not fn.endswith(".json"):
                continue
            try:
                with open(os.path.join(self.folder, fn)) as f:
                    r = json.load(f)
            except (OSError, ValueError):
                continue
            out.append({"name": r.get("name", fn[:-5]), "created": r.get("created"), "map_version": r.get("map_version"),
                        "waypoints": len(r.get("waypoints", [])), "length_m": r.get("length_m")})
        return out

    def save(self, name, waypoints, route_geojson=None, edge_ids=None, map_version=None, length_m=None, options=None):
        """A route = its stops (re-planned from the robot when loaded) + the planned line (old files without stops).
        edge_ids is accepted and ignored: edge ids cannot hold partial edges (a stop inside edge 49 gives «49, 49»,
        read as a full reverse traversal; nav agent, 2026-12-03)."""
        if not waypoints:
            raise ValueError("ruta sin puntos")
        wp = [[round(float(a), 7), round(float(b), 7)] for a, b in waypoints]
        line = None
        if route_geojson:
            gj = json.loads(route_geojson) if isinstance(route_geojson, str) else route_geojson
            feats = gj.get("features", [gj]) if gj.get("type") == "FeatureCollection" else [gj]
            for f in feats:
                g = f.get("geometry") or {}
                if g.get("type") == "LineString":
                    line = [[round(float(c[0]), 7), round(float(c[1]), 7)] for c in g["coordinates"]]
                    break
        doc = {"format": FORMAT, "name": str(name)[:80], "created": time.strftime("%Y-%m-%d %H:%M:%S"),
               "map_version": map_version, "waypoints": wp, "line_lonlat": line,
               "length_m": None if length_m is None else
               round(float(length_m), 1), "options": dict(options or {})}
        os.makedirs(self.folder, exist_ok=True)
        path = self._path(name)
        tmp = path + ".tmp"
        with open(tmp, "w") as f:
            json.dump(doc, f, indent=1, ensure_ascii=False)
        os.replace(tmp, path)
        return doc

    def load(self, name):
        with open(self._path(name)) as f:
            return json.load(f)

    def delete(self, name):
        p = self._path(name)
        if not os.path.exists(p):
            return False
        os.remove(p)
        return True


def route_request(doc, current_version):
    """Route manager request fields (FollowRoute / PlanRoute) for a stored route, and how it is re-planned.

    The stored (snapped) waypoints are re-planned from where the robot is, on any map version: what «Ir a» does, so the
    same route on the same version. The stored edge sequence is kept in the file but not replayed: a whole-edge replay
    loses the partial first / last edges and the turn-backs at the stops (2026-12-03 UX review, §5 item 3). The line is
    only used by files without waypoints."""
    opts = doc.get("options") or {}
    req = {"allow_inferred": bool(opts.get("allow_inferred", False)), "start_from_robot": True}
    if doc.get("waypoints"):
        req["waypoints"] = [list(p) for p in doc["waypoints"]]
        how = "paradas guardadas, planificadas de nuevo desde el robot%s" % (
            "" if doc.get("map_version") == current_version else " en el mapa %s (guardada con el %s)" % (
                current_version, doc.get("map_version") or "?"))
    elif doc.get("line_lonlat") and len(doc["line_lonlat"]) >= 2:
        req["route_geojson"] = json.dumps({"type": "Feature", "properties": {"name": doc.get("name")},
                                           "geometry": {"type": "LineString", "coordinates": doc["line_lonlat"]}})
        how = "línea guardada con el mapa %s, re-ajustada al mapa %s" % (doc.get("map_version"), current_version)
    else:
        raise ValueError("ruta sin paradas ni línea")
    return req, how
