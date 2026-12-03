"""Reference routes of the navigation GUI (ROS-free; Python 3.8+): GeoJSON lines (lat/lon) to follow BY HAND with the
joystick, e.g. a suggested outing through paths the robot has not mapped yet. They are only drawn (dashed, with
direction arrows and numbered legs); they are never sent to the route planner.

Stored next to the map's marked points: <annotations dir>/reference_routes/<name>.geojson (shared by all map versions,
like pois.json; deploy/push_to_robot.sh copies new / newer files both ways). Uploaded from a browser or copied there.
Accepted: a FeatureCollection / Feature / geometry with at least one LineString or MultiLineString ([lon, lat], WGS84);
Point features are kept as labelled waypoints. Features with properties.kind "leg" are the numbered legs; when a file
has legs, its "route" / "link" lines (the same geometry, whole) are not drawn twice.
"""
import json
import math
import os
import re
import time

MAX_BYTES = 2000000


def safe_name(name):
    n = re.sub(r"[^\w\-. áéíóúñÁÉÍÓÚÑüÜ]", "_", str(name or "").strip())[:80].strip(" .")
    if not n:
        raise ValueError("la ruta guía necesita un nombre")
    return n


def _length_m(coords):
    t = 0.0
    for (lo1, la1), (lo2, la2) in zip(coords[:-1], coords[1:]):
        k = math.cos(math.radians((la1 + la2) / 2.0))
        t += math.hypot((lo2 - lo1) * 111320.0 * k, (la2 - la1) * 110540.0)
    return t


def normalize(obj):
    """Any GeoJSON -> FeatureCollection; checks coordinates. Raises ValueError (Spanish) when there is no line."""
    if isinstance(obj, (str, bytes)):
        obj = json.loads(obj)
    if not isinstance(obj, dict):
        raise ValueError("no es GeoJSON")
    if obj.get("type") == "FeatureCollection":
        feats = obj.get("features") or []
    elif obj.get("type") == "Feature":
        feats = [obj]
    elif obj.get("type") in ("LineString", "MultiLineString", "Point"):
        feats = [{"type": "Feature", "geometry": obj, "properties": {}}]
    else:
        raise ValueError("no es GeoJSON (FeatureCollection, Feature o geometría)")
    out, lines = [], 0
    for f in feats:
        g = (f or {}).get("geometry") or {}
        t = g.get("type")
        if t not in ("LineString", "MultiLineString", "Point"):
            continue
        parts = [g["coordinates"]] if t == "LineString" else g["coordinates"] if t == "MultiLineString" else \
            [[g["coordinates"]]]
        for part in parts:
            for c in part:
                if len(c) < 2 or not (-180 <= float(c[0]) <= 180 and -90 <= float(c[1]) <= 90):
                    raise ValueError("coordenadas fuera de rango (¿no es lat/lon WGS84 [lon, lat]?)")
        if t != "Point":
            lines += 1
        out.append({"type": "Feature", "geometry": g, "properties": dict((f or {}).get("properties") or {})})
    if not lines:
        raise ValueError("el GeoJSON no tiene ninguna línea (LineString)")
    doc = {"type": "FeatureCollection", "features": out}
    for k in ("name", "crs_note"):
        if obj.get(k):
            doc[k] = obj[k]
    return doc


def summary(doc):
    """{legs: number of drawn lines, length_m, points} as the page draws it (legs first, else every line)."""
    feats = doc.get("features") or []
    legs = [f for f in feats if f["geometry"]["type"] != "Point" and (f.get("properties") or {}).get("kind") == "leg"]
    if not legs:
        legs = [f for f in feats if f["geometry"]["type"] != "Point"]
    L = 0.0
    for f in legs:
        g = f["geometry"]
        for part in ([g["coordinates"]] if g["type"] == "LineString" else g["coordinates"]):
            L += _length_m(part)
    return {"legs": len(legs), "length_m": round(L, 1), "points": sum(1 for f in feats if f["geometry"]["type"] == "Point")}


class RefRoutes(object):
    def __init__(self, folder):
        self.dir = folder

    def path(self, name):
        return os.path.join(self.dir, safe_name(name) + ".geojson")

    def list(self):
        if not os.path.isdir(self.dir):
            return []
        out = []
        for fn in sorted(os.listdir(self.dir)):
            if not fn.endswith((".geojson", ".json")) or fn.startswith("."):
                continue
            p = os.path.join(self.dir, fn)
            try:
                doc = self.load_path(p)
            except (OSError, ValueError) as e:
                out.append({"name": os.path.splitext(fn)[0], "file": fn, "error": str(e)[:200]})
                continue
            out.append(dict(summary(doc), name=os.path.splitext(fn)[0], file=fn, title=doc.get("name") or "",
                            mtime=round(os.path.getmtime(p), 0)))
        return out

    @staticmethod
    def load_path(p):
        if os.path.getsize(p) > MAX_BYTES:
            raise ValueError("demasiado grande (> %d kB)" % (MAX_BYTES // 1000))
        with open(p) as f:
            return normalize(json.load(f))

    def load(self, name):
        for ext in (".geojson", ".json"):
            p = os.path.join(self.dir, safe_name(name) + ext)
            if os.path.exists(p):
                return self.load_path(p)
        raise ValueError("no existe la ruta guía «%s»" % name)

    def save(self, name, geojson):
        doc = normalize(geojson)
        raw = json.dumps(doc, ensure_ascii=False)
        if len(raw.encode()) > MAX_BYTES:
            raise ValueError("demasiado grande (> %d kB)" % (MAX_BYTES // 1000))
        os.makedirs(self.dir, exist_ok=True)
        p = self.path(name)
        tmp = p + ".tmp%d" % int(time.time() * 1000)
        with open(tmp, "w") as f:
            f.write(raw)
        os.replace(tmp, p)
        return dict(summary(doc), name=safe_name(name), file=os.path.basename(p))

    def delete(self, name):
        p = self.path(name)
        if not os.path.exists(p):
            return False
        os.replace(p, p + ".deleted")          # kept aside (a push does not bring it back: not *.geojson)
        return True
