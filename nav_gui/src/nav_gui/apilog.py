"""Debug log of the GUI's commands (ROS-free; Python 3.8+): one JSON line per /api command (not the state polls, the
page or the map tiles) and per error reported by a browser: time, client address, endpoint, request body, response
(success, message, code and a few key fields; never the route geometry), duration. Size-capped and rotated
(<file>, <file>.1 ... .<backups>); the last lines also stay in memory for «Copiar diagnóstico».

  <log_dir>/nav_gui_api.jsonl      (robot default /media/administrator/data/nav_gui_logs; simulation: its out dir)
"""
import collections
import json
import os
import threading
import time

KEEP = ("success", "message", "code", "point", "detail", "length_m", "driven_length_m", "inferred_length_m",
        "map_version", "how", "id", "name")


def _short(v, n=300):
    s = v if isinstance(v, str) else json.dumps(v, ensure_ascii=False, default=str)
    return s if len(s) <= n else s[:n] + "…(%d)" % len(s)


def summarize_body(b):
    """Request body without bulky fields (a route GeoJSON becomes its size)."""
    if not isinstance(b, dict):
        return _short(b)
    out = {}
    for k, v in b.items():
        if k == "route_geojson" and v:
            out[k] = "<%d chars>" % len(v if isinstance(v, str) else json.dumps(v))
        elif isinstance(v, (list, dict)):
            s = json.dumps(v, ensure_ascii=False)
            out[k] = v if len(s) <= 400 else _short(s, 400)
        else:
            out[k] = v
    return out


def summarize_response(r):
    if not isinstance(r, dict):
        return _short(r)
    out = {k: r[k] for k in KEEP if k in r}
    if r.get("edge_ids") is not None:
        out["edges"] = len(r["edge_ids"])
    if r.get("points"):
        out["points"] = [{k: p.get(k) for k in ("label", "dist_m", "level", "lat", "lon")} for p in r["points"]]
    if r.get("robot") is not None:
        out["robot"] = r["robot"]
    if r.get("notes"):
        out["notes"] = [n.get("text") for n in r["notes"]]
    return out


class ApiLog(object):
    def __init__(self, path, max_bytes=2000000, backups=3, keep=200):
        self.path, self.max_bytes, self.backups = path, int(max_bytes), int(backups)
        self.recent = collections.deque(maxlen=keep)
        self.lock = threading.Lock()
        self.error = None
        if path:
            try:
                os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
            except OSError as e:
                self.error = str(e)

    def _rotate(self):
        for k in range(self.backups - 1, 0, -1):
            a, b = "%s.%d" % (self.path, k), "%s.%d" % (self.path, k + 1)
            if os.path.exists(a):
                os.replace(a, b)
        os.replace(self.path, self.path + ".1")

    def add(self, rec):
        rec = dict(rec)
        rec.setdefault("ts", round(time.time(), 3))
        rec.setdefault("t", time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(rec["ts"])))
        line = json.dumps(rec, ensure_ascii=False, default=str)
        with self.lock:
            self.recent.append(line)
            if not self.path:
                return
            try:
                if os.path.exists(self.path) and os.path.getsize(self.path) + len(line) > self.max_bytes:
                    self._rotate()
                with open(self.path, "a") as f:
                    f.write(line + "\n")
                self.error = None
            except OSError as e:                       # a full / read-only disk never breaks a command
                self.error = str(e)

    def last(self, n=50):
        with self.lock:
            return list(self.recent)[-n:]
