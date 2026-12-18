"""Robot black box: the ROS-free parts (Python 3.8+; no numpy): RAM rings of raw messages, incident triggers, disk caps,
the GUI log excerpt and the incident summary. The rospy wrapper is nodes/blackbox_node.

- Ring: raw serialized messages (bytes) with their receive time, trimmed by age and by total bytes. The heavy ring
  (Ouster packets) keeps the last ~100 s in RAM (~16 MB/s), dumped only on an incident; the light ring keeps the
  black-box topics of the last few minutes (the same topics also go to disk continuously, rosbag record --split).
- Triggers: incident kinds from the stack's own topics: the autonomy STOP latched, a joystick takeover (mission
  OVERRIDE), mission FAILED, BLOCKED longer than blocked_s, localization LOST, FAST-LIO divergence (lidar_localization
  events odometry_failure / restart_request), the joystick incident button held, the service / GUI button. Each kind is
  debounced (min_interval_s); triggers while an incident is still collecting its post window join that incident.
- Disk: incident folders and light bags capped in size (oldest deleted first), a minimum free space below which no
  heavy dump is written.
"""
import collections
import json
import os
import shutil
import time

TRIGGER_DEFAULTS = {
    "stop": True,                 # gate STOP latched (rising edge)
    "takeover": True,             # route manager OVERRIDE (joystick takeover during a route)
    "failed": True,               # route manager FAILED
    "blocked_s": 30.0,            # BLOCKED longer than this (0: off); once per BLOCKED episode
    "loc_lost": True,             # localization status -> LOST (from OK / DEGRADED)
    "fastlio": True,              # lidar_localization events odometry_failure / restart_request
    "button": -1,                 # /joy_teleop/joy button index held button_hold_s -> incident (-1: off)
    "button_hold_s": 1.0,
    "min_interval_s": 30.0,       # same kind again within this: ignored (still counted in the status)
    "max_per_hour": 12,           # incidents with a heavy dump per hour; beyond: light-only incidents
}
FASTLIO_EVENTS = ("odometry_failure", "restart_request")


class Ring(object):
    """Raw messages (t, topic, data bytes) newest last, trimmed to max_age_s behind the newest and to max_bytes."""

    def __init__(self, max_age_s, max_bytes):
        self.max_age_s, self.max_bytes = float(max_age_s), int(max_bytes)
        self.q = collections.deque()
        self.bytes = 0
        self.dropped = 0              # trimmed for size before reaching max_age_s

    def append(self, t, topic, data):
        self.q.append((t, topic, data))
        self.bytes += len(data)
        self.trim(t)

    def trim(self, now):
        q = self.q
        while q and (now - q[0][0] > self.max_age_s or self.bytes > self.max_bytes):
            if now - q[0][0] <= self.max_age_s:
                self.dropped += 1
            self.bytes -= len(q[0][2])
            q.popleft()

    def window(self, t0, t1=None):
        """Messages with t0 <= t (<= t1); a list copy (safe to write from another thread)."""
        return [m for m in list(self.q) if m[0] >= t0 and (t1 is None or m[0] <= t1)]

    def span(self):
        return (self.q[-1][0] - self.q[0][0]) if len(self.q) > 1 else 0.0

    def stats(self):
        return {"messages": len(self.q), "mb": round(self.bytes / 1e6, 1), "span_s": round(self.span(), 1),
                "dropped_for_size": self.dropped}


class Triggers(object):
    """Incident triggers from the stack's topics (already decoded). Each on_* returns a list of (kind, detail)."""

    def __init__(self, params=None):
        self.p = dict(TRIGGER_DEFAULTS)
        self.p.update(params or {})
        self.last = {}                # kind -> time of the last accepted trigger
        self.ignored = collections.Counter()
        self.route_state = None
        self.blocked_since = None
        self.blocked_fired = False
        self.loc = None
        self.stop = False
        self.button_t0 = None
        self.button_fired = False

    def _fire(self, t, kind, detail):
        if t - self.last.get(kind, -1e18) < float(self.p["min_interval_s"]):
            self.ignored[kind] += 1
            return []
        self.last[kind] = t
        return [(kind, detail)]

    def on_route_status(self, t, st):
        """st: the route manager's ~status JSON (dict)."""
        out = []
        s = st.get("state")
        prev, self.route_state = self.route_state, s
        if s == "OVERRIDE" and prev != "OVERRIDE" and self.p["takeover"]:
            out += self._fire(t, "takeover", "joystick takeover during a route (%s)" % (prev or "?"))
        if s == "FAILED" and prev != "FAILED" and self.p["failed"]:
            out += self._fire(t, "failed", "route FAILED (%s): %s" % (st.get("code"), st.get("message")))
        if s == "BLOCKED":
            if self.blocked_since is None:
                self.blocked_since, self.blocked_fired = t, False
            bs = float(self.p["blocked_s"])
            if bs > 0 and not self.blocked_fired and t - self.blocked_since >= bs:
                self.blocked_fired = True
                out += self._fire(t, "blocked", "BLOCKED for %.0f s: %s%s" % (
                    t - self.blocked_since, st.get("message"),
                    " (no alternative: %s)" % st["no_alternative"] if st.get("no_alternative") else ""))
        else:
            self.blocked_since = None
        return out

    def on_stop_latched(self, t, latched):
        prev, self.stop = self.stop, bool(latched)
        if self.stop and not prev and self.p["stop"]:
            return self._fire(t, "stop", "autonomy STOP latched")
        return []

    def on_loc_status(self, t, status):
        prev, self.loc = self.loc, str(status).strip().upper()
        if self.loc == "LOST" and prev in ("OK", "DEGRADED") and self.p["loc_lost"]:
            return self._fire(t, "loc_lost", "localization %s -> LOST" % prev)
        return []

    def on_loc_event(self, t, ev):
        """ev: a lidar_localization ~events JSON (dict with kind, text)."""
        if ev.get("kind") in FASTLIO_EVENTS and self.p["fastlio"]:
            return self._fire(t, "fastlio", "FAST-LIO %s: %s" % (ev.get("kind"), ev.get("text")))
        return []

    def on_joy(self, t, buttons):
        b = int(self.p["button"])
        if b < 0:
            return []
        pressed = b < len(buttons) and bool(buttons[b])
        if not pressed:
            self.button_t0, self.button_fired = None, False
            return []
        if self.button_t0 is None:
            self.button_t0 = t
        if not self.button_fired and t - self.button_t0 >= float(self.p["button_hold_s"]):
            self.button_fired = True
            return self._fire(t, "button", "joystick incident button %d held" % b)
        return []

    def manual(self, t, note=""):
        """The service / GUI button: never debounced away (the operator asked for it)."""
        self.last["manual"] = t
        return [("manual", note or "requested by the operator")]


class HourCap(object):
    """At most n heavy dumps per rolling hour."""

    def __init__(self, n):
        self.n, self.ts = int(n), collections.deque()

    def take(self, t):
        while self.ts and t - self.ts[0] > 3600.0:
            self.ts.popleft()
        if len(self.ts) >= self.n:
            return False
        self.ts.append(t)
        return True


# ------------------------------------------------------------------------------------------------ disk
def du(path):
    """Bytes under path (file or folder)."""
    if os.path.isfile(path):
        return os.path.getsize(path)
    n = 0
    for d, _, fs in os.walk(path):
        for f in fs:
            try:
                n += os.path.getsize(os.path.join(d, f))
            except OSError:
                pass
    return n


def cap_dir(folder, max_bytes, keep=(), suffixes=None):
    """Delete the oldest entries (files or sub-folders, by modification time) of folder until it holds <= max_bytes.
    keep: names never deleted (the incident being written, the active bag). suffixes: only entries ending so (e.g.
    ('.bag',): a rosbag '.bag.active' is never touched). Returns the deleted names."""
    if not os.path.isdir(folder):
        return []
    ent = []
    for n in os.listdir(folder):
        p = os.path.join(folder, n)
        if n in keep or (suffixes and not n.endswith(tuple(suffixes))):
            continue
        try:
            ent.append((os.path.getmtime(p), n, du(p)))
        except OSError:
            continue
    total = du(folder)
    out = []
    for _, n, size in sorted(ent):
        if total <= max_bytes:
            break
        p = os.path.join(folder, n)
        try:
            shutil.rmtree(p) if os.path.isdir(p) else os.remove(p)
        except OSError:
            continue
        total -= size
        out.append(n)
    return out


def free_gb(path):
    st = os.statvfs(path)
    return st.f_bavail * st.f_frsize / 1e9


# ------------------------------------------------------------------------------------------------ GUI log
def gui_log_excerpt(path, t0, t1, max_lines=400):
    """Lines of the navigation GUI's API log (nav_gui_api.jsonl and its rotations) with ts in [t0, t1] (wall time)."""
    out = []
    for p in [path + ".1", path]:
        if not os.path.exists(p):
            continue
        try:
            with open(p) as f:
                for line in f:
                    try:
                        ts = float(json.loads(line).get("ts", 0.0))
                    except (ValueError, AttributeError):
                        continue
                    if t0 <= ts <= t1:
                        out.append(line.rstrip("\n"))
        except OSError:
            continue
    return out[-max_lines:]


# ------------------------------------------------------------------------------------------------ summary
def stamp_name(t, kind):
    return "%s_%s" % (time.strftime("%Y%m%d_%H%M%S", time.localtime(t)), kind)


def build_summary(t, triggers, decoded, extra=None):
    """Incident summary. decoded: {topic: [(t, value)]} of the light window already decoded by the node:
    route status / gate state / localization events as dicts, localization status as a string, Twist as (vx, wz),
    Bool as bool, /status as a dict, the route manager events as dicts. Returns (dict, markdown)."""
    def last(topic, before=t):
        xs = [v for tt, v in decoded.get(topic, []) if tt <= before]
        return xs[-1] if xs else None

    def series(topic, dt=10.0):
        return [(round(tt - t, 2), v) for tt, v in decoded.get(topic, []) if t - dt <= tt <= t + 2.0]

    st = last("/nav/route_manager/status") or {}
    gate = last("/nav/cmd_gate/state") or {}
    cmd = {}
    for name, topic in (("controller_raw", "/nav/cmd_vel_raw"), ("gate_out", "/cmd_vel"), ("gate_out_nav", "/nav/cmd_vel"),
                        ("gate_dryrun", "/nav/cmd_vel_dryrun"), ("gate_shadow", "/nav/cmd_vel_shadow"),
                        ("twist_mux_out", "/husky_velocity_controller/cmd_vel"), ("joystick", "/joy_teleop/cmd_vel")):
        s = series(topic)
        if s:
            v = [abs(q[1][0]) for q in s]
            cmd[name] = {"samples": len(s), "max_abs_vx": round(max(v), 3), "last": s[-1]}
    ev = [(round(tt - t, 1), v.get("event") if isinstance(v, dict) else v)
          for tt, v in decoded.get("/nav/route_manager/events", []) if tt <= t + 30.0]
    loc_ev = [(round(tt - t, 1), "%s: %s" % (v.get("kind"), v.get("text")))
              for tt, v in decoded.get("/localization/events", []) if tt <= t + 30.0 and isinstance(v, dict)]
    trans = []
    prev = None
    for tt, v in decoded.get("/nav/route_manager/status", []):
        if isinstance(v, dict) and v.get("state") != prev:
            trans.append((round(tt - t, 1), v.get("state"), v.get("message")))
            prev = v.get("state")
    husky = last("/status") or {}
    pose = last("/localization/pose")
    s = {"time": t, "time_local": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(t)),
         "triggers": [{"t": round(a - t, 1), "kind": k, "detail": d} for a, k, d in triggers],
         "mission": {k: st.get(k) for k in ("state", "message", "code", "progress_m", "remaining_m", "length_m",
                                            "speed_limit", "planner", "current_ground", "current_edge", "reroutes",
                                            "closed_zones", "excluded_edges", "blockage",
                                            "paused_by", "hold", "no_alternative", "stuck", "front_clearance_m",
                                            "unexpected_obstacle_m", "localization", "map_version", "stop_latched")},
         "gate": {k: gate.get(k) for k in ("reason", "limit", "hold", "armed", "out", "cmd_in", "stop", "deadman",
                                           "max_speed")},
         "localization": last("/localization/status"), "pose": pose, "commands_last_10s": cmd,
         "state_transitions": trans[-30:], "route_events": ev[-40:], "localization_events": loc_ev[-20:],
         "robot": {k: husky.get(k) for k in ("battery_voltage", "charge_estimate", "e_stop", "left_driver_temp",
                                             "right_driver_temp", "left_motor_temp", "right_motor_temp")} if husky else {}}
    s.update(extra or {})
    md = ["# Incident %s" % s["time_local"], ""]
    for q in s["triggers"]:
        md.append("- **%s** (%+.1f s): %s" % (q["kind"], q["t"], q["detail"]))
    m = s["mission"]
    md += ["", "## Mission", "", "state **%s** (%s), code %s; progress %s / %s m, on %s, speed limit %s, re-routes %s, "
           "closed %s; paused_by %s, hold %s, no_alternative %s; localization %s" % (
               m["state"], m["message"], m["code"], m["progress_m"], m["length_m"],
               m["current_ground"] or "edge %s" % m["current_edge"], m["speed_limit"], m["reroutes"],
               ["%s at %s, %s" % (z.get("kind"), z.get("x"), z.get("y")) for z in m["closed_zones"] or []] or m["excluded_edges"], m["paused_by"], m["hold"], m["no_alternative"], m["localization"]),
           "", "## Gate", "", "reason **%s**, limit %s, armed %s, out %s, STOP %s, dead-man %s" % (
               s["gate"]["reason"], s["gate"]["limit"], s["gate"]["armed"], s["gate"]["out"],
               (s["gate"]["stop"] or {}).get("latched"), s["gate"]["deadman"]),
           "", "## Commands (last 10 s: samples, max |vx|, last (t, (vx, wz)))", ""]
    for k, v in cmd.items():
        md.append("- %s: %d, %.2f m/s, %s" % (k, v["samples"], v["max_abs_vx"], v["last"]))
    md += ["", "## Mission states", ""] + ["- %+.1f s %s: %s" % q for q in s["state_transitions"]]
    md += ["", "## Route manager events", ""] + ["- %+.1f s %s" % q for q in s["route_events"]]
    if loc_ev:
        md += ["", "## Localization events", ""] + ["- %+.1f s %s" % q for q in loc_ev]
    if s["robot"]:
        md += ["", "## Robot", "", ", ".join("%s %s" % kv for kv in s["robot"].items())]
    if extra and extra.get("files"):
        md += ["", "## Files", ""] + ["- `%s`: %s" % kv for kv in extra["files"].items()]
    return s, "\n".join(md) + "\n"
