"""Parking in a tight spot and leaving it (ROS-free; Python 3.8+): a turn in place and a straight line, driven by the
localization alone.

A parking spot (marked point kind «aparcamiento», or the lab's home point with a parking pose) is a pose: where the
robot's base_link stands parked and where it faces. Its approach point lies depth_m in front of it (reverse entry: the
robot backs in) or behind it (forward entry). Parking = the route ends at the approach point, the robot turns in place to
the parked heading, then drives the straight line to the spot. Leaving = the same line the other way, then the route.

The route controller (TEB) keeps 12-20 cm from every obstacle and cannot enter a gap 12 cm wider than the robot on each
side; this one follows the line from the localization (2-3 cm in the lab) at walking pace, and stops instead of trying
harder: off the line by more than max_lateral_m / max_yaw_deg, something inside the robot's way, the localization not
good enough for sigma_wait_s (it waits still meanwhile), the time over. Its commands go through the velocity gate like every other (dead-man, STOP, speed caps)."""
import math

import numpy as np

PARK_DEFAULTS = {
    "depth_m": 1.2,               # approach point: this far from the spot along its heading
    "reverse": True,              # back into the spot (the approach point in front of it)
    "speed": 0.10,                # m/s along the line
    "turn_rate": 0.30,            # rad/s in the turn in place
    "turn_tol_deg": 1.5,          # the turn ends within this of the heading
    "approach_tol_m": 0.04,       # the route left the robot farther from the approach point: it drives there first
    "k_lat": 2.5,                 # heading wanted per metre off the line (rad / m), capped at max_steer_deg
    "max_steer_deg": 4.0,
    "k_yaw": 2.0,                 # yaw rate per radian of heading error
    "max_yaw_rate": 0.25,
    "end_tol_m": 0.02,            # stop this close to the end of the line
    "max_lateral_m": 0.05,        # off the line into the spot by more: stop (12 cm are left on each side of the robot;
    "max_yaw_deg": 5.0,           # 5 deg turn its corners 4 cm)
    "check_from_m": 0.15,         # the limits apply once this far along the line (the first centimetres settle it)
    "max_sigma_xy_m": 0.12,       # localization sigma above this: it waits still, and stops after sigma_wait_s (in the lab
    "sigma_wait_s": 5.0,          # the localizer says 4-6 cm, up to 10 at times, for an error of 2-3 cm: replays 17-dic)
    "max_time_s": 60.0,
    "clear_shrink_m": 0.10,       # live obstacles whose cells lie inside the robot's way, shrunk by this, stop it
    "end_shrink_m": 0.20,         # and its far end by this: a 0.2 m cell's centre lies up to 0.14 m nearer than the wall
                                  # in it, and the lab's wall is 0.53 m behind the parked robot (0.04 m/s there)
    "parked_tol_m": 0.25,         # a robot this close to a spot, with this heading, is parked there (it leaves first)
    "parked_tol_deg": 10.0,
}


def merged(params=None):
    p = dict(PARK_DEFAULTS)
    p.update({k: v for k, v in (params or {}).items() if k in PARK_DEFAULTS})
    return p


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def spot(x, y, yaw, depth_m=None, reverse=None, name="", params=None):
    """A parking spot dict: pose of the parked robot (map frame, yaw rad) and its approach point."""
    p = merged(params)
    d = float(p["depth_m"] if depth_m is None else depth_m)
    rev = bool(p["reverse"] if reverse is None else reverse)
    sgn = 1.0 if rev else -1.0
    return {"x": float(x), "y": float(y), "yaw": float(yaw), "depth_m": d, "reverse": rev, "name": str(name or ""),
            "ax": float(x) + sgn * d * math.cos(yaw), "ay": float(y) + sgn * d * math.sin(yaw)}


SPOT_KINDS = ("aparcamiento", "home")     # marked points that are parking spots (home: the lab, where outings start)


def load_spots(path, vdir, enu=None, version=None, params=None):
    """Parking spots of the map annotations file (POI kind aparcamiento, or home, with a heading yaw_deg: map / ENU
    degrees, the way the parked robot faces), placed on the map version vdir like the doors (path_shape.load_features:
    keyframe anchors, else lat / lon; the heading turned with the re-projection). Optional depth_m and reverse
    (false: drive in forwards) per point. A list of spot dicts with their id."""
    import os
    from umh_map_builder import annotations as A
    if not path or not os.path.exists(path):
        return []
    doc = A.load(path)
    version = version or os.path.basename(os.path.normpath(vdir))
    kfs = None
    out = []
    for q in doc.get("pois", []):
        if q.get("deleted") or q.get("kind") not in SPOT_KINDS or q.get("yaw_deg") is None:
            continue
        if q.get("map_version") == version and q.get("x") is not None:
            x, y, dyaw = float(q["x"]), float(q["y"]), 0.0
        else:
            if kfs is None:
                kfs = A.keyframes(vdir)
            r = A.reproject(q, kfs, enu)
            if r["x"] is None:
                continue
            x, y, dyaw = r["x"], r["y"], r["dyaw_deg"]
        rev = q.get("reverse")
        s_ = spot(x, y, math.radians(float(q["yaw_deg"]) + dyaw), q.get("depth_m"), None if rev is None else bool(rev),
                  q.get("name") or q.get("id"), params)
        s_["id"] = q.get("id")
        out.append(s_)
    return out


def parked_at(pose, spots, params=None):
    """The spot the robot stands parked in (position and heading within the tolerances), or None."""
    p = merged(params)
    for s in spots or []:
        if math.hypot(pose[0] - s["x"], pose[1] - s["y"]) <= p["parked_tol_m"] and \
                abs(wrap(pose[2] - s["yaw"])) <= math.radians(p["parked_tol_deg"]):
            return s
    return None


def line_frame(pose, a, b):
    """(along, lateral, heading error) of the robot relative to the line a -> b (map xy): along from a, lateral to the
    left of the direction a -> b, heading error = robot yaw - line yaw."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    d = b - a
    L = float(np.hypot(*d))
    u = d / max(L, 1e-9)
    r = np.array([pose[0], pose[1]]) - a
    return float(r @ u), float(-r[0] * u[1] + r[1] * u[0]), L, math.atan2(u[1], u[0])


def way_box(pose, end_xy, robot_length, robot_width, shrink, end_shrink=None):
    """The area the footprint sweeps from pose straight to end_xy (heading kept) that it does not cover already: from
    the robot's centre to the far end of its footprint at end_xy, sides shrunk by `shrink`, far end by `end_shrink`
    (default `shrink`). What stands behind the robot as it drives away (the wall at the back of a spot) is not in it."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    he = robot_length / 2.0 - (shrink if end_shrink is None else end_shrink)
    hw = robot_width / 2.0 - shrink
    p0 = np.array(pose[:2], float)
    p1 = np.asarray(end_xy, float)
    along = float((p1 - p0) @ np.array([c, s]))
    lo, hi = (along - he, 0.0) if along < 0 else (0.0, along + he)
    return p0, (c, s), lo, hi, hw


def in_way(points, box):
    """Points (N, 2) map xy inside the swept box of way_box."""
    if points is None or len(points) == 0:
        return np.zeros(0, bool)
    p0, (c, s), lo, hi, hw = box
    d = np.asarray(points, float)[:, :2] - p0
    a = d[:, 0] * c + d[:, 1] * s
    l = -d[:, 0] * s + d[:, 1] * c
    return (a >= lo) & (a <= hi) & (np.abs(l) <= hw)


class Maneuver(object):
    """One parking or leaving maneuver, as a list of legs: ('turn', yaw) in place, ('line', a, b, dir) straight from a
    to b (dir -1: backwards). Park: to the approach point first if the route left the robot farther than approach_tol_m
    from it (turn towards it, straight there), turn to the parked heading, the line backwards (reverse spot) to the
    spot. Leave: the line from the spot to the approach point. step() -> (state, v, w, why): state 'run' (send v, w),
    'done' or 'stop' (why: what went wrong; send zero)."""

    def __init__(self, kind, spot_, params=None, robot_length=0.99, robot_width=0.67):
        self.p = merged(params)
        self.kind = kind
        self.s = spot_
        self.rl, self.rw = robot_length, robot_width
        self.t0 = None
        self.legs = None
        self.k = 0
        self.phase = "start"
        self.why = ""
        self.t_sig = None             # since when the localization is not good enough

    def _plan(self, pose):
        s, p = self.s, self.p
        A, S = (s["ax"], s["ay"]), (s["x"], s["y"])
        rev = bool(s["reverse"])
        legs = []
        if self.kind == "park":
            d = math.hypot(A[0] - pose[0], A[1] - pose[1])
            if d > p["approach_tol_m"]:
                to = math.atan2(A[1] - pose[1], A[0] - pose[0])
                back = abs(wrap(to + math.pi - pose[2])) < abs(wrap(to - pose[2]))      # the smaller turn
                legs += [("turn", wrap(to + math.pi) if back else to), ("line", tuple(pose[:2]), A, -1.0 if back else 1.0)]
            legs += [("turn", s["yaw"]), ("line", A, S, -1.0 if rev else 1.0)]
        else:
            legs += [("line", S, A, 1.0 if rev else -1.0)]
        return legs

    def progress(self, pose):
        out = {"phase": self.phase, "leg": self.k, "legs": len(self.legs or [])}
        if self.legs and self.k < len(self.legs) and self.legs[self.k][0] == "line":
            _, a, b, _ = self.legs[self.k]
            along, lat, L, _ = line_frame(pose, a, b)
            out.update(along_m=round(along, 3), length_m=round(L, 3), lateral_m=round(lat, 3))
        return out

    def step(self, t, pose, sigma_xy=None, obstacles=None):
        p = self.p
        if self.t0 is None:
            self.t0 = t
        if pose is None:
            return self._stop("no pose")
        if self.legs is None:
            self.legs = self._plan(pose)
        if sigma_xy is not None and sigma_xy > p["max_sigma_xy_m"]:
            self.t_sig = t if self.t_sig is None else self.t_sig
            if t - self.t_sig > p["sigma_wait_s"]:
                return self._stop("localization not precise enough (%.0f cm)" % (100 * sigma_xy))
            return "run", 0.0, 0.0, "waiting for the localization (%.0f cm)" % (100 * sigma_xy)
        self.t_sig = None
        if t - self.t0 > p["max_time_s"]:
            return self._stop("not done in %.0f s" % p["max_time_s"])
        if self.k >= len(self.legs):
            self.phase = "done"
            return "done", 0.0, 0.0, "done"
        leg = self.legs[self.k]
        if leg[0] == "turn":
            self.phase = "turn"
            e = wrap(pose[2] - leg[1])
            if abs(e) <= math.radians(p["turn_tol_deg"]):
                self.k += 1
                return self._next(pose, "turned")
            return "run", 0.0, -math.copysign(min(p["turn_rate"], max(0.08, 1.2 * abs(e))), e), "turning"
        _, a, b, d = leg
        self.phase = "line"
        last = self.k == len(self.legs) - 1
        along, lat, L, yl = line_frame(pose, a, b)
        e_line = wrap(pose[2] - (yl if d > 0 else yl + math.pi))
        if along >= L - p["end_tol_m"]:
            self.k += 1
            return self._next(pose, "at the end of the line (%.0f cm off it, %.1f deg)" % (100 * abs(lat), math.degrees(e_line)))
        if last and along >= p["check_from_m"] and (abs(lat) > p["max_lateral_m"] or abs(e_line) > math.radians(p["max_yaw_deg"])):
            return self._stop("off the line: %.0f cm, %.1f deg" % (100 * lat, math.degrees(e_line)))
        if obstacles is not None and len(obstacles):
            hit = in_way(obstacles, way_box(pose, b, self.rl, self.rw, p["clear_shrink_m"], p["end_shrink_m"]))
            if hit.any():
                return self._stop("something in the way (%d cells)" % int(hit.sum()))
        v = d * min(p["speed"], max(0.04, 1.5 * (L - along)))
        # e_line: the angle of the direction of motion to the line a -> b (backwards the robot faces the other way);
        # the lateral error grows as |v| sin(e_line) either way: aim at -k_lat * lateral
        want = -max(-math.radians(p["max_steer_deg"]), min(math.radians(p["max_steer_deg"]), p["k_lat"] * lat))
        w = max(-p["max_yaw_rate"], min(p["max_yaw_rate"], p["k_yaw"] * (want - e_line)))
        return "run", v, w, "along %.2f of %.2f m" % (along, L)

    def _next(self, pose, why):
        if self.k >= len(self.legs):
            self.phase = "done"
            return "done", 0.0, 0.0, why
        return "run", 0.0, 0.0, why

    def _stop(self, why):
        self.phase = "stopped"
        self.why = why
        return "stop", 0.0, 0.0, why
