"""Demo back end without ROS (Python 3.8+), like the cameras GUI's dummy: the real map version and path graph (routes
are planned with nav_bringup.grid_router, as the route manager does), a robot that drives the planned route at
0.7 m/s (R2 held) or 0.3 m/s (L2: script(fast=False)), a scripted person ahead, the velocity gate's STOP / arming / dead-man logic (nav_bringup.cmd_gate), the Husky's
/status (battery draining with the distance, driver / motor temperatures, the hardware e-stop: script(estop=True)), a
final turn in place when the route asks for a final heading, and synthetic health. For working on the page and for the UI tests; the closed-loop simulation with the real stack is
nav_bringup/tools/sim_run.sh with NAV_GUI=1 (docs/nav_gui.md).

    python3 nav_gui/nodes/nav_gui_node --dummy [--map-root ... --port 5153]
"""
import json
import math
import os
import threading
import time

import numpy as np
import yaml

from nav_gui import livemap
from nav_gui.model import NavModel
from umh_map_builder.elevation import GridSpec
from umh_map_builder.geodesy import EnuFrame


class DummyBackend(object):
    def __init__(self, map_root, map_version="LATEST", start=(93.0, -27.2, math.radians(-170.0))):
        self.map_root = map_root
        if map_version in ("", "LATEST"):
            with open(os.path.join(map_root, "LATEST")) as f:
                map_version = f.read().strip()
        self.map_version = map_version
        vdir = os.path.join(map_root, map_version)
        with open(os.path.join(vdir, "georef.yaml")) as f:
            self.enu = EnuFrame.from_dict(yaml.safe_load(f)["enu_origin"])
        meta = os.path.join(vdir, "products", "web", "meta.json")
        self.web_meta = None
        if os.path.exists(meta):
            with open(meta) as f:
                self.web_meta = json.load(f)
        from nav_bringup import cmd_gate as CG
        from nav_bringup import grid_router as GR
        from nav_bringup import route_core as RC
        self.RC = RC
        self.router = GR.load_router(vdir)
        self.router.version = map_version
        self.gate = CG.CmdGate({"allow_arm": True, "deadman_axis": 2, "deadman_fast_axis": 5, "max_speed": 0.7})
        self.gate.armed = True
        self.model = NavModel(self.enu, map_version, deadman_label="L2")
        self.config = {"deadman_label": self.model.deadman_label, "deadman_fast_label": self.model.fast_label, "osm_online": False, "sim": True, "dummy": True,
                       "robot_width_m": 0.67}
        self.battery_v, self.charge = 25.8, 0.80        # the 2026-11-30 outings: 27.1 V full, 25.2 V / 61 % at the end
        self.estop = False
        self.door, self.narrow, self.incident_ok, self.cross_s0 = None, False, False, 0.0
        self.long_rr = None                  # scripted long re-route waiting for the operator (dict) | None
        self.final_yaw = None
        self.t_husky = 0.0
        self.motor_temp = 24.0
        self.x, self.y, self.yaw = start
        self.v = 0.0
        self.route = None
        self.s = 0.0
        self.state = "IDLE"
        self.paused_by = None
        self.message = ""
        self.loc_status = "OK"
        self.deadman, self.fast = True, True  # a trigger held, and which one: R2 (fast) or L2
        self.gnss = (2, 0.02)                # NavSatStatus, sigma: RTK fixed
        self.ground = "driven"
        self.person = None                   # (x, y) of a scripted obstacle
        self.nav = True                      # navigation "running" (False: no route manager / gate data)
        self.joy_until = None                # scripted joystick takeover until this time
        self.code = None
        self.detour_ll, self.s_rejoin = None, 0.0
        self.mode = {"backend": "dummy", "running": True, "mode": "nav", "owner": "dummy", "modes": ["record",
                     "localize", "nav"], "args": {}}
        self.lock = threading.RLock()
        self.t_last = time.monotonic()
        self.grid_t = 0.0
        self.occ = None
        self.model.events.add("gui", "GUI de demostración (sin ROS): mapa %s" % map_version)

    # ------------------------------------------------------------------ simulation
    def tick(self, now):
        with self.lock:
            dt = min(now - self.t_last, 0.5)
            self.t_last = now
            t = now
            takeover = self.joy_until is not None and now < self.joy_until
            if self.joy_until is not None and not takeover:
                self.joy_until = None
                if self.state == "OVERRIDE":
                    self.state, self.paused_by = "PAUSED", "joystick"
            if takeover:
                self.model.on_joy_cmd()
                if self.state in ("FOLLOWING", "BLOCKED", "DETOUR"):
                    self.state = "OVERRIDE"
            self.gate.on_status(t, self.loc_status)
            self.gate.on_layer(t)
            near = self._person_dist()
            v_route = 0.2 if self.state == "DOOR_CROSSING" else 0.25 if self.narrow else \
                0.3 if near is not None or self.ground != "driven" else 0.7
            self.gate.on_heartbeat(t, self.state in ("FOLLOWING", "DETOUR", "HELD", "ALIGNING", "DOOR_CROSSING"), v_route)
            self.gate.on_joy(t, [0] * 15, [0, 0, -1.0 if self.deadman and not self.fast else 1.0, 0, 0,
                                           -1.0 if self.deadman and self.fast else 1.0])
            lim, reason = self.gate.limit(t)
            if self.state == "FOLLOWING" and reason == "deadman_released":
                self.state = "HELD"
            elif self.state == "HELD" and reason != "deadman_released":
                self.state = "FOLLOWING"
            if self.state == "FOLLOWING" and self.loc_status in ("LOST", "OUT_OF_MAP"):
                self.state = "STOPPED_LOCALIZATION"
            elif self.state == "STOPPED_LOCALIZATION" and self.loc_status in ("OK", "DEGRADED"):
                self.state = "FOLLOWING"
            if self.state == "DETOUR" and self.s >= self.s_rejoin:
                self.state, self.message, self.detour_ll = "FOLLOWING", "back on the route", None
                self.model.on_route_event("mission: DETOUR -> FOLLOWING back on the route")
            moving = self.state in ("FOLLOWING", "DETOUR", "DOOR_CROSSING") and self.route is not None and lim > 0 and \
                self.gate.armed and not self.estop
            if self.state == "DOOR_CROSSING" and self.s - self.cross_s0 >= 3.0:
                self.state, self.message, self.door = "FOLLOWING", "door passed", None
                self.model.on_route_event("mission: DOOR_CROSSING -> FOLLOWING door passed")
            if self.state == "ALIGNING":
                if self.final_yaw is None or abs(math.atan2(math.sin(self.final_yaw - self.yaw),
                                                            math.cos(self.final_yaw - self.yaw))) < math.radians(5):
                    self.state, self.message, self.code = "SUCCEEDED", "goal reached, turned", "goal_reached"
                    self.model.on_route_event("mission: ALIGNING -> SUCCEEDED goal reached, turned")
                elif lim > 0 and self.gate.armed and not self.estop:
                    d = math.atan2(math.sin(self.final_yaw - self.yaw), math.cos(self.final_yaw - self.yaw))
                    self.yaw += max(-0.6 * dt, min(0.6 * dt, d))
            if self.state == "FOLLOWING" and self.person is not None and self.route is not None:
                k = self.route.index_at(min(self.s + 2.0, self.route.length))
                if math.hypot(self.route.x[k] - self.person[0], self.route.y[k] - self.person[1]) < 1.0:
                    self.state, self.message = "BLOCKED", "route blocked 2.0 m ahead (person)"
                    moving = False
            target = lim if moving else 0.0
            self.v += np.clip(target - self.v, -1.0 * dt, 0.8 * dt)
            if self.route is not None and self.v > 0:
                self.s = min(self.s + self.v * dt, self.route.length)
                k = self.route.index_at(self.s)
                self.x, self.y, self.yaw = self.route.x[k], self.route.y[k], self.route.yaw[k]
                if self.s >= self.route.length - 0.3:
                    self.v = 0.0
                    if self.final_yaw is not None:
                        self.state, self.message = "ALIGNING", "at the goal: turning in place"
                        self.model.on_route_event("mission: FOLLOWING -> ALIGNING turning in place")
                    else:
                        self.state, self.message, self.code = "SUCCEEDED", "goal reached", "goal_reached"
                        self.model.on_route_event("mission: FOLLOWING -> SUCCEEDED goal reached")
                self.battery_v = max(self.battery_v - 0.0004 * self.v * dt, 22.0)
                self.charge = max(self.charge - 0.0001 * self.v * dt, 0.0)
                self.motor_temp = min(self.motor_temp + 0.02 * self.v * dt, 48.0)
            self.model.on_pose(self.x, self.y, self.yaw)
            self.model.on_pose_cov(0.06, 0.4)
            self.model.on_gnss_fix(*self.gnss)
            self.model.on_loc_status(self.loc_status, [("sigma_xy", "0.05"), ("lock", "confirmed"), ("segment", "1"),
                                                       ("fastlio", "ok")])
            self.model.on_speed(self.v, 0.0)
            if now - self.t_husky >= 1.0:
                self.t_husky = now
                drv = 0.0 if self.estop else (0.59 + 2.0 * abs(self.v))
                self.model.on_husky({"battery_voltage": self.battery_v - 0.4 * abs(self.v), "charge_estimate":
                                     round(self.charge, 2), "left_driver_voltage": 5.7 if self.estop else
                                     self.battery_v - 2.3, "right_driver_voltage": 5.7 if self.estop else
                                     self.battery_v - 2.3, "left_driver_current": drv, "right_driver_current": drv,
                                     "mcu_and_user_port_current": 3.2, "left_driver_temp": 31.5,
                                     "right_driver_temp": 30.8, "left_motor_temp": self.motor_temp,
                                     "right_motor_temp": self.motor_temp - 1.5, "ros_control_loop_freq": 10.0,
                                     "capacity_estimate": 480, "e_stop": self.estop, "lockout": False,
                                     "timeout": False, "ros_pause": False, "no_battery": False,
                                     "current_limit": False})
            self.model.on_fastlio()
            self.model.on_joy()
            st = self.gate.state(t)
            st["cmd_out"] = "/cmd_vel" if self.gate.armed else "/nav/cmd_vel_dryrun"
            if not self.nav:
                return
            self.model.on_gate(st)
            r = self.route
            self.model.on_mission({"state": self.state, "message": self.message, "code": self.code,
                                   "hold": "deadman_released" if self.state == "HELD" else None,
                                   "progress_m": round(self.s, 1), "remaining_m": round(r.length - self.s, 1) if r else 0,
                                   "length_m": round(r.length, 1) if r else 0, "speed_limit": v_route if moving else 0.0,
                                   "cross_track_m": 0.02 if r else None, "current_edge": None,
                                   "current_ground": self.ground if r else None,
                                   "unexpected_obstacle_m": near, "paused_by": self.paused_by,
                                   "map_version": self.map_version, "stop_latched": self.gate.stop["latched"],
                                   "blockage": {"dist_m": 2.0} if self.state == "BLOCKED" else None,
                                   "final_yaw_deg": None if self.final_yaw is None else
                                   round(math.degrees(self.final_yaw), 1),
                                   "narrow": bool(self.narrow and self.state in ("FOLLOWING", "BLOCKED", "DETOUR")),
                                   "narrow_gap_m": 0.18 if self.narrow else None,
                                   "block_narrow": bool(self.narrow and self.state == "BLOCKED"),
                                   "no_alternative": "long_reroute" if self.long_rr and self.state == "BLOCKED"
                                   else None,
                                   "long_reroute": self.long_rr if self.state == "BLOCKED" else None,
                                   "detour_latlon": self.detour_ll if self.state == "DETOUR" else None,
                                   "door": dict(self.door, waited_s=round(now - self.door["t0"], 1),
                                                phase="cross" if self.state == "DOOR_CROSSING" else "wait")
                                   if self.door else None})
            self.model.on_logger({"recording": True, "session": "husky_a200_demo", "keyframes": int(self.s),
                                  "path_m": round(self.s, 1), "run_path_m": round(self.s, 1), "closed_count": 0})

    def _person_dist(self):
        if self.person is None:
            return None
        d = math.hypot(self.person[0] - self.x, self.person[1] - self.y) - 0.5
        return round(d, 2) if d < 3.0 else None

    def occ_payload(self):
        now = time.monotonic()
        if now - self.grid_t < 0.6 and self.occ is not None:
            return self.occ
        self.grid_t = now
        g = GridSpec(self.x - 12.0, self.y - 12.0, 0.2, 120, 120)
        X, Y = g.centers()
        data = np.zeros(g.shape, np.int8)
        data[np.hypot(X - self.x, Y - self.y) > 11.0] = -1
        if self.person is not None:
            data[np.hypot(X - self.person[0], Y - self.person[1]) < 0.35] = 100
        self.occ = livemap.occupancy_payload(g, data, np.eye(4), (self.x, self.y), self.enu, stamp=round(now, 1))
        return self.occ

    def set_lidar(self, on):
        self.lidar_on = bool(on)

    def lidar_payload(self):
        """A corridor 1.6 m wide along the robot's heading (heights 0.1-1.2 m) and the scripted person, at 5 cm."""
        now = time.monotonic()
        if now - getattr(self, "lidar_t", -1e9) < 0.4 and getattr(self, "lidar", None) is not None:
            return self.lidar
        self.lidar_t = now
        u = np.arange(-4.0, 4.0, 0.05)
        c, s_ = math.cos(self.yaw), math.sin(self.yaw)
        P = []
        for side in (0.8, -0.8):
            for h in (0.15, 0.45, 0.75, 1.05):
                P.append(np.c_[self.x + c * u - s_ * side, self.y + s_ * u + c * side, np.full(len(u), h)])
        if self.person is not None:
            a = np.linspace(0, 2 * math.pi, 24, endpoint=False)
            for h in (0.5, 1.0):
                P.append(np.c_[self.person[0] + 0.25 * np.cos(a), self.person[1] + 0.25 * np.sin(a), np.full(24, h)])
        self.lidar = livemap.lidar_payload(np.concatenate(P), (self.x, self.y), self.enu, stamp=round(now, 1))
        return self.lidar

    def health_extra(self):
        return {"cpu": {"nodes": {"/laserMapping": {"cores": 0.71, "rss_mb": 900},
                                  "/nav/live_traversability": {"cores": 0.48, "rss_mb": 180},
                                  "/lidar_localization": {"cores": 0.26, "rss_mb": 700},
                                  "nav_gui (this)": {"cores": 0.03, "rss_mb": 90}},
                        "host_cores": 3.1, "ncpu": 8, "load1": 3.4},
                "disks": {"datos": {"free_gb": 812.0, "total_gb": 916.0, "used_pct": 11.4}}}

    def mode_status(self):
        return dict(self.mode)

    def mode_start(self, mode):
        self.mode.update(running=True, mode=mode)
        self.nav = mode == "nav"
        return {"success": True, "message": "demo: mode:=%s" % mode}

    def mode_stop(self):
        self.mode.update(running=False, mode=None)
        self.nav = False
        return {"success": True, "message": "demo: parado"}

    # ------------------------------------------------------------------ commands
    def _plan(self, req):
        RC = self.RC
        ai = bool(req.get("allow_inferred"))
        if req.get("edge_ids"):
            return self.router.plan_edges([int(e) for e in req["edge_ids"]], start=(self.x, self.y), allow_inferred=ai)
        if req.get("route_geojson"):
            mode, pts, props = RC.parse_geojson(req["route_geojson"], self.enu)
            if props.get("drawn") and hasattr(self.router, "line_points"):
                pts, guides = self.router.line_points(pts, ai)
                return self.router.plan_line((self.x, self.y), pts, guides, ai)
        elif req.get("waypoints"):
            pts = RC.latlon_to_xy(self.enu, [p[0] for p in req["waypoints"]], [p[1] for p in req["waypoints"]])
            mode = "via"
        else:
            raise ValueError("ruta vacía")
        if mode == "follow":
            return self.router.plan_follow(pts, allow_inferred=ai, start=(self.x, self.y), start_name="the robot")
        return self.router.plan_via([(self.x, self.y)] + [tuple(p) for p in pts], allow_inferred=ai,
                                    names=["the robot"] + ["waypoint %d" % (k + 1) for k in range(len(pts))])

    def plan(self, req):
        if not self.nav:
            return {"success": False, "code": "nav_off", "message": "route manager not running (demo)"}
        try:
            r = self._plan(req)
        except (ValueError, KeyError) as e:
            err = {"kind": e.code, "point": e.point, "name": e.name, "dist_m": e.dist_m, "max_m": e.max_m} \
                if getattr(e, "code", None) else None
            return {"success": False, "message": "no route: %s" % e, "code": "no_route", "error": err}
        if r.inferred_length() > 0 and not req.get("allow_inferred"):
            return {"success": False, "message": "route needs %.0f m of not-yet-driven edges (allow_inferred false)"
                    % r.inferred_length(), "code": "needs_inferred"}
        return {"success": True, "message": "route %.0f m" % r.length, "route": r.geojson(self.enu, step=4),
                "length_m": round(r.length, 1), "driven_length_m": round(r.driven_length(), 1),
                "inferred_length_m": round(r.inferred_length(), 1), "edge_ids": r.edges(),
                "map_version": self.map_version}

    def go(self, req):
        with self.lock:
            if self.gate.stop["latched"]:
                return {"success": False, "message": "autonomy STOP latched: release it first", "code": "stop_latched"}
            res = self.plan(req)
            if not res["success"]:
                return res
            self.route = self._plan(req)
            self.s, self.state, self.message, self.paused_by, self.code = 0.0, "FOLLOWING", "following", None, None
            fy = req.get("final_yaw_deg")
            self.final_yaw = math.radians(float(fy)) if fy is not None else None
            self.model.on_route(json.dumps(self.route.geojson(self.enu, step=4)))
            self.model.on_route_event("mission: IDLE -> FOLLOWING route %.0f m" % self.route.length)
            return {"success": True, "message": "ruta enviada (demo)"}

    def pause(self):
        with self.lock:
            if self.state not in ("FOLLOWING", "BLOCKED", "HELD", "ALIGNING", "DOOR_WAIT", "DOOR_CROSSING"):
                return {"success": False, "message": "nada que pausar"}
            self.state, self.paused_by = "PAUSED", "request"
            return {"success": True, "message": "pausa"}

    def resume(self):
        with self.lock:
            if self.gate.stop["latched"]:
                ok, msg = self.gate.set_stop(time.monotonic(), False, "service")
                if self.state == "PAUSED" and self.paused_by == "stop":
                    self.state, self.paused_by = "FOLLOWING", None
                return {"success": ok, "message": msg}
            if self.state in ("PAUSED", "BLOCKED", "OVERRIDE"):
                self.state, self.paused_by, self.person = "FOLLOWING", None, None
                return {"success": True, "message": "reanudada"}
            return {"success": False, "message": "nada que reanudar"}

    release = resume

    def cancel(self):
        with self.lock:
            if self.state in ("IDLE", "SUCCEEDED", "CANCELED", "FAILED"):
                return {"success": False, "message": "no hay ruta activa"}
            self.state, self.message, self.code = "CANCELED", "canceled", "canceled"
            return {"success": True, "message": "cancelada"}

    def stop(self):
        with self.lock:
            ok, msg = self.gate.set_stop(time.monotonic(), True, "service")
            if self.state in ("FOLLOWING", "BLOCKED", "DETOUR", "HELD", "ALIGNING"):
                self.state, self.paused_by = "PAUSED", "stop"
            return {"success": True, "message": msg}

    def arm(self, armed):
        ok, msg = self.gate.set_armed(time.monotonic(), armed)
        return {"success": ok, "message": msg}

    def sim_teleport(self, lat, lon, yaw_deg=None):
        x, y, _ = self.enu.to_enu(float(lat), float(lon), self.enu.h0)
        self.script(robot=(float(x), float(y)) + ((math.radians(float(yaw_deg)),) if yaw_deg is not None else ()))
        return {"success": True, "message": "teleport (demo)"}

    def relocalize(self, lat=None, lon=None, yaw_deg=None):
        self.model.on_loc_event({"kind": "prior", "text": "operator prior (demo) %s %s %s" % (lat, lon, yaw_deg)})
        return {"success": True, "message": "pose inicial enviada (demo)" if lat is not None else
                "relocalización pedida (demo)"}

    # ------------------------------------------------------------------ scripted states (UI tests)
    def door_confirm(self):
        with self.lock:
            if self.state != "DOOR_WAIT" or not self.door:
                return {"success": False, "message": "no door is being waited for"}
            self.state, self.cross_s0 = "DOOR_CROSSING", self.s
            self.door["confirmed"] = "gui"
            self.model.on_route_event("mission: DOOR_WAIT -> DOOR_CROSSING door confirmed by the operator")
            return {"success": True, "message": "DOOR_CROSSING"}

    def accept_reroute(self):
        with self.lock:
            if self.state != "BLOCKED" or not self.long_rr:
                return {"success": False, "message": "no long re-route is waiting"}
            self.state, self.message, self.long_rr = "FOLLOWING", "re-routed (accepted by the operator)", None
            self.model.on_route_event("mission: BLOCKED -> FOLLOWING long re-route accepted by the operator")
            return {"success": True, "message": "FOLLOWING"}

    def save_incident(self, note=""):
        """Demo: the black-box recorder is «no disponible» unless script(incident_ok=True)."""
        if not self.incident_ok:
            return {"success": False, "code": "unavailable", "message": "/blackbox/save_incident not available"}
        return {"success": True, "message": "incident saved (demo): %s" % (note or "-")}

    def script(self, **kw):
        """person=(x, y) | None, loc='OK'|'LOST'|..., deadman=bool (a trigger held), fast=bool (which one: R2 or
        L2), gnss=(NavSatStatus, sigma), ground='driven'|'seen', joystick=seconds (a takeover), nav=bool,
        robot=(x, y[, yaw]) (teleport), estop=bool (the robot's red mushroom), battery=volts, charge=0..1,
        narrow=bool (narrow-passage mode), door=dict(name, glass, type, timeout, needs_confirm, dist_m) | None (the
        route waits in front of that door), incident_ok=bool (the black-box service answers), long_reroute=dict(length_m,
        remaining_m, cap_m) | None (the route waits BLOCKED for the operator to accept a long re-route), detour=metres
        (the next stretch of the route is driven as a DETOUR drawn 1 m to its left)."""
        with self.lock:
            if kw.get("detour") and self.state == "FOLLOWING":
                r, a = self.route, self.s
                self.s_rejoin = min(a + float(kw["detour"]), r.length)
                k = [r.index_at(q) for q in np.linspace(a, self.s_rejoin, 9)]
                off = np.sin(np.linspace(0, math.pi, 9))                  # 0 at both ends, 1 m in the middle
                yaw = np.asarray(r.yaw)[k]
                xy = np.c_[np.asarray(r.x)[k] - off * np.sin(yaw), np.asarray(r.y)[k] + off * np.cos(yaw)]
                self.detour_ll = [list(self.model.latlon(x, y)) for x, y in xy]
                self.state, self.message = "DETOUR", "detour around a blockage"
            if "long_reroute" in kw:
                if kw["long_reroute"] and self.state in ("FOLLOWING", "BLOCKED"):
                    self.long_rr = dict({"length_m": 1074.0, "remaining_m": 104.0, "cap_m": 312.0},
                                        **kw["long_reroute"])
                    self.state, self.message = "BLOCKED", "route blocked; the re-route is too long: waiting for the " \
                        "operator"
                elif not kw["long_reroute"]:
                    self.long_rr = None
                    if self.state == "BLOCKED":
                        self.state = "FOLLOWING"
            if "narrow" in kw:
                self.narrow = bool(kw["narrow"])
            if "incident_ok" in kw:
                self.incident_ok = bool(kw["incident_ok"])
            if "door" in kw:
                if kw["door"] and self.state in ("FOLLOWING", "DOOR_WAIT", "DOOR_CROSSING"):
                    self.door = dict({"dist_m": 1.2, "type": "auto", "glass": False, "timeout": False,
                                      "needs_confirm": False, "seen_open": False}, **kw["door"])
                    self.door["t0"] = time.monotonic()
                    self.state, self.message = "DOOR_WAIT", "stopped before the door"
                elif not kw["door"]:
                    self.door = None
                    if self.state in ("DOOR_WAIT", "DOOR_CROSSING"):
                        self.state = "FOLLOWING"
            if "estop" in kw:
                self.estop = bool(kw["estop"])
            if "battery" in kw:
                self.battery_v = float(kw["battery"])
            if "charge" in kw:
                self.charge = float(kw["charge"])
            if "joystick" in kw:
                self.joy_until = time.monotonic() + float(kw["joystick"])
            if "nav" in kw:
                self.nav = bool(kw["nav"])
                self.mode.update(running=self.nav, mode="nav" if self.nav else None)
            if "robot" in kw:
                self.x, self.y = float(kw["robot"][0]), float(kw["robot"][1])
                if len(kw["robot"]) > 2:
                    self.yaw = float(kw["robot"][2])
            if "person" in kw:
                self.person = kw["person"]
            if "loc" in kw:
                self.loc_status = kw["loc"]
            if "deadman" in kw:
                self.deadman = bool(kw["deadman"])
            if "fast" in kw:
                self.fast = bool(kw["fast"])
            self.gnss, self.ground = kw.get("gnss", self.gnss), kw.get("ground", self.ground)
