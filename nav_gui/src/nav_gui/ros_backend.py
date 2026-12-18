"""ROS back end of the navigation GUI (rospy; Python 3.8 robot / 3.12 RoboStack): subscribes to the stack's topics,
feeds model.NavModel and runs the commands through the stack's own interfaces. It never publishes velocities and never
touches twist_mux's e_stop lock: STOP is the velocity gate's latch (/nav/cmd_gate/set_stop), the joystick always wins.

Inputs (all optional; a missing one shows as "sin datos"):
  /localization/status (DiagnosticStatus), /localization/pose (PoseWithCovarianceStamped: sigma), /localization/events,
  TF map -> base_link (robot pose, 4 Hz polling; also while LOST: the frozen map -> odom + odometry; without TF the
  pose of /localization/pose), /gnss/fix (its
  quality, and the pose when there is no map frame, e.g. mode:=record), /nav/route_manager/status | route_geojson | events,
  /nav/cmd_gate/state, /nav/live_traversability/grid (+ TF to the map), /nav/live_traversability/near (only while a
  page shows the «LiDAR» layer: set_lidar), /joy_teleop/joy (connected),
  /joy_teleop/cmd_vel (in use), /odometry/wheel_fixed (actual speed), /odometry/fastlio (FAST-LIO rate),
  /map_session_logger/status, /status (husky_msgs/HuskyStatus of husky_base: battery, hardware e-stop, driver
  temperatures and faults; read as rospy.AnyMsg and parsed by husky.py, husky_msgs is not needed).
Commands: /nav/route_manager/plan_route, follow_route (action; cancel = an empty GoalID on its cancel topic: cancels
  whatever goal is active, also one sent by an earlier GUI), pause, resume; /nav/cmd_gate/set_stop, set_armed;
  /initialpose (operator prior) or /localization/relocalize; robot.launch through modes.ModeControl.
"""
import json
import math
import os
import threading
import time

import actionlib
import numpy as np
import rospy
import tf2_ros
import yaml
from actionlib_msgs.msg import GoalID
from diagnostic_msgs.msg import DiagnosticStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import Joy, NavSatFix, PointCloud2
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from nav_gui import health as H
from nav_gui import husky as HK
from nav_gui import livemap
from nav_gui.model import NavModel
from nav_gui.modes import ModeControl
from umh_map_builder.elevation import GridSpec
from umh_map_builder.geodesy import EnuFrame


def resolve_version(map_root, v):
    if v in ("", "LATEST"):
        with open(os.path.join(map_root, "LATEST")) as f:
            return f.read().strip()
    return v


def tf_xyyaw(ts):
    t, q = ts.transform.translation, ts.transform.rotation
    return t.x, t.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def tf_matrix(ts):
    x, y, yaw = tf_xyyaw(ts)
    T = np.eye(4)
    T[:2, :2] = [[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]]
    T[0, 3], T[1, 3] = x, y
    return T


class RosBackend(object):
    def __init__(self):
        gp = rospy.get_param
        self.map_root = os.path.expanduser(gp("~map_root", "/home/administrator/maps/umh"))
        self.map_version = resolve_version(self.map_root, gp("~map_version", "LATEST"))
        vdir = os.path.join(self.map_root, self.map_version)
        with open(os.path.join(vdir, "georef.yaml")) as f:
            self.enu = EnuFrame.from_dict(yaml.safe_load(f)["enu_origin"])
        meta = os.path.join(vdir, "products", "web", "meta.json")
        self.web_meta = None
        if os.path.exists(meta):
            with open(meta) as f:
                self.web_meta = json.load(f)
        if self.web_meta is None:
            rospy.logwarn("nav_gui: no %s: run umh_map_build.py products --web-only %s (no map background)", meta,
                          self.map_version)
        self.map_frame, self.base_frame = gp("~map_frame", "map"), gp("~base_frame", "base_link")
        self.model = NavModel(self.enu, self.map_version, deadman_label=gp("~deadman_label", "L2"),
                              fast_label=gp("~deadman_fast_label", "R2"))
        self.config = {"deadman_label": self.model.deadman_label, "deadman_fast_label": self.model.fast_label, "osm_online": bool(gp("~osm_online", True)),
                       "stop_button_label": gp("~stop_button_label", ""), "sim": bool(gp("~sim", False)),
                       "robot_width_m": float(gp("~robot_width_m", 0.67))}
        self.tf = tf2_ros.Buffer(cache_time=rospy.Duration(15.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf)
        self.grid_msg = None
        self.occ = None
        self.occ_window = float(gp("~occ_window_m", 24.0))
        self.static = None
        self.near_topic = gp("~near_topic", "/nav/live_traversability/near")
        self.near_sub = None                # subscribed only while a page shows the LiDAR layer
        self.near_msg = None
        self.lidar = None
        self.local_plan = None              # the controller's trajectory (the last one of any of its controllers)
        ns_rm, ns_gate = gp("~route_manager_ns", "/nav/route_manager"), gp("~gate_ns", "/nav/cmd_gate")
        self.ns_rm, self.ns_gate = ns_rm, ns_gate
        self.router = None                  # the route manager's planner: destinations are snapped with it (goals.py)
        self.router_params = None
        threading.Thread(target=self._load_static, args=(vdir, float(gp("~static_tol_m", 0.5))), daemon=True).start()
        S = rospy.Subscriber
        S(gp("~loc_status_topic", "/localization/status"), DiagnosticStatus,
          lambda m: self.model.on_loc_status(m.message, [(kv.key, kv.value) for kv in m.values]), queue_size=5)
        S(gp("~loc_pose_topic", "/localization/pose"), PoseWithCovarianceStamped, self.on_pose_cov, queue_size=2)
        S(gp("~loc_events_topic", "/localization/events"), String, self.on_json(self.model.on_loc_event), queue_size=20)
        S(ns_rm + "/status", String, self.on_json(self.model.on_mission), queue_size=5)
        S(ns_rm + "/route_geojson", String, lambda m: self.model.on_route(m.data), queue_size=2)
        S(ns_rm + "/events", String, self.on_json(lambda e: self.model.on_route_event(e.get("event", ""))),
          queue_size=20)
        S(ns_gate + "/state", String, self.on_json(self.model.on_gate), queue_size=5)
        S(gp("~live_grid_topic", "/nav/live_traversability/grid"), OccupancyGrid, self.on_grid, queue_size=1,
          buff_size=2 ** 22)
        for nm in gp("~local_plan_topics", ["/move_base_flex/%s/local_plan" % k for k in (
                "TebLocalPlannerROS", "TebNarrow", "TebAlign", "TebTight")]):
            S(nm, Path, self.on_local_plan, queue_size=1)
        S(gp("~joy_topic", "/joy_teleop/joy"), Joy, lambda m: self.model.on_joy(), queue_size=1)
        S(gp("~joy_cmd_topic", "/joy_teleop/cmd_vel"), Twist, lambda m: self.model.on_joy_cmd(), queue_size=1)
        S(gp("~speed_topic", "/odometry/wheel_fixed"), Odometry,
          lambda m: self.model.on_speed(m.twist.twist.linear.x, m.twist.twist.angular.z), queue_size=1)
        S(gp("~fastlio_topic", "/odometry/fastlio"), Odometry, lambda m: self.model.on_fastlio(), queue_size=5)
        S(gp("~logger_topic", "/map_session_logger/status"), String, self.on_json(self.model.on_logger), queue_size=2)
        S(gp("~gnss_topic", "/gnss/fix"), NavSatFix, self.on_gnss, queue_size=2)
        S(gp("~husky_status_topic", "/status"), rospy.AnyMsg, self.on_husky, queue_size=2)
        self.pub_initial = rospy.Publisher(gp("~initialpose_topic", "/initialpose"), PoseWithCovarianceStamped,
                                           queue_size=1)
        self.pub_cancel = rospy.Publisher(ns_rm + "/follow_route/cancel", GoalID, queue_size=1)
        if self.config["sim"]:                  # dev tool «Recolocar robot aquí» (nav_bringup/tools/nav_sim.py)
            self.pub_sim = rospy.Publisher(gp("~sim_command_topic", "/sim/command"), String, queue_size=2)
        self.action = None
        self.modes = ModeControl(gp("~mode_control", "process"), log_dir=gp("~mode_log_dir", "") or None,
                                 mode_args=gp("~mode_args", {"nav": "allow_arm:=true"}))
        self.cpu = H.CpuSampler(os.environ.get("ROS_MASTER_URI"), refresh_s=30.0, caller=rospy.get_name())
        self.disk_paths = gp("~disks", {"datos": "/media/administrator/data", "sistema": "/"})
        self.t_pose = 0.0
        self.loc_pose = None
        self.model.events.add("gui", "GUI arrancada: mapa %s (%s)" % (self.map_version, self.map_root))

    # ------------------------------------------------------------------ inputs
    def _load_static(self, vdir, tol):
        self._load_router(vdir)
        try:
            from nav_bringup.route_core import load_static_mask
            self.static = load_static_mask(vdir, tol)
        except Exception as e:
            rospy.logwarn("nav_gui: static obstacles not loaded (%s): every live obstacle shows as unexpected", e)

    def _load_router(self, vdir):
        """The planner of the route manager (its ~planner and ~routing parameters, when it runs), so a point snapped here
        is where the route manager's own snap puts it."""
        try:
            from nav_bringup import grid_router as GR
            q = self._planner_params()
            r = GR.load_router(vdir, q[0], route_params=q[1], log=rospy.logwarn)
            r.version = self.map_version
            self.router_params, self.router = q, r
        except Exception as e:
            rospy.logwarn("nav_gui: planner not loaded (%s): no destinations / routes from the GUI", e)

    def _planner_params(self):
        return (rospy.get_param(self.ns_rm + "/planner", "grid"), rospy.get_param(self.ns_rm + "/routing", {}))

    def check_routing_params(self):
        """Reload the planner if the route manager's parameters changed (e.g. it started after the GUI)."""
        try:
            q = self._planner_params()
        except Exception:
            return
        if self.router is not None and q != self.router_params:
            self._load_router(os.path.join(self.map_root, self.map_version))

    @staticmethod
    def on_json(fn):
        def cb(m):
            try:
                d = json.loads(m.data)
            except ValueError:
                return
            fn(d)
        return cb

    def on_pose_cov(self, m):
        c = m.pose.covariance
        self.model.on_pose_cov(math.sqrt(max(c[0], c[7], 0.0)), math.degrees(math.sqrt(max(c[35], 0.0))))
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.loc_pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                         time.monotonic())

    def on_gnss(self, m):
        fix = m.status.status >= 0 and math.isfinite(m.latitude) and math.isfinite(m.longitude)
        sigma = math.sqrt(max(m.position_covariance[0], 0.0))
        self.model.on_gnss_fix(m.status.status if fix else -1, sigma)
        if fix:
            self.model.on_gnss(m.latitude, m.longitude, sigma)

    def on_grid(self, m):
        self.grid_msg = m

    def on_husky(self, m):
        try:
            if m._connection_header.get("type", HK.TYPE) != HK.TYPE:
                return
            self.model.on_husky(HK.parse(m._buff))
        except Exception as e:                       # a different /status message: ignore it (once in the log)
            if not getattr(self, "_husky_err", False):
                self._husky_err = True
                rospy.logwarn("nav_gui: /status not parsed as husky_msgs/HuskyStatus (%s)", e)

    # ------------------------------------------------------------------ emitter hooks
    def tick(self, now):
        if now - getattr(self, "t_params", -1e9) >= 10.0:
            self.t_params = now
            self.check_routing_params()
        if now - self.t_pose >= 0.25:
            self.t_pose = now
            try:
                ts = self.tf.lookup_transform(self.map_frame, self.base_frame, rospy.Time(0))
                self.model.on_pose(*tf_xyyaw(ts))
            except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException):
                lp = self.loc_pose                  # no TF (e.g. a bag without /tf): the localization's own pose
                if lp is not None and time.monotonic() - lp[3] <= 1.0:
                    self.model.on_pose(lp[0], lp[1], lp[2], source="loc_pose")

    def occ_payload(self):
        m = self.grid_msg
        pose = self.model.pose
        if m is None or pose is None:
            return self.occ
        stamp = m.header.stamp.to_sec()
        if self.occ is not None and self.occ.get("stamp") == stamp:
            return self.occ
        try:
            ts = self.tf.lookup_transform(self.map_frame, m.header.frame_id, m.header.stamp, rospy.Duration(0.05))
        except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException):
            try:
                ts = self.tf.lookup_transform(self.map_frame, m.header.frame_id, rospy.Time(0))
            except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException):
                return self.occ
        T = tf_matrix(ts)                                   # the live grid is axis-aligned in its frame (odom)
        o = m.info.origin.position
        g = GridSpec(o.x, o.y, m.info.resolution, m.info.width, m.info.height)
        data = np.asarray(m.data, np.int8).reshape(g.shape)
        self.occ = livemap.occupancy_payload(g, data, T, pose[:2], self.enu, self.occ_window, 0.2, self.static, stamp)
        return self.occ

    def set_lidar(self, on):
        """Subscribe to the live layer's near zone while some page shows the «LiDAR» layer (its messages are ~100-400 kB)."""
        if on and self.near_sub is None:
            self.near_sub = rospy.Subscriber(self.near_topic, PointCloud2, self.on_near, queue_size=1, buff_size=2 ** 23)
        elif not on and self.near_sub is not None:
            self.near_sub.unregister()
            self.near_sub, self.near_msg, self.lidar = None, None, None

    def on_near(self, m):
        self.near_msg = m

    def lidar_payload(self):
        """The near zone as a 5 cm image around the robot (livemap.lidar_payload), from the last message (None: none)."""
        m, pose = self.near_msg, self.model.pose
        if m is None or pose is None:
            return None
        stamp = m.header.stamp.to_sec()
        if self.lidar is not None and self.lidar.get("stamp") == stamp:
            return self.lidar
        try:
            ts = self.tf.lookup_transform(self.map_frame, m.header.frame_id, m.header.stamp, rospy.Duration(0.05))
        except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException):
            try:
                ts = self.tf.lookup_transform(self.map_frame, m.header.frame_id, rospy.Time(0))
            except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException):
                return self.lidar
        from nav_bringup.near_cloud import from_cloud
        P = from_cloud(m)
        T = tf_matrix(ts)
        if len(P):
            P = np.c_[P[:, :2] @ T[:2, :2].T + T[:2, 3], P[:, 2]]     # heights stay
        self.lidar = livemap.lidar_payload(P, pose[:2], self.enu, stamp=stamp)
        return self.lidar

    def on_local_plan(self, m):
        self.local_plan = (time.monotonic(), m)

    def near_payload(self):
        """What moves with the robot at the rate of its position: the controller's local plan, [[lat, lon], ...] ([] when
        it is older than 1 s: the robot is not being driven)."""
        lp = self.local_plan
        if lp is None or time.monotonic() - lp[0] > 1.0 or len(lp[1].poses) < 2:
            return {"plan": []}
        try:
            ts = self.tf.lookup_transform(self.map_frame, lp[1].header.frame_id, rospy.Time(0))
        except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException):
            return {"plan": []}
        P = np.array([[p.pose.position.x, p.pose.position.y, 0.0, 1.0] for p in lp[1].poses[:60]]) @ tf_matrix(ts).T
        lat, lon, _ = self.enu.to_geodetic(np.c_[P[:, :2], np.zeros(len(P))])
        return {"plan": [[round(float(a), 7), round(float(b), 7)] for a, b in zip(lat, lon)]}

    def health_extra(self):
        h = {"cpu": self.cpu.sample(), "disks": H.disks(self.disk_paths)}
        return h

    def mode_status(self):
        st = self.modes.status()
        st["nav_running"] = self.model.inputs(self.model.clock())["nav_running"]
        return st

    def mode_start(self, mode):
        ok, msg = self.modes.start(mode)
        return {"success": ok, "message": msg}

    def mode_stop(self):
        ok, msg = self.modes.stop()
        return {"success": ok, "message": msg}

    # ------------------------------------------------------------------ commands
    def _srv(self, name, typ, req=None, timeout=3.0):
        rospy.wait_for_service(name, timeout)
        p = rospy.ServiceProxy(name, typ)
        return p() if req is None else p(req)

    def _route_fields(self, req, goal):
        fy = req.get("final_yaw_deg")
        if fy is not None and req.get("waypoints") and not req.get("route_geojson"):
            # a final heading travels in the GeoJSON form (top-level "final_yaw_deg"; FollowRoute has no field for it)
            req = dict(req, route_geojson={"type": "FeatureCollection", "final_yaw_deg": float(fy), "features": [
                {"type": "Feature", "properties": {"order": k}, "geometry": {"type": "Point", "coordinates": [
                    float(p[1]), float(p[0])]}} for k, p in enumerate(req["waypoints"])]})
        elif fy is not None and isinstance(req.get("route_geojson"), dict):
            req = dict(req, route_geojson=dict(req["route_geojson"], final_yaw_deg=float(fy)))
        if req.get("route_geojson"):
            goal.route_geojson = req["route_geojson"] if isinstance(req["route_geojson"], str) else \
                json.dumps(req["route_geojson"])
        elif req.get("edge_ids"):
            goal.edge_ids = [int(e) for e in req["edge_ids"]]
            goal.map_version = str(req.get("map_version") or "")
        elif req.get("waypoints"):
            goal.waypoints_lat = [float(p[0]) for p in req["waypoints"]]
            goal.waypoints_lon = [float(p[1]) for p in req["waypoints"]]
        else:
            raise ValueError("ruta vacía")
        goal.allow_inferred = bool(req.get("allow_inferred", False))
        goal.start_from_robot = True
        return goal

    def plan(self, req):
        from nav_bringup.srv import PlanRoute, PlanRouteRequest
        try:
            r = self._srv(self.ns_rm + "/plan_route", PlanRoute, self._route_fields(req, PlanRouteRequest()), 5.0)
        except rospy.ROSException as e:
            return {"success": False, "code": "nav_off", "message": str(e)}
        out = {"success": bool(r.ok), "message": r.message, "map_version": r.map_version}
        if r.ok:
            out.update(route=json.loads(r.route_geojson), length_m=round(r.length_m, 1),
                       driven_length_m=round(r.driven_length_m, 1), inferred_length_m=round(r.inferred_length_m, 1),
                       edge_ids=list(r.edge_ids))
        return out

    def go(self, req):
        from nav_bringup.msg import FollowRouteAction, FollowRouteGoal
        if self.action is None:
            self.action = actionlib.SimpleActionClient(self.ns_rm + "/follow_route", FollowRouteAction)
        if self._stop_latched():
            return {"success": False, "code": "stop_latched", "message": "autonomy STOP latched"}
        if not self.action.wait_for_server(rospy.Duration(3.0)):
            return {"success": False, "code": "nav_off", "message": "follow_route action server not available"}
        goal = self._route_fields(req, FollowRouteGoal())
        if req.get("max_speed"):
            goal.max_speed = float(req["max_speed"])

        def done(state, result):
            if result is not None:
                names = {0: "completada", 1: "fallida", 2: "cancelada", 3: "rechazada"}
                self.model.on_route_event("Ruta %s: %s (%.0f m, %.0f s)" % (
                    names.get(result.outcome, result.outcome), result.message, result.distance_travelled_m,
                    result.duration_s))
        self.action.send_goal(goal, done_cb=done)
        # the route manager plans when it accepts the goal: a refusal comes back at once (a route being driven
        # keeps the goal active)
        if self.action.wait_for_result(rospy.Duration(1.0)):
            res = self.action.get_result()
            if res is not None and res.outcome != 0:
                return {"success": False, "code": "refused", "message": res.message}
        return {"success": True, "message": "route sent to the route manager"}

    def door_confirm(self):
        """The operator says the door the robot waits for is open (route manager ~door_confirm)."""
        r = self._srv(self.ns_rm + "/door_confirm", Trigger)
        return {"success": r.success, "message": r.message}

    def accept_reroute(self):
        """The operator accepts the long re-route the route waits for (route manager ~accept_reroute)."""
        r = self._srv(self.ns_rm + "/accept_reroute", Trigger)
        return {"success": r.success, "message": r.message}

    def save_incident(self, note=""):
        """«Guardar incidencia»: the black box (nav_blackbox, docs/nav_blackbox.md). With a note: a std_msgs/String on
        ~incident_mark_topic (/blackbox/mark: a manual incident whose summary carries the note) when the black box
        listens; else (or without a note) its service ~incident_service (/blackbox/save_incident, std_srvs/Trigger; any
        service whose request has a string field gets the note there). Neither: {"success": False, "code":
        "unavailable"}. The service call runs with a 15 s limit in its own thread (rospy calls have no timeout)."""
        import threading as _th
        from std_msgs.msg import String as _Str
        note = str(note or "")[:500]
        mark = rospy.get_param("~incident_mark_topic", "/blackbox/mark")
        if note and mark:
            if getattr(self, "_pub_mark", None) is None:
                self._pub_mark = rospy.Publisher(mark, _Str, queue_size=2)
            t_end = time.monotonic() + 1.5
            while self._pub_mark.get_num_connections() == 0 and time.monotonic() < t_end:
                time.sleep(0.1)
            if self._pub_mark.get_num_connections() > 0:
                self._pub_mark.publish(_Str(data=note))
                return {"success": True, "message": "note sent to %s (the black box saves a manual incident)" % mark}
        name = rospy.get_param("~incident_service", "/blackbox/save_incident")
        try:
            import rosservice
            typ = rosservice.get_service_type(name)
        except Exception:
            typ = None
        if not typ:
            return {"success": False, "code": "unavailable", "message": "%s not available" % name}
        try:
            import roslib.message
            cls = roslib.message.get_service_class(typ)
            req = cls._request_class()
            for f, ft in zip(req.__slots__, req._slot_types):
                if ft == "string":
                    setattr(req, f, note)
                    break
        except Exception as e:
            return {"success": False, "code": "unavailable", "message": "%s (%s): %s" % (name, typ, e)}
        out = {}

        def call():
            try:
                r = rospy.ServiceProxy(name, cls)(req)
                out["r"] = {"success": bool(getattr(r, "success", True)), "message": str(getattr(r, "message", ""))}
            except Exception as e:                     # noqa: BLE001 (any service error is reported)
                out["r"] = {"success": False, "message": "%s: %s" % (name, e)}
        th = _th.Thread(target=call, daemon=True)
        th.start()
        th.join(15.0)
        return out.get("r") or {"success": False, "message": "%s: no answer in 15 s" % name}

    def pause(self):
        r = self._srv(self.ns_rm + "/pause", Trigger)
        return {"success": r.success, "message": "pausa" if r.success else "nada que pausar (%s)" % r.message}

    def _stop_latched(self):
        g = self.model.gate or {}
        return bool((g.get("stop") or {}).get("latched"))

    def resume(self):
        """«Reanudar»: releases the autonomy STOP if latched (the route manager resumes the route it paused for it),
        else resumes a paused route."""
        if self._stop_latched():
            r = self._srv(self.ns_gate + "/set_stop", SetBool, False)
            return {"success": r.success, "message": r.message}
        r = self._srv(self.ns_rm + "/resume", Trigger)
        return {"success": r.success, "message": "reanudada" if r.success else "nada que reanudar (%s)" % r.message}

    release = resume

    def cancel(self):
        self.pub_cancel.publish(GoalID())
        return {"success": True, "message": "cancelación enviada"}

    def stop(self):
        try:
            r = self._srv(self.ns_gate + "/set_stop", SetBool, True, 1.0)
            return {"success": True, "message": r.message}
        except (rospy.ROSException, rospy.ServiceException) as e:
            try:                                             # no gate (mode:=localize / old stack): pause at least
                self._srv(self.ns_rm + "/pause", Trigger, None, 1.0)
                return {"success": False, "code": "no_gate_paused", "message": "velocity gate down (%s): paused" % e}
            except (rospy.ROSException, rospy.ServiceException):
                return {"success": False, "code": "no_autonomy", "message": "neither the velocity gate nor the route "
                                                                            "manager answer"}

    def arm(self, armed):
        r = self._srv(self.ns_gate + "/set_armed", SetBool, bool(armed))
        return {"success": r.success, "message": r.message}

    def sim_teleport(self, lat, lon, yaw_deg=None):
        """Simulation only: the simulator moves the robot there (its localization follows)."""
        e = self.enu.to_enu(float(lat), float(lon), self.enu.h0)
        c = [float(e[0]), float(e[1])] + ([math.radians(float(yaw_deg))] if yaw_deg is not None else [])
        self.pub_sim.publish(String(data=json.dumps({"teleport": c})))
        return {"success": True, "message": "teleport (%.1f, %.1f)" % (c[0], c[1])}

    def relocalize(self, lat=None, lon=None, yaw_deg=None):
        if lat is None or lon is None:
            r = self._srv(rospy.get_param("~relocalize_service", "/localization/relocalize"), Trigger)
            return {"success": r.success, "message": r.message or "relocalización global pedida"}
        e = self.enu.to_enu(float(lat), float(lon), self.enu.h0)
        m = PoseWithCovarianceStamped()
        m.header.frame_id, m.header.stamp = self.map_frame, rospy.Time.now()
        m.pose.pose.position.x, m.pose.pose.position.y = float(e[0]), float(e[1])
        yaw = math.radians(float(yaw_deg)) if yaw_deg is not None else 0.0
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        sxy = float(rospy.get_param("~prior_sigma_m", 3.0))
        syaw = math.radians(float(rospy.get_param("~prior_sigma_yaw_deg", 20.0))) if yaw_deg is not None else math.pi
        cov = [0.0] * 36
        cov[0] = cov[7] = sxy ** 2
        cov[14] = 1.0
        cov[21] = cov[28] = 0.05
        cov[35] = syaw ** 2
        m.pose.covariance = cov
        self.pub_initial.publish(m)
        return {"success": True, "message": "pose inicial enviada: (%.1f, %.1f) m%s, sigma %.0f m" % (
            e[0], e[1], ", %.0f°" % yaw_deg if yaw_deg is not None else ", rumbo libre", sxy)}
