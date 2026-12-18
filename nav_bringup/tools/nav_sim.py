#!/usr/bin/env python3
"""DEV tool (rospy): lightweight closed-loop simulator for nav_bringup on the real campus geometry (map products).

Replaces the robot, the localization and the live layer; everything else is the real stack (route manager,
move_base_flex + TEB + costmaps, cmd_gate) plus the real twist_mux with the robot's current configuration:
- skid-steer kinematics: integrates /husky_velocity_controller/cmd_vel (twist_mux output; 0.5 s command timeout like
  the Husky controller) with a first-order lag, acceleration limits and yaw-rate slip; publishes TF odom -> base_link,
  /odometry/wheel_fixed and /odometry/dead_reckoning;
- localization: TF map -> odom (a fixed offset + rotation, so that map != odom) and /localization/status from the
  scenario script (OK by default, DEGRADED / LOST windows);
- live layer: what the real node would publish (/nav/live_traversability/obstacles, /clearing, /grid, /near): the map
  version's geometric obstacles (traversability reasons obstacle / step / slope / rough, minus the cells the robot
  drove = map artefacts) plus scripted people (moving discs) and barriers, seen through a 2D ray cast (tall obstacles
  and people occlude) and remembered like the real layer. /near (the fine near zone, nav_bringup.near_cloud): within
  5 m, the outlines of the seen obstacle cells at 5 cm, the people and barriers, and with ~fine_world (scenario
  "fine_world": true) the version's fine tiles (tiles_fine, 0.1 m voxels, heights over the products' ground) instead of
  the cells where they exist (the truth stays the cells': the fine tiles also hold the operator walking beside the
  robot and other clutter, isolated points in the driven corridors; their clearance is recorded as d_fine).
  ~near_costmap (scenario "near_costmap"): the obstacles cloud uses the near points instead of the cells they explain,
  as the real node; ~near (scenario "near", default true) false: no near zone at all;
- scripted joystick override (/joy_teleop/cmd_vel) and resume calls; sends the FollowRoute goal and records ground
  truth (pose, clearance to obstacles / people, collisions, speed, cross-track to the planned route) into ~out JSON.
- interactive mode (scenario "interactive": true, e.g. for the navigation GUI): no goal is sent and the simulator runs
  until shutdown; /joy_teleop/joy carries a held DS4 L2 trigger (axis 2, the robot.launch dead-man) unless released,
  /initialpose and /localization/relocalize give a short LOST -> DEGRADED -> OK relocalization, /localization/pose is
  published like the real node, and /sim/command (std_msgs/String JSON) changes things at run time:
  {"loc": "LOST", "duration": 10}, {"deadman": false}, {"person": [x, y], "radius": 0.35}, {"clear_people": true},
  {"joystick": 3.0} (a takeover: zero /joy_teleop/cmd_vel for that many seconds), {"estop": true} (the robot's
  hardware e-stop: motors unpowered, /status e_stop), {"battery": 23.4} (volts on /status), {"teleport": [x, y, yaw]},
  {"open_door": k} / {"close_door": k}.
- doors (scenario "doors": [{"p0": [x, y], "p1": [x, y], "glass": false, "auto": true, "trigger_m": 3.0,
  "open_after_s": 3.0, "open_at": t}]): a closed door is a wall segment for the ground truth (contacts); an opaque one
  is also seen by the simulated LiDAR (occludes), a glass one is invisible to it. A door with open_after_s opens that long
  after the robot centre first comes within trigger_m of the doorway centre (automatic, or someone opening it); open_at (s) opens it at a scripted time
  (a manual door someone opens); a door with close_after_s closes that long after the robot centre left trigger_m
  (automatic; it opens again as before), the others only by /sim/command {"close_door": k}; "confirm_after_open_s":
  the operator calls the route manager's ~door_confirm this long after the door opened (retried every 2 s until it is
  accepted). The scenario may also script "door_confirm_at": [t, ...] and "cancel_at": t (absolute times).
- "thin_walls": true draws the walls one cell thick in the simulated live layer (default: two, a margin for the
  0.2 m cells; a parking spot 12 cm wider than the robot on each side needs the thin form).
- outside the map (> 15 m from its keyframes) the status says so (in_map, map_distance), as the real node; with the scenario's
  "outside_error_m" the pose the stack gets is that far from the true one there, in a direction that turns with the distance.
  Interactive runs also publish the Husky's /status (husky_msgs/HuskyStatus layout, 1 Hz; nav_gui.husky) when nav_gui
  is importable: battery draining with the distance, temperatures, e-stop.

  rosrun nav_bringup nav_sim.py _scenario:=<scenario.json> _out:=<summary.json> [_map_root:=...] [_version:=v0002]
"""
import glob
import json
import math
import os
import threading
import time

import actionlib
import numpy as np
import rospy
import tf2_ros
from diagnostic_msgs.msg import DiagnosticStatus
from geometry_msgs.msg import Point, PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from diagnostic_msgs.msg import KeyValue
from sensor_msgs.msg import Joy, PointCloud2, PointField
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse

from nav_bringup.msg import FollowRouteAction, FollowRouteGoal
from umh_map_builder import products as PRD
from umh_map_builder import traversability as T
from umh_map_builder.elevation import GridSpec

HL, HW = 0.495, 0.335


def cloud(points, frame, stamp):
    m = PointCloud2()
    m.header.frame_id, m.header.stamp = frame, stamp
    m.height, m.width = 1, len(points)
    m.fields = [PointField("x", 0, 7, 1), PointField("y", 4, 7, 1), PointField("z", 8, 7, 1)]
    m.point_step, m.row_step, m.is_dense = 12, 12 * len(points), True
    m.data = np.ascontiguousarray(points, np.float32).tobytes()
    return m


def ndimage_dilate(m, it=1):
    from scipy import ndimage
    return ndimage.binary_dilation(m, iterations=it)


def rot2(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


class Sim(object):
    def __init__(self):
        gp = rospy.get_param
        self.sc = json.load(open(gp("~scenario")))
        self.out_path = gp("~out")
        vdir = "%s/%s" % (gp("~map_root", os.environ.get("NAV_MAP_ROOT", "")), gp("~version", "v0002"))
        pts = [self.sc["start"][:2]] + [w[:2] for w in self.sc.get("goal", {}).get("waypoints_map", [])]
        P = np.array(pts, float)
        lo, hi = P.min(0) - 70, P.max(0) + 70
        if gp("~interactive", self.sc.get("interactive", False)):
            lo = hi = None                                   # anywhere on the map
        air = None
        if gp("~air", False):
            from nav_bringup import grid_router as GR
            air = GR.load_router(vdir, "air")
            g = air.grid
            lo, hi = (g.x0, g.y0), (g.x0 + g.nx * g.res, g.y0 + g.ny * g.res)
        self.g, L = PRD.read_layers(vdir, "traversability", ["cls", "reasons"], lo, hi)
        g = self.g
        _, Ev = PRD.read_layers(vdir, "elevation", ["driven", "obstacle_h"], (g.x0, g.y0),
                                (g.x0 + g.nx * g.res, g.y0 + g.ny * g.res))
        geo = (L["cls"] == T.LETHAL) & ((L["reasons"] & T.R_GEOMETRIC) > 0) & ~(Ev["driven"] > 0)
        if air is not None:                                  # ~air: the world of the planner "air"
            geo &= air.clear == 0
        self.static_lethal = geo
        self.static_tall = geo & (np.nan_to_num(Ev["obstacle_h"]) >= 0.5)
        self.fine = None                                     # fine world: (N, 3) map x y + height over the ground
        if gp("~fine_world", self.sc.get("fine_world", False)):
            from nav_bringup.near_cloud import load_fine_map
            self.fine = load_fine_map(vdir, (g.x0, g.y0), (g.x0 + g.nx * g.res, g.y0 + g.ny * g.res))
            self.fine = None if self.fine is None else self.fine.astype(float)
            rospy.loginfo("nav_sim: fine world, %d points", 0 if self.fine is None else len(self.fine))
        self.near_costmap = bool(gp("~near_costmap", self.sc.get("near_costmap", False)))
        self.near_on = bool(gp("~near", self.sc.get("near", True)))   # false: no near zone (A/B of its cost)
        from scipy import ndimage
        self.static_dist = ndimage.distance_transform_edt(~geo) * self.g.res
        self.known = np.full(self.g.shape, -1, np.int8)      # perception memory (map frame)
        # state (map frame) and the fixed map -> odom offset
        x, y, yaw = self.sc["start"]
        self.x, self.y, self.yaw = float(x), float(y), float(yaw)
        self.v = self.w = 0.0
        self.cmd = (0.0, 0.0, -1e9)
        self.mo = (self.x - 3.0, self.y + 2.0, 0.35)         # odom origin in map (x, y, yaw)
        self.kf_tree, self.map_dist, self.path, self.err = None, 0.0, 0.0, (0.0, 0.0)
        kf = [np.load(f)[:, :2, 3] for f in sorted(glob.glob(vdir + "/graph/poses_*.npy"))]
        if kf:
            from scipy.spatial import cKDTree
            self.kf_tree = cKDTree(np.concatenate(kf))
        self.R_mo = rot2(self.mo[2])
        self.lock = threading.Lock()
        self.t0 = None
        self.log = []
        self.result = None
        self.route = None
        self.events = []
        self.tfb = tf2_ros.TransformBroadcaster()
        self.pub_wf = rospy.Publisher("/odometry/wheel_fixed", Odometry, queue_size=5)
        self.pub_dr = rospy.Publisher("/odometry/dead_reckoning", Odometry, queue_size=5)
        self.pub_status = rospy.Publisher("/localization/status", DiagnosticStatus, queue_size=5)
        self.pub_obs = rospy.Publisher("/nav/live_traversability/obstacles", PointCloud2, queue_size=2)
        self.pub_clear = rospy.Publisher("/nav/live_traversability/clearing", PointCloud2, queue_size=2)
        self.pub_grid = rospy.Publisher("/nav/live_traversability/grid", OccupancyGrid, queue_size=2)
        self.pub_near = rospy.Publisher("/nav/live_traversability/near", PointCloud2, queue_size=2)
        self.pub_joy = rospy.Publisher("/joy_teleop/cmd_vel", Twist, queue_size=5)
        self.pub_truth = rospy.Publisher("/sim/truth", String, queue_size=5)
        rospy.Subscriber("/husky_velocity_controller/cmd_vel", Twist, self.on_cmd, queue_size=5)
        rospy.Subscriber("/nav/route_manager/route", Path, self.on_route, queue_size=1)
        rospy.Subscriber("/nav/route_manager/events", String, lambda m: self.events.append(
            (self.now(), json.loads(m.data).get("event"))), queue_size=50)
        self.interactive = bool(gp("~interactive", self.sc.get("interactive", False)))
        self.loc_override = []                               # (t0, t1, status) set at run time
        self.deadman = True
        self.fast = bool(gp("~fast", True))                  # with two dead-men: R2 held (fast) or L2 (slow)
        self.k_step = 0
        self.sc.setdefault("people", [])
        self.sc.setdefault("walls", [])
        self.sc.setdefault("doors", [])
        self.door_open = [False] * len(self.sc["doors"])         # door state, trigger time, opened time
        self.door_trig = [None] * len(self.sc["doors"])
        self.door_opened_t = [None] * len(self.sc["doors"])
        self.door_left = [None] * len(self.sc["doors"])          # since when the robot is out of an open door's trigger_m
        self.pub_pose = rospy.Publisher("/localization/pose", PoseWithCovarianceStamped, queue_size=5)
        if self.interactive:
            self.pub_joy_raw = rospy.Publisher("/joy_teleop/joy", Joy, queue_size=5)
            rospy.Subscriber("/initialpose", PoseWithCovarianceStamped, lambda m: self.relocalize("operator prior"),
                             queue_size=2)
            rospy.Service("/localization/relocalize", Trigger, lambda r: TriggerResponse(
                success=True, message=self.relocalize("service")))
            rospy.Subscriber("/sim/command", String, self.on_command, queue_size=10)
        self.estop, self.battery, self.odo_m, self.k_status = False, 25.9, 0.0, 0
        self.pub_husky = None
        if self.interactive:
            try:
                from nav_gui.husky import HuskyStatusMsg
                if HuskyStatusMsg is not None:
                    self.HuskyStatusMsg = HuskyStatusMsg
                    self.pub_husky = rospy.Publisher("/status", HuskyStatusMsg, queue_size=2)
            except ImportError:
                pass

    # ------------------------------------------------------------------ helpers
    def now(self):
        return rospy.get_time() - (self.t0 or rospy.get_time())

    def on_cmd(self, m):
        with self.lock:
            self.cmd = (m.linear.x, m.angular.z, rospy.get_time())

    def on_route(self, m):
        self.route = np.array([[p.pose.position.x, p.pose.position.y] for p in m.poses])

    def odom_pose(self):
        dx = np.array([self.x - self.mo[0], self.y - self.mo[1]])
        q = self.R_mo.T @ dx
        return q[0], q[1], self.yaw - self.mo[2]

    def relocalize(self, why):
        t = self.now()
        self.loc_override = [(t, t + 1.5, "LOST"), (t + 1.5, t + 4.5, "DEGRADED")]
        return "simulated relocalization (%s): LOST 1.5 s, DEGRADED 3 s, then OK" % why

    def on_command(self, m):
        try:
            c = json.loads(m.data)
        except ValueError:
            return
        t = self.now()
        if "loc" in c:
            self.loc_override = [(t, t + float(c.get("duration", 1e9)), str(c["loc"]))]
        if "deadman" in c:
            self.deadman = bool(c["deadman"])
        if "fast" in c:
            self.fast = bool(c["fast"])
        if "person" in c:
            self.sc["people"].append({"path": [c["person"]], "radius": float(c.get("radius", 0.35)), "t0": t})
        if c.get("clear_people"):
            self.sc["people"] = []
        if "joystick" in c:
            self.sc.setdefault("joy", []).append({"t0": t, "t1": t + float(c["joystick"]), "v": 0.0, "w": 0.0})
        if "estop" in c:
            self.estop = bool(c["estop"])
        if "battery" in c:
            self.battery = float(c["battery"])
        if "open_door" in c and 0 <= int(c["open_door"]) < len(self.door_open):
            self.door_open[int(c["open_door"])] = True
            self.door_opened_t[int(c["open_door"])] = t
        if "close_door" in c and 0 <= int(c["close_door"]) < len(self.door_open):
            self.door_open[int(c["close_door"])] = False
        if "teleport" in c:
            with self.lock:
                self.x, self.y = float(c["teleport"][0]), float(c["teleport"][1])
                if len(c["teleport"]) > 2:
                    self.yaw = float(c["teleport"][2])
        rospy.loginfo("nav_sim: command %s", c)

    def status(self, t):
        for t0, t1, st in self.loc_override:
            if t0 <= t < t1:
                return st
        for w in self.sc.get("loc", []):
            if w["t0"] <= t < w["t1"]:
                return w["status"]
        return "OK"

    def people(self, t):
        out = []
        for p in self.sc.get("people", []):
            if not (p.get("t0", 0) <= t < p.get("t1", 1e9)):
                continue
            W = np.array(p["path"], float)
            if len(W) == 1:
                out.append((W[0], p.get("radius", 0.3)))
                continue
            seg = np.hypot(*np.diff(W, axis=0).T)
            s = (t - p.get("t0", 0)) * p.get("speed", 1.0)
            if p.get("loop"):
                s = s % (2 * seg.sum())
                if s > seg.sum():
                    s = 2 * seg.sum() - s
            s = min(s, seg.sum())
            k = int(np.searchsorted(np.cumsum(seg), s))
            k = min(k, len(seg) - 1)
            s0 = np.r_[0, np.cumsum(seg)][k]
            a = (s - s0) / max(seg[k], 1e-9)
            out.append((W[k] + a * (W[k + 1] - W[k]), p.get("radius", 0.3)))
        return out

    def walls(self, t, sensed=False):
        """Wall segments at time t: scripted walls and closed doors (sensed: only what the LiDAR sees, i.e. not the
        closed glass doors)."""
        out = [w for w in self.sc.get("walls", []) if w.get("t0", 0) <= t < w.get("t1", 1e9)]
        for k, d in enumerate(self.sc.get("doors", [])):
            if not self.door_open[k] and not (sensed and d.get("glass")):
                out.append(d)
        return out

    def update_doors(self, t):
        for k, d in enumerate(self.sc.get("doors", [])):
            c = 0.5 * (np.array(d["p0"], float) + np.array(d["p1"], float))
            near = math.hypot(self.x - c[0], self.y - c[1]) <= float(d.get("trigger_m", 3.0))
            if self.door_open[k]:
                if near or d.get("close_after_s") is None:
                    self.door_left[k] = None
                elif self.door_left[k] is None:
                    self.door_left[k] = t
                elif t - self.door_left[k] >= float(d["close_after_s"]):
                    self.door_open[k], self.door_trig[k], self.door_left[k] = False, None, None
                    self.events.append((t, "sim: door %d closed" % k))
                continue
            if d.get("open_after_s") is not None and self.door_trig[k] is None and near:
                self.door_trig[k] = t
                self.events.append((t, "sim: door %d triggered (opens in %.1f s)" % (k, float(d.get("open_after_s", 3.0)))))
            due = (self.door_trig[k] is not None and t - self.door_trig[k] >= float(d.get("open_after_s", 3.0))) or \
                (d.get("open_at") is not None and t >= float(d["open_at"]))
            if due:
                self.door_open[k] = True
                self.door_opened_t[k] = t
                self.events.append((t, "sim: door %d open" % k))

    def dyn_mask(self, t, sensed=True):
        """Cells occupied by people and walls (map grid); sensed: as the LiDAR sees them (no closed glass doors)."""
        g = self.g
        m = np.zeros(g.shape, bool)
        # scenario "perceive_touching_cells": a disc marks every cell it touches (the real layer marks any cell with
        # points; the default, cells whose centre lies inside it, under-represents small boxes by up to a cell)
        touch = 0.5 * g.res if self.sc.get("perceive_touching_cells") else 0.0
        for c, r in self.people(t):
            i, j, ok = g.index(c[None])
            if not ok[0]:
                continue
            n = int(r / g.res) + 2
            j0, j1, i0, i1 = max(j[0] - n, 0), min(j[0] + n + 1, g.ny), max(i[0] - n, 0), min(i[0] + n + 1, g.nx)
            X, Y = np.meshgrid(g.x0 + (np.arange(i0, i1) + 0.5) * g.res, g.y0 + (np.arange(j0, j1) + 0.5) * g.res)
            m[j0:j1, i0:i1] |= np.hypot(X - c[0], Y - c[1]) <= r + touch
        for w in self.walls(t, sensed):
            a, b = np.array(w["p0"], float), np.array(w["p1"], float)
            n = int(np.hypot(*(b - a)) / 0.05) + 2
            P = a + np.linspace(0, 1, n)[:, None] * (b - a)
            i, j, ok = self.g.index(P)
            m[j[ok], i[ok]] = True
            if not self.sc.get("thin_walls"):                 # "thin_walls": only the cells the segment crosses
                m[np.clip(j[ok] + 1, 0, self.g.ny - 1), i[ok]] = True
        return m

    # ------------------------------------------------------------------ loops
    def step(self, ev):
        t = rospy.get_time()
        if self.t0 is None:
            self.t0 = t
            self.last = t
        dt = min(max(t - self.last, 0.0), 0.1)
        self.last = t
        with self.lock:
            vc, wc, tc = self.cmd
        if t - tc > 0.5 or getattr(self, "estop", False):         # e-stop: motors unpowered
            vc = wc = 0.0
        tau, amax, wmax = 0.15, 1.0, 2.0
        dv = np.clip((vc - self.v) * min(dt / tau, 1.0), -amax * dt, amax * dt)
        dw = np.clip((wc - self.w) * min(dt / tau, 1.0), -wmax * dt, wmax * dt)
        self.v += dv
        self.w += dw
        wr = 0.92 * self.w                                    # skid-steer yaw-rate efficiency
        self.x += self.v * math.cos(self.yaw + 0.5 * wr * dt) * dt
        self.y += self.v * math.sin(self.yaw + 0.5 * wr * dt) * dt
        self.yaw += wr * dt
        self.path += abs(self.v) * dt
        if self.kf_tree is not None and self.k_step % 10 == 0:
            self.map_dist = float(self.kf_tree.query([self.x, self.y])[0])
        e = float(self.sc.get("outside_error_m", 0.0)) * min(max(self.map_dist - 15.0, 0.0) / 10.0, 1.0)
        self.err = (e * math.cos(self.path / 25.0), e * math.sin(self.path / 25.0))
        stamp = rospy.Time.from_sec(t)
        ox, oy, oyaw = self.odom_pose()
        tr = TransformStamped()
        tr.header.stamp, tr.header.frame_id, tr.child_frame_id = stamp, "odom", "base_link"
        tr.transform.translation.x, tr.transform.translation.y = ox, oy
        tr.transform.rotation.z, tr.transform.rotation.w = math.sin(oyaw / 2), math.cos(oyaw / 2)
        mo = TransformStamped()
        mo.header.stamp, mo.header.frame_id, mo.child_frame_id = stamp + rospy.Duration(0.1), "map", "odom"
        mo.transform.translation.x, mo.transform.translation.y = self.mo[0] + self.err[0], self.mo[1] + self.err[1]
        mo.transform.rotation.z, mo.transform.rotation.w = math.sin(self.mo[2] / 2), math.cos(self.mo[2] / 2)
        self.tfb.sendTransform([tr, mo])
        od = Odometry()
        od.header.stamp, od.header.frame_id, od.child_frame_id = stamp, "odom", "base_link"
        od.pose.pose.position.x, od.pose.pose.position.y = ox, oy
        od.pose.pose.orientation = tr.transform.rotation
        od.twist.twist.linear.x, od.twist.twist.angular.z = self.v, wr
        self.pub_wf.publish(od)
        self.pub_dr.publish(od)
        st = self.now()
        self.k_step += 1
        if self.interactive and self.k_step % 3 == 0:           # ds4drv layout: 15 buttons, 6 axes, L2 = axis 2, R2 = 5
            fast = self.fast and rospy.get_param_cached("/nav/cmd_gate/deadman_fast_axis", -1) >= 0
            j = Joy()
            j.header.stamp, j.header.frame_id = stamp, "/dev/input/ps4"
            j.axes = [0.0, 0.0, -1.0 if self.deadman and not fast else 1.0, 0.0, 0.0, -1.0 if self.deadman and fast else 1.0]
            j.buttons = [0] * 15
            self.pub_joy_raw.publish(j)
        # joystick script
        for j in self.sc.get("joy", []):
            if j["t0"] <= st < j["t1"]:
                tw = Twist()
                tw.linear.x, tw.angular.z = j.get("v", 0.0), j.get("w", 0.0)
                self.pub_joy.publish(tw)

    def status_loop(self, ev):
        s = DiagnosticStatus()
        s.name, s.message = "localization", self.status(self.now())
        s.level = 0 if s.message == "OK" else (2 if s.message == "LOST" else 1)
        locked = s.message in ("OK", "DEGRADED")
        out = self.map_dist > 15.0
        s.values = [KeyValue(key="reason", value="outside the map: RTK" if out else "simulated"),
                    KeyValue(key="in_map", value=str(not out)), KeyValue(key="map_distance", value="%.1f" % self.map_dist),
                    KeyValue(key="lock", value="confirmed" if s.message == "OK"
                                                                        else "tentative" if locked else "none"),
                    KeyValue(key="sigma_xy", value="0.050" if locked else "inf"), KeyValue(key="segment", value="1"),
                    KeyValue(key="fastlio", value="ok")]
        self.pub_status.publish(s)
        self.k_status += 1
        if self.pub_husky is not None and self.k_status % 10 == 0:          # the Husky's /status, 1 Hz
            self.odo_m += abs(self.v) * 1.0
            v = self.battery - 0.0004 * self.odo_m - 0.4 * abs(self.v)
            drv = 0.0 if self.estop else 0.59 + 2.0 * abs(self.v)
            self.pub_husky.publish(self.HuskyStatusMsg({
                "battery_voltage": v, "charge_estimate": max(0.0, min(1.0, (v - 23.0) / 3.0)),
                "left_driver_voltage": 5.7 if self.estop else v - 2.3, "right_driver_voltage": 5.7 if self.estop else v - 2.3,
                "left_driver_current": drv, "right_driver_current": drv, "mcu_and_user_port_current": 3.2,
                "left_driver_temp": 31.0, "right_driver_temp": 30.5, "left_motor_temp": min(24.0 + 0.05 * self.odo_m, 50.0),
                "right_motor_temp": min(23.0 + 0.05 * self.odo_m, 49.0), "ros_control_loop_freq": 10.0,
                "capacity_estimate": 480, "e_stop": self.estop}, self.k_status, rospy.get_time(), "base_link"))
        if locked:                                              # like the real node: the pose only while locked
            m = PoseWithCovarianceStamped()
            m.header.stamp, m.header.frame_id = rospy.Time.now(), "map"
            m.pose.pose.position.x, m.pose.pose.position.y = self.x + self.err[0], self.y + self.err[1]
            m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
            cov = [0.0] * 36
            cov[0] = cov[7] = 0.05 ** 2 if s.message == "OK" else 0.3 ** 2
            cov[35] = math.radians(0.5) ** 2
            m.pose.covariance = cov
            self.pub_pose.publish(m)

    def perceive(self, ev):
        t = self.now()
        self.update_doors(t)
        dyn = self.dyn_mask(t, sensed=True)
        lethal = self.static_lethal | dyn
        tall = self.static_tall | dyn
        g = self.g
        res = g.res
        # 2D ray cast from the robot (720 rays, 12 m): visible until the first tall lethal cell (inclusive)
        ang = self.yaw + np.linspace(-np.pi, np.pi, 720, endpoint=False)
        r = np.arange(0.3, 12.0, res / 2)
        X = self.x + np.cos(ang)[:, None] * r[None]
        Y = self.y + np.sin(ang)[:, None] * r[None]
        i = np.floor((X - g.x0) / res).astype(int)
        j = np.floor((Y - g.y0) / res).astype(int)
        ok = (i >= 0) & (i < g.nx) & (j >= 0) & (j < g.ny)
        i, j = np.clip(i, 0, g.nx - 1), np.clip(j, 0, g.ny - 1)
        occl = tall[j, i] & ok
        first = np.where(occl.any(1), occl.argmax(1), len(r) - 1)
        vis = ok & (np.arange(len(r))[None] <= first[:, None])
        self.known[j[vis], i[vis]] = np.where(lethal[j[vis], i[vis]], 1, 0)
        # moving people leave nothing behind once their cells are seen free again (done above); window output
        half = 12.0
        ci, cj = int((self.x - g.x0) / res), int((self.y - g.y0) / res)
        n = int(half / res)
        j0, j1, i0, i1 = max(cj - n, 0), min(cj + n, g.ny), max(ci - n, 0), min(ci + n, g.nx)
        sub = self.known[j0:j1, i0:i1]
        jj, ii = np.nonzero(sub == 1)
        Lm = np.c_[g.x0 + (ii + i0 + 0.5) * res, g.y0 + (jj + j0 + 0.5) * res]
        jj, ii = np.nonzero(sub == 0)
        Fm = np.c_[g.x0 + (ii + i0 + 0.5) * res, g.y0 + (jj + j0 + 0.5) * res]
        # 4 points per lethal cell (like the real node), all to base_link
        off = np.array([[-0.05, -0.05], [-0.05, 0.05], [0.05, -0.05], [0.05, 0.05]])
        Lm4 = (Lm[:, None, :] + off[None]).reshape(-1, 2) if len(Lm) else np.zeros((0, 2))
        Rb = rot2(self.yaw).T

        def to_base(P, z):
            if len(P) == 0:
                return np.zeros((0, 3))
            q = (P - [self.x, self.y]) @ Rb.T
            return np.c_[q, np.full(len(q), z)]
        stamp = rospy.Time.now()
        near = self.near_points(t, lethal, tall) if self.near_on else np.zeros((0, 3))
        if self.near_costmap and len(near):
            from nav_bringup import live_layer as LL
            sub_g = GridSpec(g.x0 + i0 * res, g.y0 + j0 * res, res, i1 - i0, j1 - j0)
            sub_l = sub == 1
            Lm4 = LL.costmap_obstacles(sub_g, sub_l, np.full(sub_l.shape, T.R_OBSTACLE, np.uint16), near,
                                       (self.x, self.y), 5.0, 0.05, 2)[:, :2]
        self.pub_obs.publish(cloud(to_base(Lm4, 0.3), "base_link", stamp))
        if len(near) or self.pub_near.get_num_connections():
            ox_, oy_, oyaw_ = self.odom_pose()
            Rn = rot2(oyaw_ - self.yaw)
            Q = (near[:, :2] - [self.x, self.y]) @ Rn.T + [ox_, oy_] if len(near) else np.zeros((0, 2))
            self.pub_near.publish(cloud(np.c_[Q, near[:, 2]] if len(near) else np.zeros((0, 3)), "odom", stamp))
        self.pub_clear.publish(cloud(to_base(Fm, -0.1), "base_link", stamp))
        # grid in odom (axis-aligned resample)
        N = 2 * n
        ox, oy, _ = self.odom_pose()
        gx0 = math.floor((ox - half) / res) * res
        gy0 = math.floor((oy - half) / res) * res
        Xo, Yo = np.meshgrid(gx0 + (np.arange(N) + 0.5) * res, gy0 + (np.arange(N) + 0.5) * res)
        Pm = np.c_[Xo.ravel(), Yo.ravel()] @ self.R_mo.T + [self.mo[0], self.mo[1]]
        ii, jj, okk = g.index(Pm)
        data = np.full(len(Pm), -1, np.int8)
        kv = self.known[jj[okk], ii[okk]]
        if self.sc.get("perceive_touching_cells"):
            # the odom cell is lethal when any map cell of a person / box it overlaps is (the nearest-cell resampling
            # moves small obstacles by up to ~0.14 m on the rotated lattice; the real layer is native in odom). Only the
            # scripted obstacles: widening the walls too would narrow the passages by ~0.1 m
            dyn_seen = (self.known == 1) & dyn
            for dx, dy in ((-0.07, -0.07), (-0.07, 0.07), (0.07, -0.07), (0.07, 0.07)):
                i2, j2, ok2 = g.index(Pm + np.array([dx, dy]) @ self.R_mo.T)
                hit = np.zeros(len(Pm), bool)
                hit[ok2] = dyn_seen[j2[ok2], i2[ok2]]
                kv = np.where(hit[okk], 1, kv)
        data[okk] = np.where(kv == 1, 100, np.where(kv == 0, 0, -1))
        m = OccupancyGrid()
        m.header.frame_id, m.header.stamp = "odom", stamp
        m.info.resolution, m.info.width, m.info.height = res, N, N
        m.info.origin.position.x, m.info.origin.position.y = gx0, gy0
        m.info.origin.orientation.w = 1.0
        m.data = data.tolist()
        self.pub_grid.publish(m)

    def near_points(self, t, lethal, tall, radius=5.0, step=0.05):
        """The fine near zone as the real layer would publish it (map frame; z = height over the floor): the outline of
        every seen obstacle cell (edges towards free cells) within radius, at step and three heights (one for low
        cells), the scripted people and barriers seen, and the fine world's points (of seen cells) instead of the
        cells it covers."""
        g, res = self.g, self.g.res
        c = np.array([self.x, self.y])
        n = int(radius / res) + 1
        ci, cj = int((self.x - g.x0) / res), int((self.y - g.y0) / res)
        j0, j1, i0, i1 = max(cj - n, 0), min(cj + n + 1, g.ny), max(ci - n, 0), min(ci + n + 1, g.nx)
        seen = self.known[j0:j1, i0:i1] == 1
        stat = seen & self.static_lethal[j0:j1, i0:i1]
        dyn = seen & lethal[j0:j1, i0:i1] & ~self.static_lethal[j0:j1, i0:i1]
        out = []
        if self.fine is not None:
            F = self.fine[np.hypot(self.fine[:, 0] - c[0], self.fine[:, 1] - c[1]) <= radius]
            fi, fj, fok = g.index(F)
            F, fi, fj = F[fok], fi[fok], fj[fok]
            ins = (fi >= i0) & (fi < i1) & (fj >= j0) & (fj < j1)
            F, fi, fj = F[ins], fi[ins] - i0, fj[ins] - j0
            out.append(F[self.known[j0:j1, i0:i1][fj, fi] >= 0])
            covered = np.zeros(stat.shape, bool)
            covered[fj, fi] = True
            stat &= ~ndimage_dilate(covered)
        u = (np.arange(int(round(res / step))) + 0.5) * step
        tall_sub = self.static_tall[j0:j1, i0:i1] | dyn
        for mask in (stat, dyn):
            jj, ii = np.nonzero(mask)
            if not len(jj):
                continue
            X0, Y0 = g.x0 + (ii + i0) * res, g.y0 + (jj + j0) * res
            for dj, di, ex, ey in ((0, -1, 0.0, None), (0, 1, res, None), (-1, 0, None, 0.0), (1, 0, None, res)):
                a, b = np.clip(jj + dj, 0, mask.shape[0] - 1), np.clip(ii + di, 0, mask.shape[1] - 1)
                k = np.flatnonzero(~mask[a, b])                       # edges towards a free cell
                if not len(k):
                    continue
                if ex is not None:
                    Pxy = np.c_[np.repeat(X0[k] + ex, len(u)), (Y0[k][:, None] + u[None]).ravel()]
                else:
                    Pxy = np.c_[(X0[k][:, None] + u[None]).ravel(), np.repeat(Y0[k] + ey, len(u))]
                tl = np.repeat(tall_sub[jj[k], ii[k]], len(u))
                for h in (0.3, 0.7, 1.1):
                    out.append(np.c_[Pxy[tl], np.full(int(tl.sum()), h)])
                out.append(np.c_[Pxy[~tl], np.full(int((~tl).sum()), 0.2)])
        for pc, r in self.people(t):
            if np.hypot(pc[0] - c[0], pc[1] - c[1]) > radius + r:
                continue
            a = np.linspace(0, 2 * np.pi, max(int(2 * np.pi * r / step), 8), endpoint=False)
            for h in (0.3, 0.7, 1.1):
                out.append(np.c_[pc[0] + r * np.cos(a), pc[1] + r * np.sin(a), np.full(len(a), h)])
        for w in self.walls(t, sensed=True):
            A_, B_ = np.array(w["p0"], float), np.array(w["p1"], float)
            k = int(np.hypot(*(B_ - A_)) / step) + 1
            Pw = A_ + np.linspace(0, 1, k)[:, None] * (B_ - A_)
            Pw = Pw[np.hypot(Pw[:, 0] - c[0], Pw[:, 1] - c[1]) <= radius]
            for h in (0.3, 0.7, 1.1):
                out.append(np.c_[Pw, np.full(len(Pw), h)])
        if not out:
            return np.zeros((0, 3))
        P = np.concatenate(out)
        P = P[np.hypot(P[:, 0] - c[0], P[:, 1] - c[1]) <= radius]
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = P[:, 0] - self.x, P[:, 1] - self.y
        own = (np.abs(cy * dx + sy * dy) < HL + 0.02) & (np.abs(-sy * dx + cy * dy) < HW + 0.02)
        return P[~own]

    def truth(self, ev):
        t = self.now()
        g = self.g
        # clearance of the footprint to static obstacles (distance transform) and to people / walls
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        u, v = np.meshgrid(np.linspace(-HL, HL, 11), np.linspace(-HW, HW, 7))
        P = np.c_[self.x + c * u.ravel() - s * v.ravel(), self.y + s * u.ravel() + c * v.ravel()]
        i, j, ok = g.index(P)
        d_static = float(np.min(self.static_dist[j[ok], i[ok]])) if ok.any() else 99.0
        d_fine = None
        if self.fine is not None:
            if getattr(self, "fine_tree", None) is None:
                from scipy.spatial import cKDTree
                self.fine_tree = cKDTree(self.fine[:, :2])
            k = self.fine_tree.query_ball_point([self.x, self.y], 2.5)
            if k:                                    # informative only: the fine tiles hold clutter (module doc)
                from nav_bringup.near_cloud import profile_clearance
                d_fine = float(profile_clearance(self.fine[k], [(self.x, self.y, self.yaw)])[0])
        d_people = 99.0
        for pc, r in self.people(t):
            d_people = min(d_people, float(np.min(np.hypot(P[:, 0] - pc[0], P[:, 1] - pc[1]))) - r)
        for w in self.walls(t):
            a, b = np.array(w["p0"], float), np.array(w["p1"], float)
            dd = b - a
            tt = np.clip(((P - a) @ dd) / max(dd @ dd, 1e-9), 0, 1)
            d_people = min(d_people, float(np.min(np.hypot(*(P - (a + tt[:, None] * dd)).T))))
        xt = None
        if self.route is not None and len(self.route) > 1:
            A, B = self.route[:-1], self.route[1:]
            dd = B - A
            L2 = np.maximum((dd * dd).sum(1), 1e-12)
            q = np.array([self.x, self.y])
            tt = np.clip(((q - A) * dd).sum(1) / L2, 0, 1)
            xt = float(np.min(np.hypot(*(A + tt[:, None] * dd - q).T)))
        rec = {"t": round(t, 2), "x": round(self.x, 3), "y": round(self.y, 3), "yaw": round(self.yaw, 3),
               "v": round(self.v, 3), "w": round(self.w, 3), "d_static": round(d_static, 3),
               "d_dyn": round(d_people, 3), "xt": None if xt is None else round(xt, 3), "loc": self.status(t)}
        if d_fine is not None:
            rec["d_fine"] = round(d_fine, 3)
        if self.door_open:
            rec["doors_open"] = [bool(o) for o in self.door_open]
        self.log.append(rec)
        self.pub_truth.publish(String(data=json.dumps(rec)))

    # ------------------------------------------------------------------ mission
    def run(self):
        rospy.Timer(rospy.Duration(0.02), self.step)
        rospy.Timer(rospy.Duration(0.1), self.status_loop)
        rospy.Timer(rospy.Duration(0.4), self.perceive)
        rospy.Timer(rospy.Duration(0.1), self.truth)
        if self.interactive:
            rospy.loginfo("nav_sim: interactive mode (no goal): send routes from the GUI or the CLI")
            rospy.spin()
            return
        cl = actionlib.SimpleActionClient("/nav/route_manager/follow_route", FollowRouteAction)
        cl.wait_for_server()
        rospy.wait_for_service("/nav/route_manager/resume")
        resume = rospy.ServiceProxy("/nav/route_manager/resume", Trigger)
        rospy.sleep(float(self.sc.get("start_delay_s", 4.0)))
        gl = self.sc["goal"]
        goal = FollowRouteGoal(allow_inferred=bool(self.sc.get("allow_inferred", False)), start_from_robot=True,
                               max_speed=float(self.sc.get("max_speed", 0.0)))
        if "waypoints_map" in gl:
            goal.waypoints_map = [Point(x=float(p[0]), y=float(p[1])) for p in gl["waypoints_map"]]
        if "geojson" in gl:
            goal.route_geojson = json.dumps(gl["geojson"])
        if "edge_ids" in gl:
            goal.edge_ids = gl["edge_ids"]
        t_goal = self.now()
        cl.send_goal(goal)
        resumes = sorted(self.sc.get("resume_at", []))
        confirms = sorted(self.sc.get("door_confirm_at", []))
        cancel_at = self.sc.get("cancel_at")
        door_confirm = None
        if confirms:
            rospy.wait_for_service("/nav/route_manager/door_confirm")
            door_confirm = rospy.ServiceProxy("/nav/route_manager/door_confirm", Trigger)
        timeout = float(self.sc.get("timeout_s", 900))
        while not rospy.is_shutdown():
            if cl.wait_for_result(rospy.Duration(0.2)):
                break
            if resumes and self.now() >= resumes[0]:
                resumes.pop(0)
                r = resume()
                self.events.append((self.now(), "sim: resume -> %s %s" % (r.success, r.message)))
            for k, d in enumerate(self.sc.get("doors", [])):
                ca = d.get("confirm_after_open_s")
                if ca is None or self.door_opened_t[k] is None or d.get("_confirmed") or \
                        self.now() < self.door_opened_t[k] + float(ca) or self.now() < d.get("_next_try", 0.0):
                    continue
                if door_confirm is None:
                    rospy.wait_for_service("/nav/route_manager/door_confirm")
                    door_confirm = rospy.ServiceProxy("/nav/route_manager/door_confirm", Trigger)
                r = door_confirm()
                d["_next_try"] = self.now() + 2.0
                d["_confirmed"] = bool(r.success)
                self.events.append((self.now(), "sim: door_confirm (door %d) -> %s %s" % (k, r.success, r.message)))
            if confirms and self.now() >= confirms[0]:
                confirms.pop(0)
                r = door_confirm()
                self.events.append((self.now(), "sim: door_confirm -> %s %s" % (r.success, r.message)))
            if cancel_at is not None and self.now() >= float(cancel_at):
                cl.cancel_goal()
                cl.wait_for_result(rospy.Duration(5.0))
                self.events.append((self.now(), "sim: scripted cancel"))
                break
            if self.now() - t_goal > timeout:
                cl.cancel_goal()
                cl.wait_for_result(rospy.Duration(5.0))
                self.events.append((self.now(), "sim: timeout"))
                break
        r = cl.get_result()
        self.result = {"outcome": int(r.outcome) if r else -1, "message": r.message if r else "",
                       "distance_travelled_m": r.distance_travelled_m if r else None,
                       "duration_s": r.duration_s if r else None}
        self.write()

    def write(self):
        L = self.log
        v = np.array([q["v"] for q in L]) if L else np.zeros(1)
        ds = np.array([q["d_static"] for q in L]) if L else np.zeros(1)
        dd = np.array([q["d_dyn"] for q in L]) if L else np.zeros(1)
        xt = np.array([q["xt"] for q in L if q["xt"] is not None]) if L else np.zeros(0)
        path = sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"]) for a, b in zip(L[:-1], L[1:]))
        summ = {"scenario": self.sc.get("name"), "expect": self.sc.get("expect"), "result": self.result,
                "path_m": round(path, 1), "v_max": round(float(v.max()), 3),
                "v_limit": rospy.get_param_cached("/nav/cmd_gate/max_speed", None),
                "v_mean_moving": round(float(v[v > 0.05].mean()), 3) if (v > 0.05).any() else 0.0,
                "min_clearance_static_m": round(float(ds.min()), 3), "min_clearance_dynamic_m": round(float(dd.min()), 3),
                "collisions_static": int((ds <= 0.0).sum()), "collisions_dynamic": int((dd <= 0.0).sum()),
                "contact_speed_max": round(float(np.max(v[(ds <= 0.0) | (dd <= 0.0)])), 3)
                if ((ds <= 0.0) | (dd <= 0.0)).any() else None,
                "doors_opened_t": [None if t_ is None else round(t_, 1) for t_ in self.door_opened_t],
                "cross_track_m": {"median": round(float(np.median(xt)), 3) if len(xt) else None,
                                  "p95": round(float(np.percentile(xt, 95)), 3) if len(xt) else None,
                                  "max": round(float(xt.max()), 3) if len(xt) else None},
                "events": [(round(t, 1), e) for t, e in self.events]}
        json.dump({"summary": summ, "log": L}, open(self.out_path, "w"))
        rospy.loginfo("nav_sim: %s", json.dumps(summ)[:2000])


if __name__ == "__main__":
    rospy.init_node("nav_sim")
    s = Sim()
    s.run()
