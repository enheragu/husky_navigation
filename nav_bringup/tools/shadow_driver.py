#!/usr/bin/env python3
"""DEV tool (rospy): shadow-mode missions for a bag replay. The operator drove the robot; this node asks the route
manager to drive the same way, chunk by chunk, like a user marking waypoints on the map: from the current bag time,
the next --chunk_m metres of the session's corrected trajectory (map version's trajectories/<session>_base_link.csv,
stamps = bag time) become lat/lon waypoints every --wp_step_m, sent as a FollowRoute goal. A chunk ends when the
mission ends or the operator leaves the planned route (cross-track > ~max_xt_m for ~max_xt_s); then the next one.
Each plan is first timed through ~plan_route. Writes one JSON line per event to ~out.

  rosrun nav_bringup shadow_driver.py _traj_csv:=<csv> _out:=<events.jsonl> [_chunk_m:=150] [_wp_step_m:=20]
"""
import csv
import json
import time

import actionlib
import numpy as np
import rospy
from diagnostic_msgs.msg import DiagnosticStatus

from nav_bringup.msg import FollowRouteAction, FollowRouteGoal
from nav_bringup.srv import PlanRoute, PlanRouteRequest


class Driver(object):
    def __init__(self):
        gp = rospy.get_param
        rows = list(csv.DictReader(open(gp("~traj_csv"))))
        self.T = np.array([[float(r["stamp"]), float(r["x"]), float(r["y"]), float(r["lat"]), float(r["lon"])]
                           for r in rows])
        d = np.r_[0, np.cumsum(np.hypot(np.diff(self.T[:, 1]), np.diff(self.T[:, 2])))]
        self.s = d
        self.out = open(gp("~out"), "a")
        self.chunk = float(gp("~chunk_m", 150.0))
        self.step = float(gp("~wp_step_m", 20.0))
        self.min_chunk = float(gp("~min_chunk_m", 15.0))
        self.max_xt = float(gp("~max_xt_m", 5.0))
        self.max_xt_s = float(gp("~max_xt_s", 8.0))
        self.allow_inferred = bool(gp("~allow_inferred", False))
        self.status = None
        rospy.Subscriber("/localization/status", DiagnosticStatus, self.on_status, queue_size=2)
        ns = gp("~route_manager", "/nav/route_manager")
        self.client = actionlib.SimpleActionClient(ns + "/follow_route", FollowRouteAction)
        rospy.wait_for_service(ns + "/plan_route")
        self.plan = rospy.ServiceProxy(ns + "/plan_route", PlanRoute)
        self.client.wait_for_server()
        self.fb = None

    def on_status(self, m):
        self.status = m.message.strip()

    def log(self, **kw):
        kw["t"] = rospy.get_time()
        self.out.write(json.dumps(kw) + "\n")
        self.out.flush()

    def waypoints(self, t):
        k = int(np.searchsorted(self.T[:, 0], t))
        if k >= len(self.T) - 1:
            return None
        s0 = self.s[k]
        end = int(np.searchsorted(self.s, s0 + self.chunk))
        end = min(end, len(self.T) - 1)
        if self.s[end] - s0 < self.min_chunk:
            return None
        targets = np.arange(s0 + self.step, self.s[end], self.step)
        idx = sorted(set([int(np.searchsorted(self.s, q)) for q in targets] + [end]))
        return [i for i in idx if i > k]

    def on_fb(self, fb):
        self.fb = fb

    def run(self):
        rate = rospy.Rate(2.0)
        while not rospy.is_shutdown():
            if self.status != "OK":
                rate.sleep()
                continue
            t = rospy.get_time()
            idx = self.waypoints(t)
            if idx is None:
                if t > self.T[-1, 0]:
                    self.log(event="trajectory_end")
                    return
                rate.sleep()
                continue
            req = PlanRouteRequest(waypoints_lat=list(self.T[idx, 3]), waypoints_lon=list(self.T[idx, 4]),
                                   allow_inferred=self.allow_inferred, start_from_robot=True)
            tic = time.time()
            res = self.plan(req)
            dt = time.time() - tic
            self.log(event="plan", ok=res.ok, msg=res.message, wall_s=round(dt, 3), length_m=res.length_m,
                     n_wp=len(idx), edges=list(res.edge_ids), route_geojson=res.route_geojson if res.ok else "")
            if not res.ok:
                # skip ahead: try again from a later point of the trajectory
                rospy.sleep(5.0)
                continue
            goal = FollowRouteGoal(waypoints_lat=list(self.T[idx, 3]), waypoints_lon=list(self.T[idx, 4]),
                                   allow_inferred=self.allow_inferred, start_from_robot=True)
            self.fb = None
            self.client.send_goal(goal, feedback_cb=self.on_fb)
            self.log(event="goal", n_wp=len(idx), t_end=float(self.T[idx[-1], 0]))
            xt_since = None
            while not rospy.is_shutdown():
                if self.client.wait_for_result(rospy.Duration(0.5)):
                    r = self.client.get_result()
                    self.log(event="result", outcome=int(r.outcome) if r else -1, msg=r.message if r else "",
                             travelled=r.distance_travelled_m if r else 0)
                    break
                fb = self.fb
                if fb is not None:
                    if fb.cross_track_m > self.max_xt:
                        xt_since = xt_since or rospy.get_time()
                        if rospy.get_time() - xt_since > self.max_xt_s:
                            self.client.cancel_goal()
                            self.log(event="diverged", progress=fb.progress_m, xt=fb.cross_track_m)
                            self.client.wait_for_result(rospy.Duration(5.0))
                            break
                    else:
                        xt_since = None
                if rospy.get_time() > self.T[idx[-1], 0] + 60.0:
                    self.client.cancel_goal()
                    self.log(event="timeout", progress=fb.progress_m if fb else None)
                    self.client.wait_for_result(rospy.Duration(5.0))
                    break


if __name__ == "__main__":
    rospy.init_node("shadow_driver")
    Driver().run()
