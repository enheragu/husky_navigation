#!/usr/bin/env python3
"""DEV tool (rospy): records FAST-LIO's outputs compactly for the offline localization harness (tools/eval_offline.py).

Subscribes /odometry/fastlio (camera_init -> body) and the deskewed scan /fastlio/cloud_registered (camera_init frame,
as the robot config publishes it) or /fastlio/cloud_registered_body, pairs them by stamp, moves the scan to the body
frame and stores it as int16 centimetres (+-327 m). Output folder:
  odom_NNNNN.npz   stamp (K,), t (K,3), q (K,4) [x y z w]          every /odometry/fastlio message
  scans_NNNNN.npz  stamp (K,), n (K,), xyz int16 (sum n, 3)          every paired scan (body frame, cm)
written every --chunk scans (and at shutdown), so a crash loses at most one chunk.

  rosrun lidar_localization record_fastlio.py _out:=<dir> [_cloud_topic:=<topic>] [_cloud_frame:=world]
"""
import os
import threading

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2

from map_session_logger.geometry import inv, pose_matrix, transform
from map_session_logger.pointcloud2 import cloud_to_arrays, xyz_of


class Recorder(object):
    def __init__(self):
        self.out = os.path.expanduser(rospy.get_param("~out"))
        self.chunk = int(rospy.get_param("~chunk", 600))
        self.world = rospy.get_param("~cloud_frame", "world") == "world"
        os.makedirs(self.out, exist_ok=True)
        self.lock = threading.Lock()
        self.odom = []          # (stamp, t, q)
        self.poses = {}         # stamp (ns) -> 4x4, for pairing
        self.pending = {}       # stamp (ns) -> xyz (world or body) waiting for its pose
        self.scans = []
        self.n_chunk = 0
        self.n_scans = 0
        self.n_odom = 0
        rospy.Subscriber("/odometry/fastlio", Odometry, self.on_odom, queue_size=200)
        rospy.Subscriber(rospy.get_param("~cloud_topic", "/fastlio/cloud_registered"), PointCloud2, self.on_cloud,
                         queue_size=50, buff_size=2 ** 26)
        rospy.on_shutdown(self.flush)
        rospy.Timer(rospy.Duration(30.0), lambda e: rospy.loginfo("record_fastlio: %d odometry, %d scans",
                                                                   self.n_odom, self.n_scans), oneshot=False)

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        t, qq = np.array([p.x, p.y, p.z]), np.array([q.x, q.y, q.z, q.w])
        key = msg.header.stamp.to_nsec()
        with self.lock:
            self.odom.append((msg.header.stamp.to_sec(), t, qq))
            self.n_odom += 1
            T = pose_matrix(t, qq)
            self.poses[key] = T
            if key in self.pending:
                self._add(key, T, self.pending.pop(key))
            if len(self.poses) > 400:
                for k in sorted(self.poses)[:200]:
                    del self.poses[k]

    def on_cloud(self, msg):
        xyz = xyz_of(cloud_to_arrays(msg, fields=()))
        key = msg.header.stamp.to_nsec()
        with self.lock:
            T = self.poses.get(key)
            if T is None:
                self.pending[key] = xyz
                if len(self.pending) > 50:
                    del self.pending[min(self.pending)]
            else:
                self._add(key, T, xyz)

    def _add(self, key, T_ci_body, xyz):
        if self.world:
            xyz = transform(inv(T_ci_body), xyz)
        q = np.clip(np.round(xyz * 100.0), -32767, 32767).astype(np.int16)
        self.scans.append((key * 1e-9, q))
        self.n_scans += 1
        if len(self.scans) >= self.chunk:
            self._write()

    def _write(self):
        if self.scans:
            st = np.array([s[0] for s in self.scans])
            n = np.array([len(s[1]) for s in self.scans], np.int32)
            xyz = np.concatenate([s[1] for s in self.scans])
            np.savez(os.path.join(self.out, "scans_%05d.npz" % self.n_chunk), stamp=st, n=n, xyz=xyz)
        if self.odom:
            np.savez(os.path.join(self.out, "odom_%05d.npz" % self.n_chunk), stamp=np.array([o[0] for o in self.odom]),
                     t=np.array([o[1] for o in self.odom]), q=np.array([o[2] for o in self.odom]))
        self.scans, self.odom = [], []
        self.n_chunk += 1

    def flush(self):
        with self.lock:
            self._write()
        rospy.loginfo("record_fastlio: closed (%d odometry, %d scans)", self.n_odom, self.n_scans)


if __name__ == "__main__":
    rospy.init_node("record_fastlio")
    Recorder()
    rospy.spin()
