"""nav_msgs/Odometry recorded in a ROS1 bag: the only reader of the repository, and the names it accepts.

Bags are never rewritten, so a topic that was renamed is read under any of its names. Needs numpy; rosbags only to
read (no ROS).
"""
from pathlib import Path

import numpy as np

FASTLIO = "/odometry/fastlio"           # FAST-LIO, camera_init -> body (os_imu)
GLOBAL = "/odometry/global"             # lidar_localization, the robot in the UMH map (map -> base_link)
FORMER_NAMES = {FASTLIO: ("/Odometry",), GLOBAL: ("/localization/odometry",)}      # until 2026-12


def recorded_names(topic):
    """Names a topic may have in a bag, the current one first."""
    return (topic,) + FORMER_NAMES.get(topic, ())


def read_odometry(path, topic=FASTLIO):
    """(stamps (N,) s, stamps (N,) int64 ns, poses (N, 7) x y z qx qy qz qw, name of the topic in the bag).

    IOError if the bag has the topic under none of its names."""
    from rosbags.highlevel import AnyReader
    ns, tq = [], []
    with AnyReader([Path(path)]) as r:
        present = {c.topic for c in r.connections}
        name = next((n for n in recorded_names(topic) if n in present), None)
        if name is None:
            raise IOError("no %s in %s" % (" or ".join(recorded_names(topic)), path))
        for c, _, raw in r.messages(connections=[c for c in r.connections if c.topic == name]):
            m = r.deserialize(raw, c.msgtype)
            p, q = m.pose.pose.position, m.pose.pose.orientation
            ns.append(m.header.stamp.sec * 1000000000 + m.header.stamp.nanosec)
            tq.append((p.x, p.y, p.z, q.x, q.y, q.z, q.w))
    ns = np.array(ns, dtype=np.int64)
    return ns // 1000000000 + (ns % 1000000000) * 1e-9, ns, np.array(tq, dtype=float).reshape(-1, 7), name
