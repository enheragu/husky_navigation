#!/usr/bin/env python3
"""Rebuild the EKF inputs of an outing as a small bag from the small.npz extract (no read of the 30 GB bag).

  make_ekf_inputs.py <small.npz> <out.bag> [--t0 S --t1 S]

Topics (frames and covariances as recorded on the robot, 2026-11-30, see docs/wheel_odom_fix.md):
  /joint_states                     names FL, FR, RL, RR; position + velocity (header stamp = record time)
  /imu/data                         UM7, frame imu_link, header stamp as recorded, covariances of the um7 driver
  /ouster/imu                       frame os_imu, header stamp as recorded, ouster_ros 0.5.2 covariances
  /husky_velocity_controller/odom   pose + vx, wz (header stamp = record time), husky_control covariances
Approximation: /joint_states and the controller odom carry their record time as header stamp (the extract has no
header stamps for them; latency on the robot is a few ms). Needs the RoboStack noetic env (rosbag + messages).
"""
import argparse

import numpy as np
import rosbag
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState

JOINTS = ["front_left_wheel", "front_right_wheel", "rear_left_wheel", "rear_right_wheel"]
UM7_COV = dict(o=(0.002741552146694444, 0.002741552146694444, 0.007615422629706791), g=1.0966208586777776e-06,
               a=0.0015387262937311438)
OS_COV = dict(g=6e-4, a=0.01)
ODOM_POSE_COV = (0.001, 0.001, 0.001, 0.001, 0.001, 0.03)
ODOM_TWIST_COV = (0.001, 0.001, 0.001, 0.001, 0.001, 0.03)


def diag3(v):
    v = v if isinstance(v, tuple) else (v, v, v)
    return [v[0], 0, 0, 0, v[1], 0, 0, 0, v[2]]


def diag6(v):
    c = [0.0] * 36
    for i, x in enumerate(v):
        c[i * 7] = x
    return c


def imu_msg(r, frame, ocov, gcov, acov, with_orientation):
    m = Imu()
    m.header.stamp = rospy.Time.from_sec(r[1])
    m.header.frame_id = frame
    m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = r[2:5]
    m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = r[5:8]
    if with_orientation:
        m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w = r[8:12]
        m.orientation_covariance = diag3(ocov)
    else:
        m.orientation_covariance = [-1.0] * 9
    m.angular_velocity_covariance = diag3(gcov)
    m.linear_acceleration_covariance = diag3(acov)
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("npz")
    ap.add_argument("out")
    ap.add_argument("--t0", type=float, default=0.0, help="relative start s")
    ap.add_argument("--t1", type=float, default=1e12, help="relative end s")
    a = ap.parse_args()
    d = np.load(a.npz, allow_pickle=True)
    js, um7, os_imu, odom = d["joint_states"], d["imu__data"], d["ouster__imu"], d["husky_velocity_controller__odom"]
    t_ref = js[0, 0]
    keep = lambda t: a.t0 <= t - t_ref <= a.t1  # noqa: E731
    ev = []
    for r in js:
        if keep(r[0]):
            m = JointState()
            m.header.stamp = rospy.Time.from_sec(r[0])
            m.name = JOINTS
            m.position = list(r[1:5])
            m.velocity = list(r[5:9])
            m.effort = [0.0] * 4
            ev.append((r[0], "/joint_states", m))
    for r in um7:
        if keep(r[0]):
            ev.append((r[0], "/imu/data", imu_msg(r, "imu_link", UM7_COV["o"], UM7_COV["g"], UM7_COV["a"], True)))
    for r in os_imu:
        if keep(r[0]):
            ev.append((r[0], "/ouster/imu", imu_msg(r, "os_imu", -1, OS_COV["g"], OS_COV["a"], False)))
    for r in odom:
        if keep(r[0]):
            m = Odometry()
            m.header.stamp = rospy.Time.from_sec(r[0])
            m.header.frame_id, m.child_frame_id = "odom", "base_link"
            m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = r[1:4]
            (m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z,
             m.pose.pose.orientation.w) = r[4:8]
            m.twist.twist.linear.x, m.twist.twist.angular.z = r[8], r[9]
            m.pose.covariance = diag6(ODOM_POSE_COV)
            m.twist.covariance = diag6(ODOM_TWIST_COV)
            ev.append((r[0], "/husky_velocity_controller/odom", m))
    ev.sort(key=lambda e: e[0])
    with rosbag.Bag(a.out, "w", compression="lz4") as b:
        for t, top, m in ev:
            b.write(top, m, rospy.Time.from_sec(t))
    print("%d messages, %.0f s -> %s" % (len(ev), ev[-1][0] - ev[0][0], a.out))


if __name__ == "__main__":
    main()
