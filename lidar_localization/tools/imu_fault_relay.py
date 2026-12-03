#!/usr/bin/env python3
"""DEV tool (fault injection): relays /ouster/imu to ~out (FAST-LIO's IMU topic) except inside a time window, to make
FAST-LIO fail on purpose during a replay (tools/replay_eval.sh with IMU_FAULT="<start s> <duration s>").

  imu_fault_relay.py _out:=/ouster/imu_fastlio _window:="<start s> <duration s>" [_mode:=drop|bias]
  window start is relative to the first IMU message seen; mode drop removes the messages, mode bias adds
  ~bias_acc m/s^2 to x / y and ~bias_gyro rad/s to z (FAST-LIO then drifts instead of waiting)."""
import rospy
from sensor_msgs.msg import Imu


class Relay(object):
    def __init__(self):
        w = str(rospy.get_param("~window", "0 0")).split()
        self.start, self.dur = float(w[0]), float(w[1])
        self.mode = rospy.get_param("~mode", "drop")
        self.bias_acc = float(rospy.get_param("~bias_acc", 3.0))
        self.bias_gyro = float(rospy.get_param("~bias_gyro", 0.5))
        self.pub = rospy.Publisher(rospy.get_param("~out", "/ouster/imu_fastlio"), Imu, queue_size=200)
        self.t0 = None
        self.n_in = self.n_out = 0
        rospy.Subscriber("/ouster/imu", Imu, self.cb, queue_size=400)

    def cb(self, m):
        t = m.header.stamp.to_sec()
        if self.t0 is None:
            self.t0 = t
        self.n_in += 1
        inside = self.start <= t - self.t0 < self.start + self.dur
        if inside and self.n_in % 100 == 0:
            rospy.logwarn("imu_fault_relay: fault active (%s) at %.1f s", self.mode, t - self.t0)
        if inside and self.mode == "drop":
            return
        if inside and self.mode == "bias":
            m.linear_acceleration.x += self.bias_acc
            m.linear_acceleration.y += self.bias_acc
            m.angular_velocity.z += self.bias_gyro
        self.pub.publish(m)
        self.n_out += 1


if __name__ == "__main__":
    rospy.init_node("imu_fault_relay")
    Relay()
    rospy.spin()
