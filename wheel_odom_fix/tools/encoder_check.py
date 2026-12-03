#!/usr/bin/env python3
"""Left-encoder fault check on /joint_states: per window, wheel POSITION advance vs the integral of the wheel VELOCITY
for each side (wheel_odom_fix.core.encoder_windows). The fault (husky_base, seen from 2026-03): after 7-13 min of
driving at >= ~0.85 m/s the left position stops advancing while its velocity stays right -> left ratio << 1, frozen > 0.

  encoder_check.py [--window 10] [--csv out.csv]          live (rospy), one line per window; Ctrl-C prints a summary
  encoder_check.py --bag a.bag [b.bag ...] [--window 60]  the same from recorded bags (rosbag API)

Columns: time since start, mean speed per side (m/s, wheel radius 0.1651), ratio position / velocity per side,
frozen samples per side (position unchanged while |velocity| > 2 rad/s), FAULT when the left side drifts.
Python 3.8+, ROS1 (rospy / rosbag) only for the input."""
import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
from wheel_odom_fix.core import Config, encoder_windows  # noqa: E402

CFG = Config()
HEADER = "   t[s]   vL m/s  vR m/s   ratioL  ratioR   frozenL frozenR"


def side_values(msg):
    """(pos_left, pos_right, vel_left, vel_right): mean over the side's joints, or None if one is missing."""
    idx = {n: i for i, n in enumerate(msg.name)}
    try:
        L = [idx[j] for j in CFG.left_joints]
        R = [idx[j] for j in CFG.right_joints]
    except KeyError:
        return None
    m = lambda a, ii: sum(a[i] for i in ii) / len(ii)  # noqa: E731
    return m(msg.position, L), m(msg.position, R), m(msg.velocity, L), m(msg.velocity, R)


def fmt(w, t0):
    r = CFG.wheel_radius
    rat = ["%7.3f" % x if x is not None else "      -" for x in w["ratio"]]
    fault = w["ratio"][0] is not None and (w["ratio"][0] < 0.9 or w["frozen"][0] > 0.05 * w["n"])
    return "%7.0f  %6.2f  %6.2f  %s %s  %7d %7d%s" % (w["t0"] - t0, w["vel"][0] * r, w["vel"][1] * r, rat[0], rat[1],
                                                     w["frozen"][0], w["frozen"][1], "   FAULT (left)" if fault else "")


def csv_row(w):
    return ",".join(str(x) for x in [round(w["t0"], 3), round(w["t1"], 3), w["n"]] + [round(v, 4) for v in w["vel"]] +
                    [round(v, 4) for v in w["dpos"]] + [round(v, 4) for v in w["ivel"]] +
                    ["" if v is None else round(v, 4) for v in w["ratio"]] + w["frozen"])


def from_bags(paths, window):
    import rosbag
    S = []
    for p in paths:
        with rosbag.Bag(p) as b:
            for _, msg, _ in b.read_messages(topics=["/joint_states"]):
                v = side_values(msg)
                if v is not None:
                    S.append((msg.header.stamp.to_sec(),) + v)
    S.sort(key=lambda s: s[0])
    return encoder_windows(S, window)


def live(window, csv):
    import rospy
    from sensor_msgs.msg import JointState
    rospy.init_node("encoder_check", anonymous=True)
    buf, done, state = [], [], {"t0": None}
    out = open(csv, "w") if csv else None
    if out:
        out.write("t0,t1,n,vel_l,vel_r,dpos_l,dpos_r,ivel_l,ivel_r,ratio_l,ratio_r,frozen_l,frozen_r\n")

    def cb(msg):
        v = side_values(msg)
        if v is not None:
            buf.append((msg.header.stamp.to_sec(),) + v)

    rospy.Subscriber("/joint_states", JointState, cb, queue_size=200)
    print(HEADER, flush=True)
    rate = rospy.Rate(2.0)
    while not rospy.is_shutdown():
        rate.sleep()
        if len(buf) < 2 or buf[-1][0] - buf[0][0] < window:
            continue
        S = list(buf)
        del buf[:len(S) - 1]                      # the last sample starts the next window
        for w in encoder_windows(S, float("inf")):          # the whole buffer is one window
            if state["t0"] is None:
                state["t0"] = w["t0"]
            done.append(w)
            print(fmt(w, state["t0"]), flush=True)
            if out:
                out.write(csv_row(w) + "\n")
                out.flush()
    return done


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--bag", nargs="+")
    ap.add_argument("--window", type=float, default=None, help="s (default 10 live, 60 from bags)")
    ap.add_argument("--csv")
    a = ap.parse_args()
    if a.bag:
        W = from_bags(a.bag, a.window or 60.0)
        print(HEADER)
        for w in W:
            print(fmt(w, W[0]["t0"]))
        if a.csv:
            with open(a.csv, "w") as f:
                f.write("t0,t1,n,vel_l,vel_r,dpos_l,dpos_r,ivel_l,ivel_r,ratio_l,ratio_r,frozen_l,frozen_r\n")
                f.writelines(csv_row(w) + "\n" for w in W)
    else:
        W = live(a.window or 10.0, a.csv)
    bad = [w for w in W if w["ratio"][0] is not None and (w["ratio"][0] < 0.9 or w["frozen"][0] > 0.05 * w["n"])]
    if W:
        print("windows %d, left fault in %d (first at +%.0f s)" % (len(W), len(bad), bad[0]["t0"] - W[0]["t0"])
              if bad else "windows %d, no left fault" % len(W))


if __name__ == "__main__":
    main()
