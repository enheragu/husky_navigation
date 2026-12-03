#!/usr/bin/env python3
"""End-to-end check of the replay node through ROS serialization.

  check_ros_output.py <recorded.bag> <out.json>

<recorded.bag> holds the node's /ouster/imu and /ouster/points plus the robot's recorded /ouster/imu replayed as
/ouster/imu_robot (see docs/husky_nav_replay.md). Checks every IMU message field by field against the robot's
message with the same stamp, and the PointCloud2 metadata (frame, size, fields, steps, density), the 100 ms stamp
spacing and per-point t of the clouds. Needs rosbags + numpy.
"""
import json
import sys
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader

EXPECT_FIELDS = [("x", 0, 7, 1), ("y", 4, 7, 1), ("z", 8, 7, 1), ("intensity", 16, 7, 1), ("t", 20, 6, 1),
                 ("reflectivity", 24, 4, 1), ("ring", 26, 2, 1), ("ambient", 28, 4, 1), ("range", 32, 6, 1)]


def ns(h):
    return h.stamp.sec * 1000000000 + h.stamp.nanosec


def imu_tuple(m):
    return (m.header.frame_id, m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w,
            tuple(m.orientation_covariance), m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z,
            tuple(m.angular_velocity_covariance), m.linear_acceleration.x, m.linear_acceleration.y,
            m.linear_acceleration.z, tuple(m.linear_acceleration_covariance))


def main():
    bag, out = sys.argv[1], sys.argv[2]
    mine, robot, clouds = {}, {}, []
    with AnyReader([Path(bag)]) as r:
        for c, _t, raw in r.messages():
            m = r.deserialize(raw, c.msgtype)
            if c.topic == "/ouster/imu":
                mine[ns(m.header)] = imu_tuple(m)
            elif c.topic == "/ouster/imu_robot":
                robot[ns(m.header)] = imu_tuple(m)
            elif c.topic == "/ouster/points":
                d = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, m.point_step)
                t = d[0, :, 20:24].copy().view("<u4").reshape(-1)
                clouds.append({"stamp": ns(m.header), "frame": m.header.frame_id, "w": m.width, "h": m.height,
                               "point_step": m.point_step, "row_step": m.row_step, "is_dense": bool(m.is_dense),
                               "bigendian": bool(m.is_bigendian),
                               "fields": [(f.name, f.offset, f.datatype, f.count) for f in m.fields],
                               "t0": int(t[0]), "tmax": int(t.max()),
                               "t_monotonic": bool(np.all(np.diff(t.astype(np.int64)) >= 0))})
    common = sorted(set(mine) & set(robot))
    equal = sum(1 for k in common if mine[k] == robot[k])
    st = np.array([c["stamp"] for c in clouds], dtype=np.int64)
    res = {
        "imu": {"node": len(mine), "robot": len(robot), "common_stamps": len(common), "identical_messages": equal},
        "clouds": len(clouds),
        "cloud_meta_ok": all(c["frame"] == "os_sensor" and c["w"] == 1024 and c["h"] == 128 and c["point_step"] == 48
                             and c["row_step"] == 48 * 1024 and c["is_dense"] and not c["bigendian"]
                             and c["fields"] == [tuple(f) for f in EXPECT_FIELDS] for c in clouds),
        "cloud_t (first, partial scan excluded)": {"t0_zero": all(c["t0"] == 0 for c in clouds[1:]),
                    "tmax_ms": [min(c["tmax"] for c in clouds[1:]) / 1e6, max(c["tmax"] for c in clouds[1:]) / 1e6],
                    "monotonic": all(c["t_monotonic"] for c in clouds[1:])} if clouds else None,
        "cloud_stamp_step_ms": [float(x) for x in np.diff(st) / 1e6] if len(st) > 1 else [],
        "example_cloud": clouds[1] if len(clouds) > 1 else None,
    }
    with open(out, "w") as f:
        json.dump(res, f, indent=1)
    print(json.dumps({k: v for k, v in res.items() if k != "example_cloud"}, indent=1))


if __name__ == "__main__":
    main()
