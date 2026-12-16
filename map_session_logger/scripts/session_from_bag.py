#!/usr/bin/env python3
"""Offline session generator (no ROS): one sequential pass over a Husky bag folder (or one .bag file, or one zipped
bag such as the lab's public datasets, read in place without extracting it) -> one map_session/1 session per
trajectory, in the same format the robot node writes.

  session_from_bag.py <bag dir|bag file|bag zip> --out-root <dir> --traj kiss=tum:<kiss_poses_tum.txt>[:<offset s>|auto]
                      [--traj fastlio=odom_bag:<fastlio_odom.bag>[:<offset s>]] [--start S] [--duration S]

Trajectories: `tum` = KISS-ICP TUM file of os_sensor (offset `auto` = +(w-1)/w/fps for husky_kiss.py on packet bags:
KISS poses are end-of-scan poses stamped with the first column time; kiss_icp_pipeline on a PointCloud2 bag stamps
them with the record time = the scan end with `--cloud-time-base bag`: offset 0); `odom_bag` = nav_msgs/Odometry
(/odometry/fastlio, FAST-LIO body = os_imu), converted to os_sensor with the metadata's imu_to_sensor_transform (default
offset 0: the pose refers to its own stamp, measured against the Ouster gyro on 2026-12-07).
LiDAR input: /ouster/lidar_packets (+ ouster_metadata.json) if recorded, else the PointCloud2 /ouster/points (per-point
`t`; --cloud-time-base). Other messages: IMU (gravity; /ouster/imu, else /imu/data), /gnss/fix (covariance kept),
wheel odometry (if present). Extrinsics: robot_description.urdf of the bag folder (or --urdf) + overrides.
Heavy (reads the whole bag): run it as
  flock "$NAV_HEAVY_IO_LOCK" chrt -i 0 nice -n 19 ionice -c3 python session_from_bag.py ...
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "src"))
os.environ.setdefault("OMP_NUM_THREADS", "2")

import yaml  # noqa: E402

from map_session_logger.offline import (TrajectorySource, generate_sessions, imu_to_sensor_from_metadata,  # noqa: E402
                                        kiss_time_offset)

FASTLIO_DEFAULT_OFFSET = 0.0


def parse_traj(spec, meta_text):
    name, rest = spec.split("=", 1)
    parts = rest.split(":")
    kind, path = parts[0], parts[1]
    off = parts[2] if len(parts) > 2 else "auto"
    max_time = float(parts[3]) if len(parts) > 3 else None
    if kind == "tum":
        offset = kiss_time_offset() if off == "auto" else float(off)
        return TrajectorySource(name, "tum", path, offset, max_time=max_time)
    if kind == "odom_bag":
        if meta_text is None:
            raise SystemExit("odom_bag trajectories need ouster_metadata.json (imu_to_sensor_transform)")
        offset = FASTLIO_DEFAULT_OFFSET if off == "auto" else float(off)
        return TrajectorySource(name, "odom_bag", path, offset, T_body_scan=imu_to_sensor_from_metadata(meta_text),
                                max_time=max_time)
    raise SystemExit("unknown trajectory kind: %s" % kind)


def floats(n):
    def parse(s):
        v = [float(x) for x in s.replace(",", " ").split()]
        if len(v) != n:
            raise argparse.ArgumentTypeError("expected %d numbers" % n)
        return v
    return parse


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag_dir", help="folder with the (split) bags, one .bag file or one zipped bag")
    ap.add_argument("--out-root", required=True)
    ap.add_argument("--traj", action="append", required=True,
                    help="name=kind:path[:offset_s|auto[:max_stamp]] (kind tum|odom_bag); repeat for several sessions")
    ap.add_argument("--name", action="append", help="session folder name per --traj (default <robot>_<bag>_<traj name>)")
    ap.add_argument("--robot", default="husky_a200")
    ap.add_argument("--start", type=float, default=None, help="seconds from the bag start")
    ap.add_argument("--duration", type=float, default=None)
    ap.add_argument("--config", help="YAML with recorder parameters (see config/logger.yaml, key 'recorder')")
    ap.add_argument("--lidar-topic", help="default /ouster/lidar_packets if recorded, else /ouster/points")
    ap.add_argument("--imu-topic", help="default /ouster/imu if recorded, else /imu/data")
    ap.add_argument("--gnss-topic", default="/gnss/fix")
    ap.add_argument("--wheel-topic", default="/odometry/wheel_fixed")
    ap.add_argument("--cloud-time-base", default="auto", choices=("auto", "header", "bag"),
                    help="PointCloud2 input: scan end = header stamp + max(t) or the bag record time (unsynced LiDAR "
                         "clock); auto: 'bag' if they differ by > 0.5 s")
    ap.add_argument("--urdf", help="URDF for the extrinsics (default <bag dir>/robot_description.urdf)")
    ap.add_argument("--antenna-in-base", type=floats(3), help="'x,y,z' GNSS antenna in base_link (overrides the URDF)")
    ap.add_argument("--T-base-scan", type=floats(7), help="'x,y,z,qx,qy,qz,qw' scan frame in base_link (overrides the URDF)")
    ap.add_argument("--imu-rotation", type=floats(4), help="'qx,qy,qz,qw' IMU axes in the scan frame (overrides URDF/metadata)")
    ap.add_argument("--extrinsics-note", help="free text stored with the extrinsics (e.g. where an assumption comes from)")
    ap.add_argument("--surface", action="store_true",
                    help="write the close-range surface stream (recorder surface.enable; see docs/map_session_logger.md)")
    ap.add_argument("--fine", action="store_true",
                    help="keep fine voxels of the close points in fine-map zones (recorder fine.enable): keyframes "
                         "under a ceiling, and those inside --fine-zones")
    ap.add_argument("--fine-zones", help="zones YAML in the map frame (umh_map_builder products/zones.yaml)")
    ap.add_argument("--zones-map-traj", action="append", default=[],
                    help="<traj name>=<map-frame TUM of the same run (a map version's trajectories/<session>.tum)>: "
                         "aligns that trajectory's odometry frame with the zones")
    a = ap.parse_args()
    folder = a.bag_dir if os.path.isdir(a.bag_dir) else os.path.dirname(os.path.abspath(a.bag_dir))
    meta_path = os.path.join(folder, "ouster_metadata.json")
    meta_text = open(meta_path).read() if os.path.exists(meta_path) else None
    cfg = None
    if a.config:
        with open(a.config) as f:
            c = yaml.safe_load(f)
        cfg = c.get("recorder", c)
    sources = [parse_traj(s, meta_text) for s in a.traj]
    if a.surface or a.fine:
        cfg = dict(cfg or {})
        if a.surface:
            cfg["surface"] = dict(cfg.get("surface") or {}, enable=True)
        if a.fine:
            cfg["fine"] = dict(cfg.get("fine") or {}, enable=True)
    zone_tests = None
    if a.fine_zones:
        from map_session_logger.zones import OdomToMap, ZoneSet, zone_test
        zs = ZoneSet.load(a.fine_zones)
        maps = dict(s.split("=", 1) for s in a.zones_map_traj)
        zone_tests = [zone_test(zs, OdomToMap(maps[src.name], src.traj)) if src.name in maps else None
                      for src in sources]
    os.makedirs(a.out_root, exist_ok=True)
    generate_sessions(a.bag_dir, sources, a.out_root, robot=a.robot, cfg=cfg, start_s=a.start, duration_s=a.duration,
                      names=a.name, lidar_topic=a.lidar_topic, imu_topic=a.imu_topic, gnss_topic=a.gnss_topic,
                      wheel_topic=a.wheel_topic, urdf_path=a.urdf, antenna_in_base=a.antenna_in_base,
                      T_base_scan=a.T_base_scan, imu_quat=a.imu_rotation, cloud_time_base=a.cloud_time_base,
                      extrinsics_note=a.extrinsics_note, zone_tests=zone_tests)


if __name__ == "__main__":
    main()
