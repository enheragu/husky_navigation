#!/bin/bash
# SLAM bag: the raw data of an outing for offline odometry, localization and map development (development tool, run
# by hand on the robot as administrator; not a service). One folder per recording in $ROOT/slam_<date>_<time>, bags
# split every 5 min, plus ouster_metadata.json and robot_description.urdf. The Ouster is recorded as raw packets
# (~15 MB/s, ~55 GB/h); husky_nav_replay (docs/husky_nav_replay.md) or ouster_ros' OusterReplay + OusterCloud
# (timestamp_mode TIME_FROM_PTP_1588, metadata = ouster_metadata.json) rebuild /ouster/points from them.
# Usage: deploy/record_slam_bag.sh start | stop | status
ROOT=/media/administrator/data/rosbags
source ~/husky_noetic_ws/devel/setup.bash
TOPICS=(/ouster/lidar_packets /ouster/imu_packets /ouster/imu /ouster/ptp_guard/status
        /imu/data /imu/mag /imu/rpy
        /husky_velocity_controller/odom /joint_states /cmd_vel /husky_velocity_controller/cmd_vel_out
        /odometry/dead_reckoning /odometry/combined /odometry/gps_aided /navsat/gps_filtered
        /gnss/fix /gnss/fix_quality /gnss/ntrip_status /gnss/vel /gnss/heading /gnss/nmea_sentence /time_reference
        /tf /tf_redundant /tf_static /status /diagnostics_agg /event
        /joy_teleop/joy /joy_teleop/cmd_vel /husky_velocity_controller/cmd_vel)
# husky_navigation (< 0.1 MB/s together; a topic nobody publishes is simply absent from the bag). Not recorded on
# purpose: /fastlio/* and /nav/live_traversability/obstacles|clearing (recomputable from the packets) and
# /nav/route_manager/global_costmap (the whole map, 4.5 MB per message, already in the map version's products/costmap).
NAV_TOPICS=(/odometry/wheel_fixed /odometry/fastlio
            /localization/status /localization/pose /odometry/global /localization/events /initialpose /diagnostics
            /nav/route_manager/status /nav/route_manager/events /nav/route_manager/route_geojson /nav/route_manager/active
            /nav/route_manager/speed_limit /nav/cmd_gate/state /nav/cmd_gate/stop_latched /nav/cmd_vel_raw
            /nav/cmd_vel_dryrun /nav/cmd_vel /e_stop /map_session_logger/status
            /nav/live_traversability/grid /nav/live_traversability/stats /move_base_flex/local_costmap/costmap
            /move_base_flex/exe_path/goal /move_base_flex/exe_path/result /move_base_flex/exe_path/status
            /move_base_flex/TebLocalPlannerROS/local_plan /rosout_agg)
running() { pgrep -f "lib/rosbag/recor[d] .*-o slam" >/dev/null; }
case "${1:-}" in
start)
  running && { echo "Already recording"; exit 1; }
  D=$ROOT/slam_$(date +%Y-%m-%d_%Hh%Mm); mkdir -p "$D" && cd "$D" || exit 1
  python3 - <<'PY' || echo "WARN: Ouster metadata not saved"
import rospy
from ouster_ros.srv import GetMetadata
rospy.wait_for_service("/ouster/get_metadata", 10)
open("ouster_metadata.json", "w").write(rospy.ServiceProxy("/ouster/get_metadata", GetMetadata)().metadata)
PY
  rosparam get /robot_description > robot_description.urdf
  setsid nohup rosbag record --split --duration=5m --buffsize=2048 -o slam "${TOPICS[@]}" "${NAV_TOPICS[@]}" \
    > record.log 2>&1 < /dev/null &
  sleep 4
  running && echo "Recording in $D ($(df -h --output=avail $ROOT | tail -1 | tr -d ' ') free, ~55 GB/h)" || { echo "FAILED, see $D/record.log"; exit 1; }
  ;;
stop)
  running || { echo "Not recording"; exit 0; }
  pkill -INT -f "lib/rosbag/recor[d] .*-o slam"
  for i in $(seq 30); do running || break; sleep 1; done
  running && echo "Still running after 30 s" || echo "Stopped"
  D=$(ls -dt $ROOT/slam_* | head -1); ls -la "$D"; du -sh "$D"
  ;;
status)
  if running; then D=$(ls -dt $ROOT/slam_* | head -1); echo "Recording in $D: $(du -sh "$D" | cut -f1), $(ls "$D"/*.bag* | wc -l) files"; else echo "Not recording"; fi
  ;;
*) echo "Usage: $0 start | stop | status"; exit 1 ;;
esac
