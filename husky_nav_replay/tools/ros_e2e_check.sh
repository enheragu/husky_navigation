#!/bin/bash
# DEV ONLY. End-to-end check of the replay node through ROS (private master :11421, sim time):
#   ros_e2e_check.sh <bag dir> <work dir> [duration s=30] [backend=sdk]
# Plays the packet topics + the robot's /ouster/imu (remapped to /ouster/imu_robot), records the node's /ouster/imu,
# the robot's and the first 30 /ouster/points, then runs check_ros_output.py -> <work dir>/ros_e2e.json.
# The recorded bag (~200 MB) is deleted afterwards.
set -e
BAGDIR=$(readlink -f "$1"); OUT=$(readlink -m "$2"); DUR=${3:-30}; BACKEND=${4:-sdk}
HERE=$(dirname "$(readlink -f "$0")")
[ -n "${NAV_DEV_ENV:-}" ] || . "$(dirname "$(readlink -f "$0")")/../../dev/dev_env.sh" || exit 1   # NAV_* paths
source "$NAV_ROBOSTACK_ENV"
source "$NAV_DEV_WS/devel/setup.bash"
export ROS_MASTER_URI=http://localhost:11421 OMP_NUM_THREADS=2
mkdir -p "$OUT"
if rosparam list >/dev/null 2>&1; then echo "a ROS master already answers on $ROS_MASTER_URI, aborting"; exit 1; fi
set -m
PIDS=()
cleanup() { for p in "${PIDS[@]}"; do kill -INT $p 2>/dev/null || true; done; sleep 3;
            for p in "${PIDS[@]}"; do kill $p 2>/dev/null || true; done; }
trap cleanup EXIT
roscore -p 11421 > "$OUT/roscore.log" 2>&1 & PIDS+=($!)
until rosparam list >/dev/null 2>&1; do sleep 0.5; done
rosparam set use_sim_time true
roslaunch husky_nav_replay ouster_replay.launch metadata:="$BAGDIR/ouster_metadata.json" backend:=$BACKEND \
  > "$OUT/replay.log" 2>&1 & PIDS=($! "${PIDS[@]}")
rosbag record -O "$OUT/e2e_imu.bag" /ouster/imu /ouster/imu_robot __name:=e2e_rec_imu > "$OUT/rec_imu.log" 2>&1 &
R1=$!; PIDS=($R1 "${PIDS[@]}")
rosbag record -O "$OUT/e2e_points.bag" --limit=30 /ouster/points __name:=e2e_rec_pts > "$OUT/rec_pts.log" 2>&1 &
R2=$!; PIDS=($R2 "${PIDS[@]}")
until rosnode list 2>/dev/null | grep -q e2e_rec_pts; do sleep 0.5; done
until rosnode list 2>/dev/null | grep -q os_cloud_node; do sleep 0.5; done
sleep 2
rosbag play --clock -q --wait-for-subscribers --queue 20000 -u "$DUR" "$BAGDIR"/*.bag \
  --topics /ouster/lidar_packets /ouster/imu_packets /ouster/imu /ouster/imu:=/ouster/imu_robot < /dev/null \
  > "$OUT/play.log" 2>&1
sleep 10
kill -INT $R1 $R2 2>/dev/null; wait $R1 $R2 || true  # the points recorder may have exited (--limit)
grep -h "ouster replay:" "$OUT/replay.log" | tail -1 || true
python "$HERE/check_ros_output.py" "$OUT/e2e_imu.bag" "$OUT/ros_e2e_imu.json" > /dev/null
python "$HERE/check_ros_output.py" "$OUT/e2e_points.bag" "$OUT/ros_e2e_points.json" > /dev/null
python -c "
import json,sys
a=json.load(open('$OUT/ros_e2e_imu.json')); b=json.load(open('$OUT/ros_e2e_points.json'))
r={'imu':a['imu'],'clouds':b['clouds'],'cloud_meta_ok':b['cloud_meta_ok'],'cloud_t':b['cloud_t (first, partial scan excluded)'],
   'cloud_stamp_step_ms':b['cloud_stamp_step_ms'],'example_cloud':b['example_cloud']}
json.dump(r,open('$OUT/ros_e2e.json','w'),indent=1); print(json.dumps({k:r[k] for k in ('imu','clouds','cloud_meta_ok','cloud_t')},indent=1))"
rm -f "$OUT/e2e_points.bag" "$OUT/ros_e2e_imu.json" "$OUT/ros_e2e_points.json"
