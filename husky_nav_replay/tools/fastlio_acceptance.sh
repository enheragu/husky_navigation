#!/bin/bash
# DEV ONLY. Acceptance test of the replay: FAST-LIO on the PC, fed by husky_nav_replay instead of ouster_ros, on the
# first <duration> s of a Husky bag folder, with the robot's FAST-LIO config and launch ($NAV_ROBOT_SLAM_EVAL/config).
#   fastlio_acceptance.sh <bag dir> <out dir> [duration s=300] [rate=0.5] [backend=sdk] [mode=paced|stream]
# paced (default): the node reads the bag and waits for FAST-LIO, no scan is lost (rate unused); stream: rosbag play at
# <rate>. Duration 99999 = the whole bag.
# Private master :11421. FAST-LIO (nav_ws copy, own Log/ dir) starts on wall time, the rest on the bag clock.
# Output: <out>/fastlio_odom.bag (/Odometry + the replayed /ouster/imu); compare with compare_odometry.py. Ends with
# check_odometry.py (<out>/odom_check.json); exit 1 if the odometry is not continuous.
# Reading > 2 GB from the dev data disk: run it as
#   flock "$NAV_HEAVY_IO_LOCK" chrt -i 0 nice -n 19 ionice -c3 fastlio_acceptance.sh ...
set -e
BAGDIR=$(readlink -f "$1"); OUT=$(readlink -m "$2"); DUR=${3:-300}; RATE=${4:-0.5}; BACKEND=${5:-sdk}; MODE=${6:-paced}
case "$MODE" in paced|stream) ;; *) echo "mode must be paced or stream"; exit 1;; esac
HERE=$(dirname "$(readlink -f "$0")")
[ -n "${NAV_DEV_ENV:-}" ] || . "$(dirname "$(readlink -f "$0")")/../../dev/dev_env.sh" || exit 1   # NAV_* paths
RSE=$NAV_ROBOT_SLAM_EVAL
source "$NAV_ROBOSTACK_ENV"
source "$NAV_DEV_WS/devel/setup.bash"
export ROS_MASTER_URI=http://localhost:11421 OMP_NUM_THREADS=2 PYTHONUNBUFFERED=1  # live node logs in <out>/replay.log
case "$(rospack find fast_lio)" in "$NAV_DEV_WS"/*) ;; *) echo "fast_lio is not the nav_ws copy"; exit 1;; esac
mkdir -p "$OUT"
sed 's/${PCD_SAVE}/false/' $RSE/config/husky_os1_128.yaml > "$OUT/config.yaml"
if rosparam list >/dev/null 2>&1; then echo "a ROS master already answers on $ROS_MASTER_URI, aborting"; exit 1; fi
set -m
PIDS=()
cleanup() { for p in "${PIDS[@]}"; do kill -INT $p 2>/dev/null || true; done; sleep 5;
            for p in "${PIDS[@]}"; do kill $p 2>/dev/null || true; done; }
trap cleanup EXIT
roscore -p 11421 > "$OUT/roscore.log" 2>&1 & PIDS+=($!)
until rosparam list >/dev/null 2>&1; do sleep 0.5; done
# this copy of the robot's launch keeps FAST-LIO's own names: /Odometry, not /odometry/fastlio
roslaunch $RSE/config/fastlio.launch config:="$OUT/config.yaml" > "$OUT/fastlio.log" 2>&1 & PIDS=($! "${PIDS[@]}")
until rosnode list 2>/dev/null | grep -q laserMapping; do sleep 0.5; done
rosparam set use_sim_time true
if [ $MODE = stream ]; then
  roslaunch husky_nav_replay ouster_replay.launch metadata:="$BAGDIR/ouster_metadata.json" backend:=$BACKEND \
    lidar_queue:=60000 > "$OUT/replay.log" 2>&1 & PIDS=($! "${PIDS[@]}")
fi
rosbag record -O "$OUT/fastlio_odom.bag" /Odometry /ouster/imu __name:=acc_rec > "$OUT/record.log" 2>&1 & RR=$!
PIDS=($RR "${PIDS[@]}")
until rosnode list 2>/dev/null | grep -q acc_rec; do sleep 0.5; done
T0=$(date +%s)
if [ $MODE = stream ]; then
  until rosnode list 2>/dev/null | grep -q os_cloud_node; do sleep 0.5; done
  sleep 3
  echo "$(date +%T) play $BAGDIR: ${DUR} s at rate $RATE (backend $BACKEND)"
  rosrun husky_nav_replay play_packets.sh "$BAGDIR" "$RATE" 0 "$DUR" > "$OUT/play.log" 2>&1
else
  echo "$(date +%T) paced replay $BAGDIR: ${DUR} s (backend $BACKEND)"
  rosrun husky_nav_replay ouster_replay_node __ns:=ouster __name:=os_cloud_node _metadata:="$BAGDIR/ouster_metadata.json" \
    _backend:=$BACKEND _bag_dir:="$BAGDIR" _duration:=$DUR _ack_topic:=/Odometry > "$OUT/replay.log" 2>&1
fi
echo "$(date +%T) replay finished after $(( $(date +%s) - T0 )) s; waiting for FAST-LIO to drain"
# drained = no new /Odometry for 60 s (the bag file size is no signal: rosbag writes 768 kB chunks)
while timeout 60 rostopic echo -n 1 /Odometry/header/seq > /dev/null 2>&1; do sleep 1; done
sleep 35  # one more 30 s report of the node (packet / cloud counts)
grep -h -E "ouster replay:|paced replay done" "$OUT/replay.log" | tail -2 || true
kill -INT $RR; wait $RR || true
echo "$(date +%T) done: $OUT/fastlio_odom.bag"
python "$HERE/check_odometry.py" "$OUT/fastlio_odom.bag" --json "$OUT/odom_check.json"
