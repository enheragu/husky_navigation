#!/bin/bash
# DEV ONLY. End-to-end replay of a Husky bag on the PC: husky_nav_replay (packets -> /ouster/points, /ouster/imu) ->
# FAST-LIO (lidar_localization/launch/fastlio.launch, nav_ws copy) [-> wheel_odom_fix + lidar_localization node],
# with a CPU monitor per node. Private master :11441 (sim time from the bag clock).
#
#   replay_eval.sh <bag dir> <out dir> <mode> [rate=1] [start=0] [duration=all] [-- extra roslaunch args for the node]
#     mode record   : FAST-LIO + tools/record_fastlio.py (compact /odometry/fastlio + scans for tools/eval_offline.py)
#     mode localize : + wheel_odom_fix + lidar_localization (launch/localization.launch) + rosbag record of its outputs;
#                     the bag's /tf, /tf_static, /gnss/fix, /joint_states, /imu/data are played too (the robot's own
#                     odom -> base_link from ekf_se_odom; the bags have no map -> odom).
# Env: IMU_FAULT="<start s> <duration s>" drops /ouster/imu to FAST-LIO in that bag-time window (relative to the
#      first message) through tools/imu_fault_relay.py (fault injection); FASTLIO_RESPAWN=true|false (default true).
# Reading > 2 GB from the dev data disk: run it as
#   flock "$NAV_HEAVY_IO_LOCK" chrt -i 0 nice -n 19 ionice -c3 replay_eval.sh ...
set -e
POS=()
while [ $# -gt 0 ] && [ "$1" != "--" ]; do POS+=("$1"); shift; done
[ "$1" = "--" ] && shift   # the rest goes to localization.launch
BAGDIR=$(readlink -f "${POS[0]}"); OUT=$(readlink -m "${POS[1]}"); MODE=${POS[2]}; RATE=${POS[3]:-1}; START=${POS[4]:-0}
DUR=${POS[5]}
case "$MODE" in record|localize) ;; *) echo "usage: $0 <bag dir> <out dir> record|localize [rate] [start] [duration]"; exit 1;; esac
[ -n "${NAV_DEV_ENV:-}" ] || . "$(dirname "$(readlink -f "$0")")/../../dev/dev_env.sh" || exit 1   # NAV_* paths
source "$NAV_ROBOSTACK_ENV"
source "$NAV_DEV_WS/devel/setup.bash"
export ROS_MASTER_URI=http://localhost:11441 OMP_NUM_THREADS=2 UMH_ICP_THREADS=${UMH_ICP_THREADS:-2}
case "$(rospack find fast_lio)" in "$NAV_DEV_WS"/*) ;; *) echo "fast_lio is not the nav_ws copy"; exit 1;; esac
TOOLS=$(rospack find lidar_localization)/tools
mkdir -p "$OUT"
if rosparam list >/dev/null 2>&1; then echo "a ROS master already answers on $ROS_MASTER_URI, aborting"; exit 1; fi
set -m
PIDS=()
wait_node() {  # wait_node <name pattern> [timeout s]: fail instead of hanging when a launch dies
  local n=0; until rosnode list 2>/dev/null | grep -q "$1"; do sleep 0.5; n=$((n + 1));
    if [ $n -gt $(( ${2:-180} * 2 )) ]; then echo "node $1 did not come up"; exit 1; fi; done; return 0; }
cleanup() { for p in "${PIDS[@]}"; do kill -INT $p 2>/dev/null || true; done; sleep 8;
            for p in "${PIDS[@]}"; do kill $p 2>/dev/null || true; done; }
trap cleanup EXIT
roscore -p 11441 > "$OUT/roscore.log" 2>&1 & PIDS+=($!)
until rosparam list >/dev/null 2>&1; do sleep 0.5; done
IMU_TOPIC=/ouster/imu
if [ -n "$IMU_FAULT" ]; then IMU_TOPIC=/ouster/imu_fastlio; fi
# FAST-LIO starts on wall time (as in husky_nav_replay/tools/fastlio_acceptance.sh); a respawned instance uses sim time
roslaunch lidar_localization fastlio.launch respawn:=${FASTLIO_RESPAWN:-true} imu_topic:=$IMU_TOPIC > "$OUT/fastlio.log" 2>&1 &
PIDS=($! "${PIDS[@]}")
wait_node laserMapping
rosparam set use_sim_time true
roslaunch husky_nav_replay ouster_replay.launch metadata:="$BAGDIR/ouster_metadata.json" backend:=sdk \
  lidar_queue:=60000 > "$OUT/replay.log" 2>&1 & PIDS=($! "${PIDS[@]}")
if [ -n "$IMU_FAULT" ]; then
  python $TOOLS/imu_fault_relay.py _out:=$IMU_TOPIC _window:="$IMU_FAULT" _mode:=${IMU_FAULT_MODE:-drop} > "$OUT/imu_fault.log" 2>&1 & PIDS=($! "${PIDS[@]}")
fi
python $TOOLS/record_fastlio.py _out:="$OUT/fastlio_rec" > "$OUT/record_fastlio.log" 2>&1 & PIDS=($! "${PIDS[@]}")
TOPICS="/ouster/lidar_packets /ouster/imu_packets"
if [ "$MODE" = localize ]; then
  roslaunch wheel_odom_fix wheel_odom_fix.launch > "$OUT/wheel_odom_fix.log" 2>&1 & PIDS=($! "${PIDS[@]}")
  roslaunch lidar_localization localization.launch imu_topic:=$IMU_TOPIC "$@" > "$OUT/localization.log" 2>&1 &
  PIDS=($! "${PIDS[@]}")
  wait_node lidar_localization
  rosbag record -O "$OUT/localization_out.bag" /localization/status /localization/pose /odometry/global \
    /localization/events /tf /odometry/fastlio /odometry/wheel_fixed /gnss/fix __name:=loc_rec \
    > "$OUT/rosbag_record.log" 2>&1 &
  PIDS=($! "${PIDS[@]}")
  wait_node loc_rec
  TOPICS="$TOPICS /tf /tf_static /gnss/fix /joint_states /imu/data"
fi
python $TOOLS/cpu_monitor.py "$OUT/cpu.json" --period 5 > "$OUT/cpu_monitor.log" 2>&1 & CPUMON=$!
PIDS=("${PIDS[@]}" $CPUMON)
wait_node os_cloud_node
wait_node record_fastlio
sleep 3
T0=$(date +%s); echo "$(date +%T) play $BAGDIR ($MODE): start $START s, duration ${DUR:-all}, rate $RATE"
rosbag play --clock -q --wait-for-subscribers --queue 20000 -r "$RATE" -s "$START" ${DUR:+-u "$DUR"} "$BAGDIR"/*.bag \
  --topics $TOPICS < /dev/null > "$OUT/play.log" 2>&1
echo "$(date +%T) play finished after $(( $(date +%s) - T0 )) s; waiting for the replay node and FAST-LIO to drain"
while timeout 30 rostopic echo -n 1 /odometry/fastlio/header/seq > /dev/null 2>&1; do sleep 1; done
sleep 5
kill -INT $CPUMON; wait $CPUMON || true
grep -h "ouster replay:" "$OUT/replay.log" | tail -1 || true
echo "$(date +%T) done: $OUT"
