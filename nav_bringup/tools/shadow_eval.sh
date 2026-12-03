#!/bin/bash
# DEV ONLY. Shadow-mode evaluation of nav_bringup on a recorded Husky bag (open loop): husky_nav_replay -> FAST-LIO ->
# wheel_odom_fix + lidar_localization (map version) -> nav_bringup (live layer, move_base_flex + TEB, route manager,
# gate in shadow mode) while tools/shadow_driver.py asks the route manager to drive the operator's recorded path chunk
# by chunk. The robot's motion is the bag's; the stack's commands go to /nav/cmd_vel_shadow (never to twist_mux).
# Private master :11451, sim time from the bag clock, CPU per node (lidar_localization/tools/cpu_monitor.py).
#
#   shadow_eval.sh <bag dir> <out dir> <session name> [rate=1] [start=0] [duration=all]
#
# Reading > 2 GB from the dev data disk: run it as
#   flock "$NAV_HEAVY_IO_LOCK" chrt -i 0 nice -n 19 ionice -c3 shadow_eval.sh ...
set -e
BAGDIR=$(readlink -f "$1"); OUT=$(readlink -m "$2"); SESSION=$3; RATE=${4:-1}; START=${5:-0}; DUR=$6
[ -n "$SESSION" ] || { echo "usage: $0 <bag dir> <out dir> <session> [rate] [start] [duration]"; exit 1; }
[ -n "${NAV_DEV_ENV:-}" ] || . "$(dirname "$(readlink -f "$0")")/../../dev/dev_env.sh" || exit 1   # NAV_* paths
MAP_ROOT=${MAP_ROOT:-$NAV_MAP_ROOT}
VERSION=${MAP_VERSION:-v0002}
PLACEDB=${PLACEDB:-$NAV_DEV_OUT/nav/db/${VERSION}_placedb.npz}
source "$NAV_ROBOSTACK_ENV"
source "$NAV_DEV_WS/devel/setup.bash"
export ROS_MASTER_URI=http://localhost:11451 OMP_NUM_THREADS=2 UMH_ICP_THREADS=2
case "$(rospack find fast_lio)" in "$NAV_DEV_WS"/*) ;; *) echo "fast_lio is not the nav_ws copy"; exit 1;; esac
LT=$(rospack find lidar_localization)/tools
NT=$(rospack find nav_bringup)/tools
mkdir -p "$OUT"
if rosparam list >/dev/null 2>&1; then echo "a ROS master already answers on $ROS_MASTER_URI, aborting"; exit 1; fi
set -m
PIDS=()
wait_node() { local n=0; until rosnode list 2>/dev/null | grep -q "$1"; do sleep 0.5; n=$((n + 1));
    if [ $n -gt $(( ${2:-180} * 2 )) ]; then echo "node $1 did not come up"; exit 1; fi; done; return 0; }
cleanup() { for p in "${PIDS[@]}"; do kill -INT -- -$p 2>/dev/null || kill -INT $p 2>/dev/null || true; done; sleep 8;
            for p in "${PIDS[@]}"; do kill -- -$p 2>/dev/null || kill $p 2>/dev/null || true; done; }
trap cleanup EXIT
roscore -p 11451 > "$OUT/roscore.log" 2>&1 & PIDS+=($!)
until rosparam list >/dev/null 2>&1; do sleep 0.5; done
roslaunch lidar_localization fastlio.launch respawn:=true > "$OUT/fastlio.log" 2>&1 & PIDS=($! "${PIDS[@]}")
wait_node laserMapping
rosparam set use_sim_time true
roslaunch husky_nav_replay ouster_replay.launch metadata:="$BAGDIR/ouster_metadata.json" backend:=sdk \
  lidar_queue:=60000 > "$OUT/replay.log" 2>&1 & PIDS=($! "${PIDS[@]}")
roslaunch wheel_odom_fix wheel_odom_fix.launch > "$OUT/wheel_odom_fix.log" 2>&1 & PIDS=($! "${PIDS[@]}")
# map -> odom future-dated by 0.5 s (lidar_localization default 0.1 s): TEB transforms the robot pose into the plan's frame
# at the pose's stamp, and FAST-LIO's latency on a loaded PC exceeds 0.1 s (TF extrapolation errors otherwise)
rosparam set /lidar_localization/transform_tolerance ${LOC_TF_TOLERANCE:-0.5}
roslaunch lidar_localization localization.launch map_root:=$MAP_ROOT map_version:=$VERSION place_db:=$PLACEDB \
  > "$OUT/localization.log" 2>&1 & PIDS=($! "${PIDS[@]}")
wait_node lidar_localization
roslaunch nav_bringup nav.launch shadow:=true map_root:=$MAP_ROOT map_version:=$VERSION > "$OUT/nav.log" 2>&1 &
PIDS=($! "${PIDS[@]}")
wait_node route_manager
wait_node live_traversability
rosbag record -O "$OUT/shadow_out.bag" --buffsize 512 /nav/cmd_vel_shadow /nav/cmd_vel_raw /nav/cmd_gate/state \
  /joy_teleop/cmd_vel /joy_teleop/joy /husky_velocity_controller/cmd_vel /odometry/dead_reckoning /odometry/wheel_fixed \
  /localization/status /localization/pose /nav/route_manager/status /nav/route_manager/events \
  /nav/route_manager/route_geojson /nav/route_manager/follow_route/feedback /nav/route_manager/follow_route/result \
  /nav/live_traversability/grid /nav/live_traversability/stats /move_base_flex/exe_path/result \
  __name:=shadow_rec > "$OUT/rosbag_record.log" 2>&1 & PIDS=($! "${PIDS[@]}")
wait_node shadow_rec
python $NT/shadow_driver.py _traj_csv:=$MAP_ROOT/$VERSION/trajectories/${SESSION}_base_link.csv \
  _out:="$OUT/driver_events.jsonl" > "$OUT/shadow_driver.log" 2>&1 & PIDS=($! "${PIDS[@]}")
python $LT/cpu_monitor.py "$OUT/cpu.json" --period 5 > "$OUT/cpu_monitor.log" 2>&1 & CPUMON=$!
PIDS=("${PIDS[@]}" $CPUMON)
wait_node os_cloud_node
sleep 3
TOPICS="/ouster/lidar_packets /ouster/imu_packets /tf /tf_static /gnss/fix /joint_states /imu/data /joy_teleop/cmd_vel"
TOPICS="$TOPICS /joy_teleop/joy /husky_velocity_controller/cmd_vel /odometry/dead_reckoning"
T0=$(date +%s); echo "$(date +%T) play $BAGDIR: start $START s, duration ${DUR:-all}, rate $RATE"
# every played topic needs a subscriber (--wait-for-subscribers): all of them are recorded or used above
rosbag play --clock -q --wait-for-subscribers --queue 20000 -r "$RATE" -s "$START" ${DUR:+-u "$DUR"} "$BAGDIR"/*.bag \
  --topics $TOPICS < /dev/null > "$OUT/play.log" 2>&1 &
PLAY=$!; PIDS=($PLAY "${PIDS[@]}")
wait $PLAY || true
echo "$(date +%T) play finished after $(( $(date +%s) - T0 )) s"
sleep 10
kill -INT $CPUMON; wait $CPUMON || true
echo "$(date +%T) done: $OUT"
