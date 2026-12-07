#!/bin/bash
# Offline ekf_se_odom comparison on the PC (private ROS master :11421, sim time). Usage:
#   ekf_compare.sh <inputs.bag from make_ekf_inputs.py> <out dir> [rate=4]
# Compares husky_manager's config with the one before the encoder fix (v1.0.2). Records both outputs and
# /odometry/wheel_fixed to <out>/ekf_outputs.bag; evaluate with
#   eval_offline.py ... --extra "label=<out>/ekf_outputs.bag:/ekf_current/odometry" ...
set -e
IN=$(readlink -f "$1"); OUT=$(readlink -m "$2"); RATE=${3:-4}
[ -n "${NAV_DEV_ENV:-}" ] || . "$(dirname "$(readlink -f "$0")")/../../dev/dev_env.sh" || exit 1   # NAV_* paths
source "$NAV_ROBOSTACK_ENV"
source "$NAV_DEV_WS/devel/setup.bash"
export ROS_MASTER_URI=http://localhost:11421 OMP_NUM_THREADS=2
mkdir -p "$OUT"
if rosparam list >/dev/null 2>&1; then echo "a ROS master already answers on $ROS_MASTER_URI, aborting"; exit 1; fi
set -m
roscore -p 11421 > "$OUT/roscore.log" 2>&1 & RC=$!
until rosparam list >/dev/null 2>&1; do sleep 0.5; done
git -C "$NAV_HUSKY_MANAGER" show v1.0.2:config/localization1.yaml > "$OUT/localization1_v1.0.2.yaml"
roslaunch wheel_odom_fix ekf_compare.launch before:="$OUT/localization1_v1.0.2.yaml" > "$OUT/launch.log" 2>&1 & RL=$!
sleep 8
rosbag record -O "$OUT/ekf_outputs.bag" /ekf_before/odometry /ekf_current/odometry /odometry/wheel_fixed \
  __name:=ekf_rec > "$OUT/record.log" 2>&1 & RR=$!
until rosnode list 2>/dev/null | grep -q ekf_rec; do sleep 0.5; done
sleep 2
echo "$(date +%T) play $IN at rate $RATE"
# --wait-for-subscribers: /joint_states only has wheel_odom_fix (slow to start on the busy disk) as subscriber
rosbag play --clock -q --wait-for-subscribers -r "$RATE" "$IN" < /dev/null > "$OUT/play.log" 2>&1
sleep 3
kill -INT $RR; wait $RR || true
kill -INT $RL; wait $RL || true
kill -INT $RC; wait $RC || true
echo "$(date +%T) done -> $OUT/ekf_outputs.bag"
