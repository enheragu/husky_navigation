#!/bin/bash
# DEV ONLY. Closed-loop simulation of one scenario: tools/nav_sim.py (robot kinematics, localization, live layer,
# people, joystick script) + the real twist_mux with the robot's current configuration + nav_bringup nav.launch
# (route manager, move_base_flex + TEB, cmd_gate -> /cmd_vel). Private master (ROS_PORT, default 11451), wall time.
#
#   sim_run.sh <scenario.json> <out dir>
#   [NAV_GUI_PORT=5153] [ROS_PORT=11461] sim_run.sh interactive <out dir>
#        interactive: no goal, the robot waits at the S1 start (93, -27.2; SIM_START="x, y, yaw" elsewhere, e.g. the lab's
#        parking spot "88.767, -61.597, 0.204") until routes come from the navigation GUI
#        (nav_gui, http://localhost:$NAV_GUI_PORT/) or the CLI; Ctrl-C stops everything. Default NAV_ARGS there:
#        disarmed, arming allowed, dead-men = L2 slow / R2 fast (axes 2 and 5; the simulator holds R2: /sim/command
#        {"fast": false} = L2, {"deadman": false} = none).
# Env: NAV_ARGS (extra nav.launch args; scenario default: armed:=true no_deadman:=true), PLANNER (grid | air | graph; default the
#      stack's, route_manager.yaml), MAP_ROOT, MAP_VERSION, NAV_GUI_PORT (also start the GUI, docs/nav_gui.md; its
#      API debug log goes to <out dir>/nav_gui_api.jsonl), ANNOTATIONS_DIR (the GUI's marked points; default the map's
#      own MAP_ROOT/annotations, shared with the robot by deploy/push_to_robot.sh), SIM_ARGS (extra nav_sim.py
#      parameters, e.g. "_fine_world:=true _near_costmap:=true").
set -e
OUT=$(readlink -m "$2")
mkdir -p "$OUT"
echo $$ > "$OUT/sim_run.pid"           # stop an interactive run: kill $(cat <out dir>/sim_run.pid)  (SIGTERM)
if [ "$1" = interactive ]; then
    SC=$OUT/scenario.json
    echo "{\"name\": \"interactive\", \"interactive\": true, \"start\": [${SIM_START:-93.0, -27.2, -2.967}]}" > "$SC"
    NAV_ARGS=${NAV_ARGS-"armed:=false allow_arm:=true deadman_axis:=2 deadman_fast_axis:=5 max_speed:=0.7"}
else
    SC=$(readlink -f "$1")
    NAV_ARGS=${NAV_ARGS-"armed:=true no_deadman:=true"}   # scenarios: the simulator publishes no joystick
fi
NAV_ARGS="$NAV_ARGS${PLANNER:+ planner:=$PLANNER}"
[ -n "${NAV_DEV_ENV:-}" ] || . "$(dirname "$(readlink -f "$0")")/../../dev/dev_env.sh" || exit 1   # NAV_* paths
source "$NAV_ROBOSTACK_ENV"
source "$NAV_DEV_WS/devel/setup.bash"
ROS_PORT=${ROS_PORT:-11451}
export ROS_MASTER_URI=http://localhost:$ROS_PORT OMP_NUM_THREADS=1
MAP_ROOT=${MAP_ROOT:-$NAV_MAP_ROOT}
NT=$(rospack find nav_bringup)/tools
LT=$(rospack find lidar_localization)/tools
if rosparam list >/dev/null 2>&1; then echo "a ROS master already answers on $ROS_MASTER_URI, aborting"; exit 1; fi
set -m
PIDS=()
cleanup() { for p in "${PIDS[@]}"; do kill -INT -- -$p 2>/dev/null || kill -INT $p 2>/dev/null || true; done; sleep 5;
            for p in "${PIDS[@]}"; do kill -- -$p 2>/dev/null || kill $p 2>/dev/null || true; done; }
trap cleanup EXIT
roscore -p $ROS_PORT > "$OUT/roscore.log" 2>&1 & PIDS+=($!)
until rosparam list >/dev/null 2>&1; do sleep 0.5; done
rosparam load $NT/sim_twist_mux_robot.yaml /twist_mux
rosrun twist_mux twist_mux __name:=twist_mux cmd_vel_out:=/husky_velocity_controller/cmd_vel \
  > "$OUT/twist_mux.log" 2>&1 & PIDS=($! "${PIDS[@]}")
roslaunch nav_bringup nav.launch live_layer:=false map_root:=$MAP_ROOT \
  map_version:=${MAP_VERSION:-v0002} ${NAV_ARGS} > "$OUT/nav.log" 2>&1 & PIDS=($! "${PIDS[@]}")
if [ -n "$NAV_GUI_PORT" ]; then
    roslaunch nav_gui nav_gui.launch flask_port:=$NAV_GUI_PORT mode_control:=none sim:=true osm_online:=false \
      map_root:=$MAP_ROOT map_version:=${MAP_VERSION:-v0002} routes_dir:=$OUT/routes log_dir:=$OUT \
      annotations_dir:=${ANNOTATIONS_DIR:-} > "$OUT/nav_gui.log" 2>&1 &
    PIDS=($! "${PIDS[@]}")
fi
rosbag record -O "$OUT/sim.bag" /sim/truth /nav/route_manager/status /nav/route_manager/events /cmd_vel \
  /husky_velocity_controller/cmd_vel /joy_teleop/cmd_vel /nav/cmd_gate/state /nav/cmd_vel_raw \
  /move_base_flex/exe_path/result __name:=sim_rec > "$OUT/rosbag_record.log" 2>&1 & PIDS=($! "${PIDS[@]}")
python $LT/cpu_monitor.py "$OUT/cpu.json" --period 5 > "$OUT/cpu_monitor.log" 2>&1 & CPUMON=$!; PIDS+=($CPUMON)
python $NT/nav_sim.py _scenario:=$SC _out:="$OUT/sim_summary.json" _map_root:=$MAP_ROOT \
  _version:=${MAP_VERSION:-v0002} _air:=$([ "$PLANNER" = air ] && echo true || echo false) ${SIM_ARGS:-} > "$OUT/nav_sim.log" 2>&1 & SIMPID=$!
trap 'kill -INT $SIMPID 2>/dev/null' INT TERM          # Ctrl-C / kill of this script: stop the simulator, then clean up
wait $SIMPID || true
wait $SIMPID 2>/dev/null || true
kill -INT $CPUMON; wait $CPUMON || true
echo "$(date +%T) done: $OUT"
