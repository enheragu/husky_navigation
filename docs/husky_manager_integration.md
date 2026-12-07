# How the stack fits in the robot's services

The robot's software runs as systemd services (test_utils) started and watched from the web manager (husky_manager).
husky_navigation adds three of them and one package to the localization:

| service | runs | at boot |
|---|---|---|
| `localization` (husky_manager) | `wheel_odom_fix` of this repository + the EKFs and navsat: `/odometry/wheel_fixed`, `/odometry/dead_reckoning`, `/odometry/combined`, TF `odom -> base_link` | yes |
| `slam` | `robot.launch mode:=localize`: FAST-LIO, localization in the map, map session, black box | on demand |
| `autonomy` | `robot.launch mode:=autonomy allow_arm:=true`: nav_bringup, always disarmed at the start | never |
| `nav_gui` | the navigation GUI (port 5053), `mode_control:=systemd` | yes |

- **Three layers.** The odometry is always on: the captures store it and the SLAM needs its TF. The autonomy starts the
  SLAM if needed, and stopping it keeps the robot localized; stopping the SLAM stops the autonomy.
- **Same services from both pages.** The web manager (SLAM and Autonomy entries) and the navigation GUI («Localizar»,
  «Navegar», «Parar todo») restart and stop the same units through husky_manager's sudo rules.
- **Only `lidar_localization` publishes `map -> odom`.** husky_manager's `ekf_se_map` runs in the `odom` frame and its TF
  goes to `/tf_redundant`; `check_robot.sh --mode localize` fails if anything else publishes it.
- **The environment stays apart.** Only these three services source the overlay (`husky_nav_setup` of test_utils), whose
  Python packages go first on the path; the captures keep the system ones.
- **Safe shutdown** (test_utils `husky_safe_shutdown.sh`): the autonomy first, then the captures and the SLAM, which
  closes its map session and the black box.

Still to do, all of it on files that live only on the robot:

| change | where | needed for |
|---|---|---|
| [extra topics in the recorder](#recorder-mediaadministratordatarosbagsrecord_slam_bagsh) | `rosbags/record_slam_bag.sh` | outings recorded with the SLAM bag |
| [input of its own in twist_mux](#twist_mux-a-dedicated-autonomy-input-robots-husky_control-config) | husky_control's twist_mux config | armed runs (until then `/cmd_vel`, priority 1) |
| [joystick autorepeat and Bluetooth loss](#joystick-autorepeat-and-bluetooth-loss-robots-husky_control-teleop--ds4drv) | husky_control teleop / ds4drv config | armed runs, if the runbook's out-of-range test is slow |

## Recorder (`/media/administrator/data/rosbags/record_slam_bag.sh`)

The script lives only on the robot (not in a repo), so this is the list to append to its `rosbag record` topics. Its
current list (record.log of the 2026-11-30 and 2026-12-04 bags): /cmd_vel /diagnostics_agg /event /gnss/*
/husky_velocity_controller/* /imu/* /joint_states /joy_teleop/* /navsat/gps_filtered /odometry/* /ouster/imu
/ouster/*_packets /ouster/ptp_guard/status /status /tf /tf_redundant /tf_static /time_reference. The additions are
small (< 0.1 MB/s together); topics nobody publishes are simply absent from the bag.

```bash
# husky_navigation (docs/husky_manager_integration.md): outing 1 = the first two lines, outing 2 = all
NAV_TOPICS="/odometry/wheel_fixed /Odometry \
  /localization/status /localization/pose /localization/odometry /localization/events /initialpose /diagnostics \
  /nav/route_manager/status /nav/route_manager/events /nav/route_manager/route_geojson /nav/route_manager/active \
  /nav/route_manager/speed_limit /nav/cmd_gate/state /nav/cmd_gate/stop_latched /nav/cmd_vel_raw /nav/cmd_vel_dryrun \
  /nav/cmd_vel /e_stop /map_session_logger/status \
  /nav/live_traversability/grid /nav/live_traversability/stats /move_base_flex/local_costmap/costmap \
  /move_base_flex/exe_path/goal /move_base_flex/exe_path/result /move_base_flex/exe_path/status \
  /move_base_flex/TebLocalPlannerROS/local_plan /rosout_agg"
rosbag record ... <existing topics> $NAV_TOPICS
```
`/Odometry` (FAST-LIO, 10 Hz) makes the bag self-contained for the odometry comparisons without re-running FAST-LIO;
the map sessions are written by map_session_logger, not by the bag. Not recorded on purpose: `/cloud_registered*`
and `/nav/live_traversability/obstacles|clearing` (recomputable from the packets), `/umh_map/global_costmap` (the
whole map, 4.5 MB per message; it is the version's `products/costmap`).

## twist_mux: a dedicated autonomy input (robot's husky_control config)

The robot's twist_mux (husky_base.service -> husky_control) has joy 10, kb 9, interactive_marker 8, `cmd_vel` 1 and the
`e_stop` lock. Proposed (`nav_bringup/config/twist_mux_proposed.yaml`): add
```yaml
  - {name: nav, topic: nav/cmd_vel, timeout: 0.5, priority: 5}   # husky_navigation cmd_gate (robot.launch armed_topic:=/nav/cmd_vel)
```
to the `topics` list of the twist_mux yaml that husky_base loads (find it with `rosparam get /twist_mux/topics` and
`roscd husky_control/config`; it is the Clearpath package's file, so keep a note of the change or load an override yaml
in husky_manager before twist_mux starts). Then add `armed_topic:=/nav/cmd_vel` to `autonomy.service`: no other
`/cmd_vel` publisher can be mistaken for the navigation, and every human input still wins. Until then the gate uses `/cmd_vel` (priority 1, below every human input), which works unchanged.
`check_robot.sh` prints the twist_mux inputs and the `armed_topic` to use.

## Joystick: autorepeat and Bluetooth loss (robot's husky_control teleop / ds4drv)

The autonomy dead-man (L2, `nav_bringup` cmd_gate) relies on fresh `/joy_teleop/joy` messages: held only if the last
message (arrival and header stamp within 0.5 s) shows it pressed. Measured in the 2026-11-30 bags: joy_node republishes
the unchanged state every 0.050 s (autorepeat 20 Hz; max gap 0.060 s in 1.6 h). Keep it explicit in the teleop config
that husky_base loads (find it with `rosparam get /joy_teleop/joy_node` / `roscd husky_control/config`):
```yaml
joy_node:
  autorepeat_rate: 20      # husky_navigation dead-man: a held trigger must keep publishing (0 would publish only on change)
  deadzone: 0.1
```
Bluetooth loss: joy_node repeats the virtual device's last state until ds4drv removes or resets the device. If the
runbook test (controller off / out of range, wheels in the air) shows more than ~1 s until the robot stops, shorten the
pad's Bluetooth link supervision timeout after it connects, for example to 0.5 s:
`sudo hcitool lst <connection handle> 800` (handle from `hcitool con`; 800 slots x 0.625 ms), in the robot's ds4drv
start-up (Clearpath's ds4drv service). Not tested on the robot yet.
