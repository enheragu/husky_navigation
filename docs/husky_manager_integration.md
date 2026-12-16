# How the stack fits in the robot's services

The robot's software runs as systemd services (test_utils) started and watched from the web manager (husky_manager).
husky_navigation adds three of them and one package to the localization:

| service | runs | at boot |
|---|---|---|
| `localization` (husky_manager) | `wheel_odom_fix` of this repository + the EKFs and navsat: `/odometry/wheel_fixed`, `/odometry/dead_reckoning`, `/odometry/combined`, TF `odom -> base_link` | yes |
| `slam` | `robot.launch mode:=localize`: FAST-LIO, localization in the map, map session, black box | on demand |
| `autonomy` | `robot.launch mode:=autonomy allow_arm:=true armed_topic:=/nav/cmd_vel`: nav_bringup, always disarmed at the start | never |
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

The SLAM recorder and the autonomy's input in twist_mux, which once lived only on the robot, are now in repositories
(the two sections below). Still to do, on a file that lives only on the robot:

| change | where | needed for |
|---|---|---|
| [joystick autorepeat and Bluetooth loss](#joystick-autorepeat-and-bluetooth-loss-robots-husky_control-teleop--ds4drv) | husky_control teleop / ds4drv config | armed runs, if the runbook's out-of-range test is slow |

## Recorder (`deploy/record_slam_bag.sh`)

The SLAM bag of an outing: the raw data of the robot (Ouster packets, IMUs, wheels, GNSS, TF) and the topics of this
stack, one folder per recording in `/media/administrator/data/rosbags/slam_<date>_<time>`. It is a development tool,
run by hand on the robot, with no button in the web manager:
```bash
~/eeha/husky_navigation/deploy/record_slam_bag.sh start | stop | status
```
The topics are listed only in the script (`TOPICS`, and `NAV_TOPICS` for this stack), together with what is left out
on purpose. `/odometry/fastlio` (FAST-LIO, 10 Hz) makes the bag self-contained for the odometry comparisons without
re-running FAST-LIO; the map sessions are written by map_session_logger, not by the bag. The script replaces the copy
that lived only on the data disk (`/media/administrator/data/rosbags/record_slam_bag.sh`), which had no topics of this
stack.

## twist_mux: the autonomy's own input

The robot's twist_mux (husky_base.service -> Clearpath's husky_control) has an input of its own for the autonomy,
`nav/cmd_vel` with priority 5, below every human input (joystick 10, keyboard 9, interactive markers 8) and above
`cmd_vel` (1). husky_manager defines it in `config/husky_control_extras.yaml`, which Clearpath's `control.launch` loads
last through `HUSKY_CONFIG_EXTRAS` (exported by test_utils' `husky_setup.sh`), so the apt files in `/opt` stay
untouched. `autonomy.service` passes `armed_topic:=/nav/cmd_vel`: no other `/cmd_vel` publisher can be mistaken for the
navigation, and every human input still wins. robot.launch run by hand keeps `armed_topic` `/cmd_vel` unless it is
given. `check_robot.sh` prints the twist_mux inputs and warns when `nav/cmd_vel` is missing.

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
