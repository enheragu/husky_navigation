# husky_manager / test_utils integration (PROPOSALS, not applied)

husky_navigation never edits husky_manager, test_utils or multispectral_acquire: the changes below are for the
maintainers of those repos. Until they are applied, everything runs side by side through `robot.launch`
([deployment.md](deployment.md)), which needs none of them. Diffs are against husky_manager `main` 595b50f and
test_utils `master` 20668c5.

| # | change | repo | needed for |
|---|---|---|---|
| 1 | recorder: extra topics | robot `rosbags/record_slam_bag.sh` | outing 1 (record / localize) |
| 2 | the overlay in the services' environment | test_utils `husky_setup.sh` | before 3 and 6 |
| 3 | `ekf_se_odom` on `/odometry/wheel_fixed` (+ wheel_odom_fix started with it) | husky_manager | after outing 1 confirms it live |
| 4 | `ekf_se_map`: `publish_tf: false` | husky_manager | before outing 2 (or any localize run); harmless today |
| 5 | twist_mux: dedicated `nav/cmd_vel` input, priority 5 | robot's husky_control twist_mux config | before outing 2's armed runs (until then: `/cmd_vel`, priority 1) |
| 6 | web manager: link to the navigation GUI, its unit, the mode units | husky_manager web manager (+ test_utils units, sudoers) | when the GUI is used on outings (it runs by hand until then) |
| 7 | joystick: keep joy_node autorepeat explicit; Bluetooth loss detection | robot's husky_control teleop / ds4drv config | before armed runs if the runbook's out-of-range test is slow |

## 1. Recorder (`/media/administrator/data/rosbags/record_slam_bag.sh`)

The script lives only on the robot (not in a repo), so this is the list to append to its `rosbag record` topics. Its
current list (record.log of the 2026-11-30 and 2026-12-04 bags): /cmd_vel /diagnostics_agg /event /gnss/*
/husky_velocity_controller/* /imu/* /joint_states /joy_teleop/* /navsat/gps_filtered /odometry/* /ouster/imu
/ouster/*_packets /ouster/ptp_guard/status /status /tf /tf_redundant /tf_static /time_reference. The additions are
small (< 0.1 MB/s together); topics nobody publishes are simply absent from the bag.

```bash
# husky_navigation (docs/husky_manager_integration.md): outing 1 = the first two lines, outing 2 = all
NAV_TOPICS="/odometry/wheel_fixed /ekf_proposed/odometry /Odometry \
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

## 2. The overlay in the robot's environment (test_utils `scripts/husky_setup.sh`)

The systemd units start their launch files after `source /home/administrator/husky_setup.sh` (`husky_ros_setup`), which
sources only husky_noetic_ws. For 3 and 6 the overlay must be visible to them. It chains husky_noetic_ws, so it
replaces that line's effect; it is sourced after the data-disk mount, because it lives on that disk:

```diff
--- a/scripts/husky_setup.sh
+++ b/scripts/husky_setup.sh
@@ function husky_ros_setup() {
 	# Check if disk is already mounted 
 	if ! grep -qs '/media/administrator/data ' /proc/mounts; then
 		udisksctl mount -b /dev/disk/by-label/data
 		print_green "Mounted disk data"
 	fi
 
+	# husky_navigation overlay (chains husky_noetic_ws; on the data disk): husky_navigation docs/deployment.md
+	export HUSKY_NAV_WS=${HUSKY_NAV_WS:-/media/administrator/data/nav_ws}
+	if [ -f "$HUSKY_NAV_WS/devel/setup.bash" ]; then
+		source "$HUSKY_NAV_WS/devel/setup.bash"
+	fi
+
 	export ROS_CONFIGURED=1
```
Effect on the other packages: the overlay adds its packages and prepends `nav_ws/pydeps` (kiss-icp, gtsam, scipy
1.8.1) to PYTHONPATH. A node of husky_manager / multispectral_acquire that imports scipy would get 1.8.1 instead of
apt's 1.3.3 (none of husky_manager, multispectral_acquire and test_utils imports scipy). If the data disk is
missing the overlay is skipped and everything else starts as today (then 3 must fall back, below).

## 3. `ekf_se_odom` on the fixed wheel odometry (husky_manager)

Validated offline ([wheel_odom_fix.md](wheel_odom_fix.md): dead-reckoning ATE 51.6 -> 7.4 m day, 43.9 -> 6.7 m night);
confirm live in outing 1 (`robot.launch` runs it as `ekf_proposed` next to the real one). Then:

```diff
--- a/launch/localization_manager.launch
+++ b/launch/localization_manager.launch
@@
 <launch>
     <!-- Wheel odometry + IMUs + GNSS fusion, run by localization.service: docs/localization.md -->
+    <!-- wheel_odom_fix (husky_navigation overlay): /odometry/wheel_fixed from the joint_states wheel VELOCITIES + UM7
+         yaw, immune to the left-encoder position fault. wheel_odom_fix:=false restores the old ekf_se_odom inputs. -->
+    <arg name="wheel_odom_fix" default="true"/>
+    <include if="$(arg wheel_odom_fix)" file="$(find wheel_odom_fix)/launch/wheel_odom_fix.launch"/>
+
     <node pkg="robot_localization" type="ekf_localization_node" name="ekf_se_odom">
-      <rosparam command="load" file="$(find husky_manager)/config/localization1.yaml" />
+      <rosparam command="load" file="$(find wheel_odom_fix)/config/proposed_ekf_se_odom.yaml" if="$(arg wheel_odom_fix)"/>
+      <rosparam command="load" file="$(find husky_manager)/config/localization1.yaml" unless="$(arg wheel_odom_fix)"/>
       <remap from="odometry/filtered" to="odometry/dead_reckoning"/>
     </node>
```
Equivalent without the cross-repo `$(find)`: copy the three input blocks of `proposed_ekf_se_odom.yaml` into
`localization1.yaml` (odom0 `odometry/wheel_fixed` vx, vy, vyaw absolute; imu0 `imu/data` yaw only; imu1 removed;
everything else unchanged) and keep the include of `wheel_odom_fix.launch`. Either way `ekf_se_odom` gets no wheel input
if wheel_odom_fix is not running, so the two must be started together (this include does it).

After applying: `robot.launch ekf_proposed:=false wheel_odom_fix:=false` (otherwise there are two wheel_odom_fix
nodes and a redundant EKF); check `rostopic hz /odometry/wheel_fixed` (= /joint_states rate) and its `status ok` log.
`ekf_se_map` and navsat_transform need no change (`ekf_se_map` takes yaw, vx, vy and vyaw from
`/odometry/dead_reckoning`, navsat_transform reads `/odometry/combined`), and the datasets' `/odometry/combined`
inherits the fix.

## 4. `ekf_se_map`: no TF, never `world_frame: map` (husky_manager)

`lidar_localization` must be the only `map -> odom` publisher. Currently `ekf_se_map` runs with `world_frame: odom`
and its TF remapped to `/tf_redundant` (a second `odom -> base_link`, unused). Make it explicit:
```diff
--- a/config/localization2.yaml
+++ b/config/localization2.yaml
@@
 odom_frame: odom
 base_link_frame: base_link
 world_frame: odom
+# map -> odom belongs to husky_navigation lidar_localization; never world_frame: map while it runs
+publish_tf: false
```
The `tf -> tf_redundant` remap in the launch can stay or go. `check_robot.sh --mode localize` fails if anything but
`/lidar_localization` publishes `map -> odom`.

## 5. twist_mux: a dedicated autonomy input (robot's husky_control config)

The robot's twist_mux (husky_base.service -> husky_control) has joy 10, kb 9, interactive_marker 8, `cmd_vel` 1 and the
`e_stop` lock. Proposed (`nav_bringup/config/twist_mux_proposed.yaml`): add
```yaml
  - {name: nav, topic: nav/cmd_vel, timeout: 0.5, priority: 5}   # husky_navigation cmd_gate (robot.launch armed_topic:=/nav/cmd_vel)
```
to the `topics` list of the twist_mux yaml that husky_base loads (find it with `rosparam get /twist_mux/topics` and
`roscd husky_control/config`; it is the Clearpath package's file, so keep a note of the change or load an override yaml
in husky_manager before twist_mux starts). Then `robot.launch armed:=true armed_topic:=/nav/cmd_vel ...`: no other
`/cmd_vel` publisher (for example husky_manager's old `nav.launch`) can be mistaken for the navigation, and every
human input still wins. Until then the gate uses `/cmd_vel` (priority 1, below every human input), which works unchanged.
`check_robot.sh` prints the twist_mux inputs and the `armed_topic` to use.

Also: remove or rename husky_manager's `launch/nav.launch` (move_base + DWA on `/cmd_vel`): it must never run with
`mode:=nav`.

## 6. Web manager: link to the navigation GUI, its service, the mode units

The navigation GUI is its own small app ([nav_gui.md](nav_gui.md), package `nav_gui` in the overlay, port **5053**), linked
from the web manager exactly like the cameras GUIs; the web manager itself does not change otherwise.

- **Link** (husky_manager `src/web_manager/config.py`, `GUI_LINKS`; the header button opens
  `http://<host>:5053/` in a new tab, `openGui()` in `static/app.js` already builds the URL from the port):
  ```python
  GUI_LINKS = {
      "multispectral": {...}, "fisheye": {...},
      "navigation": {"name": "Navigation GUI", "port": 5053, "path": "/", "service": "nav_gui"},
  }
  ```
  The header's button icon is 📸 for all links (template loop); a per-link icon (`"icon": "🧭"`) would need a one-line
  template change (`{{ gui.icon or '📸' }}`).
- **Process entry** (`PROCESSES`, same file), so restart / stop / logs work like the camera GUIs:
  ```python
  "Navigation GUI": {
      "command": "nav_gui.launch",
      "service": "nav_gui",
      "description": "Navigation GUI (port 5053): map, routes, STOP, modes. Restart/stop does not stop the robot stack.",
  },
  ```
- **Unit** (test_utils `systemctl_services/nav_gui.service`, linked like the camera GUI units, not enabled):
  ```ini
  [Unit]
  Description=husky_navigation navigation GUI (port 5053)
  After=roscore.service
  Requires=roscore.service
  [Service]
  User=administrator
  ExecStart=/bin/bash -c "source /home/administrator/husky_setup.sh; _husky_check_setup; exec roslaunch --wait nav_gui nav_gui.launch"
  # robot.launch started from the GUI (mode_control:=process) is the GUI's child: keep it alive across GUI restarts
  KillMode=process
  KillSignal=SIGINT
  TimeoutStopSec=15
  Restart=on-failure
  ```
  It needs item 2 (the overlay in the services' environment). Sudoers (husky_manager
  `src/web_manager/sudoers.d/husky-manager`), exact lines like the other GUIs:
  `administrator ALL=(ALL) NOPASSWD: /usr/bin/systemctl restart nav_gui.service` and `... stop nav_gui.service`.
- **Modes**: the GUI starts / stops robot.launch itself without sudo (`mode_control:=process`, default), so no unit is
  needed for them. If mode units are wanted instead (start at boot, journald logs), the GUI uses them with
  `mode_control:=systemd`: one unit per mode, all run as administrator, `Conflicts=` each other:
  ```ini
  # husky_nav_localize.service (record / nav alike: mode:=record / mode:=nav allow_arm:=true)
  [Unit]
  Description=husky_navigation robot.launch mode:=localize
  After=roscore.service sensors.service localization.service
  Requires=roscore.service
  Conflicts=husky_nav_record.service husky_nav_nav.service
  [Service]
  User=administrator
  ExecStart=/bin/bash -c "source /home/administrator/husky_setup.sh; _husky_check_setup; exec roslaunch --wait husky_nav_robot robot.launch mode:=localize"
  KillMode=mixed
  KillSignal=SIGINT
  TimeoutStopSec=20
  ```
  plus the sudoers lines `systemctl restart|stop husky_nav_{record,localize,nav}.service` (and `start` if the units are
  started rather than restarted: the GUI calls `restart`). `KillSignal=SIGINT` lets map_session_logger close its session.
  Never `armed:=true` in a unit: arming is the gate's run-time switch from the GUI, with the dead-man.
- **Status card** (optional, read-only): `/localization/status`, `/nav/route_manager/status`, `/nav/cmd_gate/state`
  (reason, armed, STOP), `/map_session_logger/status` (session, km). The navigation GUI already shows all of them.

## 7. Joystick: autorepeat and Bluetooth loss (robot's husky_control teleop / ds4drv)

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
