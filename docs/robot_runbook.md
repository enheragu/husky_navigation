# Robot outing runbook (Husky cpr-gnr107)

Ordered plan of the next outings: exact commands, what to expect, what to record and when to abort. Installation and
design: [deployment.md](deployment.md); the robot's services:
[husky_manager_integration.md](husky_manager_integration.md); navigation: [nav_bringup.md](nav_bringup.md); navigation
GUI: [nav_gui.md](nav_gui.md). Status: none of these outings has been run yet; the stack is not installed on the robot.

## Conventions

```bash
# PC: from the root of this repository
# robot: ssh administrator@10.1.85.107 (lab cable) or administrator@192.168.88.234 (WiFi Husky5G)
NAV=~/eeha/husky_navigation; NAVWS=~/nav_ws; D=$NAV/deploy
# in EVERY robot terminal that uses the navigation:
source ~/husky_setup.sh && husky_ros_setup && husky_nav_setup
B=/media/administrator/data/bench; mkdir -p $B          # results of the bench / CPU tests
```
- In these first outings `robot.launch` is started by hand, to see its log and pass arguments, with the `slam` and
  `autonomy` services stopped (web manager): two FAST-LIO must never run at once. The other services (roscore,
  husky_base, sensors, localization) stay on. Ctrl-C stops all of it; driving with the controller always keeps working (twist_mux,
  priority 10).
- The controller (DS4 through ds4drv, `xpad_wireless` layout measured in the 2026-11-30 bags: 15 buttons, 6 axes):
  **L1** (button 4) = teleop enable, R1 (5) = turbo, left stick = drive. **Autonomy dead-men: L2 = slow** (axis 2,
  `deadman_axis:=2`, up to `slow_speed` 0.3 m/s) and **R2 = fast** (axis 5, `deadman_fast_axis:=5`, up to `max_speed`
  0.7 m/s); both held = slow, none = stop. Near people, obstacles, narrow places and doors both go at the same reduced
  speed. With L2 the whole safety control is on the left hand (L1 + stick = take over) and the right hand stays free for
  the phone with the GUI. Check them before anything else with `rostopic echo /joy_teleop/joy`: L2 takes `axes[2]` and R2
  `axes[5]` from 1.0 to -1.0; if not, pass the right indices. Full table and measurements:
  [nav_gui.md, joystick mapping](nav_gui.md#joystick-mapping-measured-to-verify-on-the-robot).
- Semantics (GUI and controller): releasing L2 = the robot stops and the route is **held**; pressing L2 again = it
  continues (the same with R2). L1 + stick = the controller commands and the route is **paused**: it continues on **releasing and pressing
  L2 again** (or «Reanudar» in the GUI); keeping L2 pressed while releasing L1 does NOT restart it. **STOP** (red button
  of the GUI) = latched stop: only «Reanudar» releases it, L2 does not. A controller that stops publishing (switched
  off, flat battery, out of range) = stop ~0.5 s after its last message (when a lost controller stops publishing is
  measured in step 0b). The GUI is not a safety device: if the WiFi is lost the mission continues; the safety is the
  controller (dead-man and priority).
- Navigation GUI (optional in outing 1, the operator's tool in outing 2): `nav_gui.service`
  starts it at boot; on the phone / laptop, `http://192.168.88.234:5053/` (Husky5G) or the button of the web manager. Its
  buttons «Localizar» / «Navegar» / «Parar todo» (section «Robot», view «Avanzado») drive the services, not a
  robot.launch started in a terminal: do not press them while one runs. The
  «Robot» controls (modes, «Armar»), «Detalles» and «Depuración» used below are in the view «Avanzado».
- Emergency stop button (red mushroom on the robot) always within reach in the tests with motors.

## 0. Installation (lab, robot on the network; once and after every change of the repo)

Robot, the code (first time; later `git pull` in the clone and `catkin_make` in husky_noetic_ws). husky_manager's
localization needs `wheel_odom_fix` in the base workspace:
```bash
git clone https://github.com/enheragu/husky_navigation ~/eeha/husky_navigation
ln -sfn ~/eeha/husky_navigation/wheel_odom_fix ~/husky_noetic_ws/src/wheel_odom_fix && cd ~/husky_noetic_ws && catkin_make
```

PC:
```bash
deploy/predeploy_check.sh --quick          # before every push: tests (py3.8 + 3.12, incl. the mission's randomized ones),
                                           # map checks; without --quick (~85 min) also the simulation and the shadow replay
deploy/push_to_robot.sh --dry-run          # what would be copied (ROBOT=192.168.88.234 over WiFi)
deploy/push_to_robot.sh                    # FAST-LIO, wheels and the map version in LATEST; resumable
```
Expected: "FAST-LIO source verified", the list of wheels, "code: ... on both sides", rsync of FAST-LIO / wheels / map (a few hundred
MB the first time, most of it the map version), "robot LATEST: <version>" and "Done".

Robot:
```bash
$D/install_robot.sh --dry-run              # what it would do; prints the missing apt line
sudo apt update && sudo apt install <the list it prints>     # run by the user; the script never uses sudo
$D/install_robot.sh --tests                # installs (FAST-LIO, pydeps, catkin_make) and runs the unit tests
```
Expected: `[verify]` all `ok` (rospack of the 9 packages inside nav_ws, `ouster_ros` the driver's,
"python imports: numpy 1.17.4, scipy 1.8.1 (.../nav_ws/pydeps), kiss-icp 1.3.0"), `[tests]` the 7 robot packages
`Ran N tests` without failures, and at the end "0 error(s)". If the build fails: log in `$NAVWS/logs/catkin_make_*.log`.

Pre-flight (with the robot's services up):
```bash
$D/check_robot.sh --mode record            # and --mode localize / --mode nav depending on the test
```
Expected exit 0: `/ouster/points` 10 Hz, `/ouster/imu` 100 Hz, `/imu/data` ~20 Hz, `/joint_states`, stamp ages
< 0.2-0.3 s, PTP guard ok=True, `odom -> base_link` from `/ekf_se_odom`, nobody publishes `map -> odom` or `/cmd_vel`,
CPU idle > 45 %. One FAIL = do not go out until it is understood.

## Outing 1: manual driving (no autonomy)

Goal: confirm on the robot what the bags cannot: the left-encoder fault on the bench, wheel_odom_fix and the proposed
EKF live, the session logger, the live localization and the CPU with the multispectral capture running.

### 1.1 Bench test of the left encoder (wheels in the air, 15-20 min)

Done on 2026-12-16: the fault reproduces (results in [wheel_odom_fix.md](wheel_odom_fix.md#the-problem)). Repeat it
after repairing the encoder: 10 min at 1.0 m/s warm the motors enough. The outings showed later that the right encoder fails too,
from ~48 °C of motor temperature: warm the motors above 50 °C when repeating it.

Robot on the stands (wheels free), nobody near the wheels, emergency stop within reach. Terminals on the robot:
```bash
# T1: husky_base log at debug (node and logger names: check them with the first two commands)
rosnode list | grep -i husky                      # for example /husky_node
rosconsole list /husky_node | grep -i husky       # for example ros.husky_base
rosconsole set /husky_node ros.husky_base debug
# T2: fault messages ("Dropping overflow measurement from encoder")
rostopic echo /rosout_agg | grep -i -B2 -A8 overflow | tee $B/overflow_$(date +%F_%H%M).txt
# T3: position vs velocity per side, live (10 s windows)
python3 $NAV/wheel_odom_fix/tools/encoder_check.py --window 10 --csv $B/encoder_$(date +%F_%H%M).csv
# T4: light bag of the test
rosbag record -O $B/bench_encoder_$(date +%F_%H%M).bag /joint_states /status /diagnostics_agg /rosout_agg \
  /husky_velocity_controller/odom /husky_velocity_controller/cmd_vel /cmd_vel /imu/data
# T5: speed command (twist_mux "external", priority 1: the controller overrides it). Steps; Ctrl-C to change:
rostopic pub -r 10 /cmd_vel geometry_msgs/Twist '{linear: {x: 0.5}}'      # 3 min
rostopic pub -r 10 /cmd_vel geometry_msgs/Twist '{linear: {x: 0.85}}'     # 5 min
rostopic pub -r 10 /cmd_vel geometry_msgs/Twist '{linear: {x: 1.0}}'      # 15 min (the fault appeared after 7-13 min at >= 0.85 m/s)
```
What to watch (T3): columns `ratioL ratioR` = POSITION advance / integral of VELOCITY per side, `frozenL` = samples with
the position still and the velocity > 2 rad/s. Healthy: both ~1.00, frozen 0. Fault: "FAULT (left)" when `ratioL`
< 0.9 or `frozenL` > 5 % of the window's samples, with `ratioR` ~1.00 and the left velocity right (vL = vR). Note the
minute it appears, the speed and whether overflow lines show up in T2 at the same time. In the 2026-11-30 day bag
(extract, 120 s windows): healthy until 480 s, then ratioL 0.87 -> 0.02-0.43.

Abort (Ctrl-C in T5 / emergency stop): noises, the robot moves on the stands, driver errors or temperature in
`/status` / `/diagnostics_agg`, anybody near the wheels.

Afterwards: `python3 .../encoder_check.py --bag $B/bench_encoder_*.bag --window 60` (summary) and set the log back to
info: `rosconsole set /husky_node ros.husky_base info`. Bag + CSV + overflow_*.txt = material for Clearpath.

### 1.2 Driving ~15 min with `mode:=record` (the fixed odometry live)

```bash
$D/check_robot.sh --mode record
$D/record_slam_bag.sh start          # SLAM bag, with our topics (husky_manager_integration.md, «Recorder»)
roslaunch husky_nav_robot robot.launch mode:=record
python3 $NAV/wheel_odom_fix/tools/encoder_check.py --window 30    # optional, live
```
Expected: in the log "map_session_logger ...: scan_source=ouster_raw", `rostopic hz /odometry/fastlio` ~10 Hz,
`rostopic hz /odometry/wheel_fixed` = the rate of `/joint_states`, `rostopic hz /odometry/dead_reckoning` ~20 Hz,
and a new session that grows by ~1 keyframe per meter:
`S=$(ls -td /media/administrator/data/map_sessions/*/ | head -1); wc -l $S/keyframes.csv`.
`$D/check_robot.sh --mode record` with everything running: no FAIL, CPU idle.

Route: ~15 min, at least 10 min at >= 0.85 m/s (turbo) to trigger the fault; part of it along the already mapped route
(day / night of 2026-11-30: exit hall -> outer loop), so that the session closes loops with the map, and some new
stretch (map growth). At the end: Ctrl-C in robot.launch (the session is closed: `closed: true` in `$S/session.yaml`),
stop the recorder (`$D/record_slam_bag.sh stop`) and
`python3 $NAV/map_session_logger/scripts/session_tool.py info $S`.

Abort the test (not the robot): `/odometry/fastlio` < 9 Hz sustained, CPU idle < 25 %, the logger without keyframes
while the robot moves, disk warnings from the logger (< 2 GB free).

### 1.3 Live localization in the map (`mode:=localize`)

```bash
$D/check_robot.sh --mode localize
roslaunch husky_nav_robot robot.launch mode:=localize            # includes everything of record
rostopic echo /localization/events                               # locks, failures, restarts (JSON)
rostopic echo /localization/status/message                       # OK / DEGRADED / OUT_OF_MAP / LOST
rostopic hz /localization/pose                                   # ~10 Hz while localized
rosrun tf tf_echo map base_link
```
Expected: first lock in 1-2 s (Scan Context, also indoors) or ~2 s with a GNSS fix; `OK` once confirmed (~8-10 s and
5 m of motion); σxy (in the status `values`) ~5 cm. Tests: drive through the known map;
`rosservice call /localization/relocalize` (LOST -> new lock in ~1-2 s); leave the map by more than 15 m
(with RTK fixed it stays OK, reason `outside the map: RTK`; without it, DEGRADED and then OUT_OF_MAP) and come back (OK). Record: the SLAM bag with `/localization/*` (or the small bag of 1.2). Note the places with long LOST or
DEGRADED (time, place). `check_robot.sh --mode localize` during the test: `map -> odom only from /lidar_localization`.

### 1.4 CPU with the multispectral capture running

With the capture recording as on a dataset day (web manager, Storing on) and `mode:=localize` running:
```bash
python3 $NAV/lidar_localization/tools/cpu_monitor.py $B/cpu_localize_$(date +%F_%H%M).json --period 5
top -b -d 5 -n 120 > $B/top_$(date +%F_%H%M).txt
$D/check_robot.sh --mode localize
```
Optional, if the navigation packages are already installed and the robot is STILL: repeat with
`roslaunch husky_nav_robot robot.launch mode:=nav` (dry run: `/nav/cmd_vel_dryrun`, nobody listens to it).
Expected: FAST-LIO ~0.5-1 core, lidar_localization ~0.25-0.3, logger ~0.1-0.2, nav_bringup 0.8-1.4 (PC estimate
x1.5-2), `/odometry/fastlio` sustained at 10 Hz, idle > 45 %. If the CPU falls short:
`session_scan_source:=fastlio_body` (logger) and `live_process_every:=4` (live layer).

With the GUI (optional): `roslaunch nav_gui nav_gui.launch` and open it on the phone: in `mode:=localize` it shows the
pose, σ and the localization state on the map, the driven trail, FAST-LIO (Hz, restarts), the map session (km) and the
CPU per node («Depuración»). Try «Relocalizar en el mapa» (tap the real position, then where the robot faces, then
«Enviar pose»; the state goes through LOST / DEGRADED and back to OK) and «Relocalización global». Note the traffic
(«Depuración», row «Tráfico», «esta conexión»: expected < 10 kB/s) and the CPU of `/nav_gui` (expected < 0.05 cores).

Back at the lab: copy the sessions and the bags to the PC ([After each outing](#after-each-outing-sessions-into-the-map)).

## Outing 2: first autonomous routes

Follows the test plan of [nav_bringup.md](nav_bringup.md#first-robot-test-plan). Requirements: outing 1 without open
problems, navigation packages installed, `check_robot.sh --mode nav` without FAIL and without the twist_mux warning
(the autonomy's input `nav/cmd_vel` of husky_manager_integration.md: the autonomy unit drives through it, and by hand
`armed_topic:=/nav/cmd_vel` does the same).
Routes on the wide path of the 2026-11-30 outings (scenario S1; 140 m on v0005, edges 106-38-104-103-179-35-101-32-33-152,
corridor at least 4.2 m wide): start 38.276495, -0.689117; end 38.276308, -0.690523; a 41 m stretch from the square to
38.276506, -0.689494 (map x, y in v0005: (93, -27.2), (-30, -48), (60, -26)). Use the lat/lon: they work in any map
version, while edge ids change with each version.

```bash
# send a route (from the robot's position to the given point) / cancel it / pause / resume
rostopic pub -1 /nav/route_manager/follow_route/goal nav_bringup/FollowRouteActionGoal \
  '{goal: {waypoints_lat: [38.276506], waypoints_lon: [-0.689494], start_from_robot: true}}'
rostopic pub -1 /nav/route_manager/follow_route/cancel actionlib_msgs/GoalID '{}'
rosservice call /nav/route_manager/pause "{}" ; rosservice call /nav/route_manager/resume "{}"
rosservice call /nav/cmd_gate/set_stop "data: true"     # latched STOP (= the GUI button); "data: false" releases it
rosservice call /nav/cmd_gate/set_armed "data: true"    # arm (only with allow_arm:=true; "false" disarms)
# what it does
rostopic echo /nav/route_manager/status       # state, progress, speed_limit, cross_track_m, unexpected_obstacle_m
rostopic echo /nav/cmd_gate/state             # limit and reason (deadman_released, joystick, localization_*, ...)
```

**Step 0b (lab, WHEELS IN THE AIR, emergency stop within reach): dead-man and controller, before any armed test.**
`roslaunch husky_nav_robot robot.launch mode:=nav armed:=true slow_speed:=0.2` (dead-men L2 and R2 by default) and the GUI
open in the view «Avanzado» (section «Detalles»: chips «dead-man …», «mando …», «limitador …» and the list of reasons
why it stops). A short route sent from the GUI (the robot "drives" with the wheels in the air; the localization must
be OK with the robot still in the map). For each case, measure the time until the wheels stop (stopwatch, or
`rostopic echo /husky_velocity_controller/cmd_vel` / `/nav/cmd_gate/state`):

| test | expected |
|---|---|
| L2 not pressed | wheels still; GUI chip «dead-man suelto», card «Mantén pulsado L2» |
| press L2 | they turn; release L2 -> they stop within ~0.1 s; the route is HELD; press again -> they continue |
| press R2 alone; then L2 too; then release R2 | faster than with L2; slow with both; still slow, without stopping in between |
| switch the controller off (PS button held 10 s) with L2 pressed | they stop within ~0.5 s; GUI chip «mando sin datos» |
| walk away with the controller until the Bluetooth link is lost, with L2 pressed | they stop within ~0.5 s of losing the link; **measure how long it takes** (if ds4drv / BlueZ take more than 1 s to declare the controller lost, see husky_manager_integration.md item 7 before going on) |
| L1 + stick with L2 pressed; release L1 keeping L2 | the route is PAUSED and does NOT restart; release and press L2 again -> it continues |
| STOP in the GUI with L2 pressed | they stop at once, the button reads «STOP ACTIVO» and the card «STOP activado»; L2 does not release it; the controller (L1 + stick) still commands; «Reanudar» -> it continues |
| disarm in the GUI | they stop; `/nav/cmd_vel` no longer receives the autonomy |

Abort if the wheels turn without L2 pressed, if any case takes more than 1 s to stop or if the controller does not take
over.

**Step 0 (lab, robot still)**: `roslaunch husky_nav_robot robot.launch mode:=nav` (dry run). Check:
`rostopic hz /nav/live_traversability/obstacles` ~1.7 Hz (robot profile), `rosnode info /move_base_flex` publishes
`/nav/cmd_vel_raw` (NOT `/cmd_vel`), `rostopic info /cmd_vel` without publishers, CPU (1.4).

**Step 1 (outdoors, 10 min, shadow)**: `roslaunch husky_nav_robot robot.launch mode:=nav shadow:=true` and send the
route of the square stretch; the operator drives along the route with the controller at walking pace:
`/nav/cmd_vel_shadow` must follow the route; in RViz (PC) the local costmap marks people, trees and curbs, not the
ground or the tree crowns.

**Step 2 (controller chain, robot on the ground, still)**:
`roslaunch husky_nav_robot robot.launch mode:=nav armed:=true slow_speed:=0.2 armed_topic:=/nav/cmd_vel` (dead-man L2),
or from the GUI: «Navegar» and then «Armar». Without a route: `/nav/cmd_vel` silent. A 5 m route from the GUI: the robot
does NOT move until L2 is pressed; on release it stops in < 0.1 s and continues on the next press; L1 with the stick
centered -> twist_mux picks the joystick, the robot stops, the mission goes to PAUSED; releasing L1 with L2 pressed does
NOT start it; release and press L2 again -> it continues from where it is (it does not go back). Repeat the GUI STOP
(latched, «Reanudar»).

**Step 2b (lab, parking; robot in its gap, L2)**: a 10 m route from the GUI: the card says «Saliendo del aparcamiento»
and the robot drives straight forwards out of the gap (1.1 m, 0.1 m/s), then follows the route. «Volver al lab»: at
1.1 m in front of the gap it turns in place and backs in at 0.1 m/s; «Ruta completada y aparcado», within 3 cm of the
usual place. Release L2 halfway: it stops and goes on with the next press. Take L1 + stick halfway: it stops and the
card says «Ruta completada sin aparcar … tomaste el mando». Abort (L1) if it comes closer than ~5 cm to the furniture. Measure
the gap with a tape first (20 and 60 cm high, back and opening): the bags of 2026-12-16 suggest it narrows to
0.78 m at the back, 3.5-6.5 cm a side.
Localization in the gap: it locks by itself a few seconds after start-up («Localización degradada», then «Localizado»
about 8 s later). If it still says «Localización perdida» after 10 s, use «Relocalizar en el mapa» (tap the real
position, then where it faces): from the gap it locks in about 10 s. If that fails too, drive it straight out by
joystick, without turning, 0.3-0.5 m towards the lab, and stop: within 30 s it localizes (still lost after a minute:
1.5-2 m out). Once localized, tracking holds back in the gap. (Until 2026-12-18 the global search could stay lost in
the gap and both GUI buttons were refused there: replay of 2026-12-16, slam_eval/dev_results/localization/lab_lost_20261218.)

**Step 3 (first meters)**: same command, 20-30 m straight along the wide path at 0.2 m/s (L2 only), the operator next to
the robot with the controller and another person as a lookout; the routes are sent from the GUI (tap the
destination or «Ir a», check the proposed route, «ENVIAR RUTA»; «ARMAR Y ENVIAR» if the gate is not armed yet). Then
the default speeds (or the autonomy service): L2 at 0.3 m/s and, once that looks right, R2 for the whole 140 m route
(start -> end). **To go fast, walk behind the robot**: anyone within 3 m ahead or beside it, the operator too, means
0.3 m/s.

**Step 4 (behaviors, first with L2, then with R2)**: (a) a person walks parallel to the robot at ~2 m: `speed_limit` drops to 0.3
in `/nav/route_manager/status` and `unexpected_obstacle_m` ~1.5-2.5 (speed cap near unexplained obstacles);
(b) a person steps onto the path 6-8 m ahead and stays: detour inside the corridor or stop; (c) a person crosses: it
brakes / stops and continues; (d) `rosservice call /localization/relocalize`: LOST -> it stops, continues 3 s after OK;
(e) take the controller halfway (L1 + stick), drive it a few meters ahead and off the route, release L1: PAUSED;
release and press L2 again: it rejoins the route ahead (through a connecting stretch if it is more than 2 m away), it
does not go back; (f) a person walks alongside: the GUI draws them as magenta cells (unexpected obstacle) and the card
shows «Obstáculo imprevisto (¿persona?) a X m: máx. 0.30 m/s.».

**Record**: the black box (next section) already records the navigation topics by itself and saves an incident on
every STOP, takeover, route FAILED or BLOCKED > 30 s and LOST; after anything odd, press «⚑ Incidencia» in the GUI
(or `rosservice call /blackbox/save_incident "{}"`) within the next 60 s. The SLAM bag (`record_slam_bag.sh`) only if
the outing should also grow the map; `top -b -d 5` to a file; notes of every attempt (time, route, what happened).

**Abort** (release the dead-man / take over with the controller, then stop the test) if: it moves with the dead-man
released or does not obey the controller; speed > 0.55 m/s (`/odometry/wheel_fixed`); it leaves the pavement or gets
more than 1 m off the route on a wide path; it does not stop before a person ahead (> 1 m before contact);
localization other than OK while it keeps moving; it oscillates or pivots in place repeatedly; `/odometry/fastlio` < 9
Hz or CPU saturated. Outside these tests: the exit hall (narrow door with a step), night, crowds, ramps.

## Black box (always with `mode:=localize` and `mode:=nav`)

`robot.launch` starts `nav_blackbox` (`blackbox:=false` leaves it out); what it records, the triggers, the caps and the
folder layout are in [nav_blackbox.md](nav_blackbox.md). Its folder is `/media/administrator/data/blackbox`
(`blackbox_root`): continuous light bags of the navigation in `light/`, and one folder per incident in
`incidents/<date>_<time>_<kind>/` (complete ~30 s after the trigger; `summary.md` first).

Automatic triggers: latched STOP, joystick takeover (L1 + stick) during a route, route FAILED, BLOCKED for more than
30 s, localization to LOST, FAST-LIO divergence. By hand: «⚑ Incidencia» in the GUI (always on screen; also
«Guardar incidencia» in «Depuración» and in the route cards), `rosservice call /blackbox/save_incident "{}"`, or
with a note `rostopic pub -1 /blackbox/mark std_msgs/String "data: 'turned towards the curb'"`; optionally a
controller button held 1 s (`incident_button:=8` = PS, after checking with `rostopic echo /joy_teleop/joy` that it
is 8).
```bash
rostopic echo -n 1 /blackbox/status      # Ouster packets in RAM (span_s ~100), metadata true, incidents, free GB
ls -lt /media/administrator/data/blackbox/incidents | head ; cat .../incidents/<latest>/summary.md
```
`check_robot.sh --mode localize|nav` with robot.launch running shows a line "black box: ..." (WARN if the RAM ring
holds 30 s or less or the Ouster metadata is missing; it also says when the light recorder is not running). First
outing with the black box: note the `top` of `/blackbox` (expected ~0.2 cores, RSS ~1.7 GB), the size of `light/`
after 1 h and the time to write a test incident.

## After each outing: sessions into the map

Black-box incidents to the PC (and, if needed, the light bags); `sim` and `shadow` replay an incident on the PC
([nav_blackbox.md](nav_blackbox.md)). `incident_tool.py` runs in the RoboStack environment with the development
workspace and the `NAV_*` paths ([../dev/README.md](../dev/README.md#local-paths)):
```bash
rsync -a --partial administrator@10.1.85.107:/media/administrator/data/blackbox/incidents/ <incidents dir>/
source dev/dev_env.sh; source "$NAV_ROBOSTACK_ENV"; source "$NAV_DEV_WS/devel/setup.bash"
python nav_blackbox/tools/incident_tool.py list <incidents dir>
python nav_blackbox/tools/incident_tool.py show <incidents dir>/<incident>
python nav_blackbox/tools/incident_tool.py sim <incident> <out>       # re-run it in the simulation (closed loop)
python nav_blackbox/tools/incident_tool.py shadow <incident> <out>    # its sensors through the whole stack (shadow mode)
```

The sessions (`/media/administrator/data/map_sessions/<robot>_<date>/`, ~30 MB/km) are added to the map on the PC
(faster than on the robot; ~45-60 min per session), in the Python 3.8 environment of
[../dev/README.md](../dev/README.md#local-paths), on the map root `$NAV_MAP_ROOT`; copy the SLAM bags of the outing
as well (into `$NAV_BAGS_ROOT`), if any were recorded:
```bash
# PC: copy the sessions (resumable)
rsync -a --partial -e "ssh -o BatchMode=yes" administrator@10.1.85.107:/media/administrator/data/map_sessions/ \
  <sessions_root>/robot/
R=$PWD; source dev/dev_env.sh && source "$NAV_PY38_ENV"; cd "$R"   # NAV_* paths, Python 3.8 (from the repository)
export OMP_NUM_THREADS=2 UMH_ICP_THREADS=4
python map_session_logger/scripts/session_tool.py info <sessions_root>/robot/<session>
chrt -i 0 nice -n 19 ionice -c3 python umh_map_builder/scripts/umh_map_build.py add --map-root "$NAV_MAP_ROOT" \
  <sessions_root>/robot/<session> --products        # -> the next version, or a report in $NAV_MAP_ROOT/rejected/
python umh_map_builder/scripts/umh_map_build.py info --map-root "$NAV_MAP_ROOT"
deploy/push_to_robot.sh --map LATEST                 # the new version to the robot (+ place database)
```
A rejected session leaves the map as it was, with a report of the reason (few loops with the map, bent map): review it
before `--force`. Short sessions, or indoor-only ones without loops with the map, cannot be placed.
Evaluation of wheel_odom_fix / the EKF of the outing: as in [wheel_odom_fix.md](wheel_odom_fix.md) (`small.npz` extract
of the bag -> `tools/eval_offline.py`, and `/odometry/dead_reckoning` against `/husky_velocity_controller/odom` with
`/odometry/fastlio` as the reference).
