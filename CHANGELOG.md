# Changelog

Note: the version is defined in the `<version>` tag of each `package.xml` of this repository; the nine packages
(including [deploy/husky_nav_robot](deploy/husky_nav_robot/package.xml)) carry the same number.

Versioning note: semantic versioning. Minor releases mark visible feature jumps; patch releases cover bugfixes and maintenance updates, including docs/help polish that does not change behavior. Renamed packages, topics, services, launch arguments or session and map formats count as breaking changes. While in 0.x, a minor release may still break them; the entry says so.

## [Unreleased](https://github.com/enheragu/husky_navigation/compare/v0.1.0...main)

- Feature: the map's absolute position comes from the building outlines of the aerial LiDAR (about 1 m); the orthophoto alone was not enough on this campus.
- Feature: new fixed objects, such as a fence, enter the map with the second day that sees them; before, one older run that had seen the gap was enough to erase them.
- Feature: map products are built by default with the options of the current map (close-range surface and step checks, covered areas, objects on driven paths as semi-static, conflicts report); `--products-config` is no longer needed for that.
- Feature: the black box also records the controller's local trajectory (TEB), at 2 Hz.
- Feature: replay on the PC that loses no LiDAR scans however busy the machine is, and a check that rejects an odometry with gaps or jumps before it goes into a map.
- Feature: the GUI can hide the robot's paths and draws the detour in progress. Marked points stay visible when zooming out, grouped in a number when they are close together. «Volver al lab» always goes to the lab; the handover point kind is removed.
- Feature: the SLAM and the autonomy run as services of the robot, started from the web manager or from the GUI; the autonomy can be stopped and started without losing the localization (new mode `autonomy` of `robot.launch`).
- Feature: the autonomy service drives through its own input of the robot's twist_mux (`/nav/cmd_vel`, below every human input, from husky_manager); `robot.launch` by hand keeps `/cmd_vel` unless `armed_topic:=/nav/cmd_vel`. The pre-flight check warns when that input is missing.
- Feature: the SLAM recorder of the outings is in the repository (`deploy/record_slam_bag.sh`) and also records the topics of this stack.
- Breaking: every odometry is in `/odometry/`: the robot's pose in the map is `/odometry/global` (was `/localization/odometry`) and FAST-LIO's odometry `/odometry/fastlio` (was `/Odometry`), with its other topics in `/fastlio/`. Earlier bags are still read. Update husky_manager together.
- Breaking: on the robot the code is a git clone in `~/eeha/husky_navigation`, built in `~/nav_ws`, and the maps are in `~/maps/umh`; the data disk only holds what is recorded, and everything works without it. `wheel_odom_fix` goes in the robot's base workspace, started by husky_manager; `robot.launch` no longer starts it.
- Bugfix: the wheel odometry measures again up to 0.6 m/s, where the encoders work: until now it integrated the commanded speed, so a held robot went unnoticed. Faster, where both encoders fail once warm, it keeps the command (0.2 % of error over 2.4 km) and says which encoder is failing. The turn rate is no longer 4 % too high, and the heading comes from the gyro: the yaw of the UM7 turned tens of degrees by itself near buildings, and now it only corrects the drift of the gyro.
- Bugfix: the localization no longer restarts FAST-LIO when messages only arrive late; it did so three times in the first outing, without any data lost, and stayed without a position for minutes.
- Bugfix: FAST-LIO no longer writes debug files at every scan; a busy disk could stop the odometry for 2 s.
- Bugfix: the black box's continuous recording could not start on the robot.
- Bugfix: paths of the graph go around bins and trees instead of over them, optional check against false steps on ramps and uneven ground.
- Bugfix: the driven path network no longer breaks where the robot crossed a wide area away from the graph's centerline, so routes over driven paths reach every driven area, plazas included.
- Bugfix: flat paving beside the paths no longer shows false slopes or rough ground where the map has few ground points (a route across campus could stop halfway on them); the ground seen at close range corrects them.
- Bugfix: out-and-back routes no longer skip the far waypoint, a route ends only when the robot is really at the goal, detours are checked again while driving, the robot waits at every pass through a door, fewer false blockages next to mapped obstacles.
- Bugfix: the session recorder on the robot keeps every keyframe when FAST-LIO runs late; before, it lost most of them (68 of 179, gaps of 11 m). Lost scans are counted in its status.
- Bugfix: map sessions made from SLAM bags take the FAST-LIO poses at their own time; before, a 35 ms shift blurred the map by about 3.5 cm at 1 m/s and up to 1 degree in turns.
- Bugfix: routes avoid passages narrower than about 0.9 m, also those the robot has driven, unless there is no reasonable way round.
- Bugfix: routes keep 0.6-0.7 m from bins, trees and other fixed objects where there is room; before, they could pass at 0.45 m.
- Bugfix: resuming after a pause or a detour no longer skips the next waypoint of an out-and-back route or of a sharp turn (over 100°), and a detour that runs back along the route no longer makes the robot drive the same loop again.
- Bugfix: GUI line between map tiles at half zooms, negative speed when reversing, nav_gui listed twice in the CPU table, FAST-LIO shown at 0 Hz in the simulation.
- Bugfix: the GUI did not start on the robot, which has IPv6 turned off; it now listens on IPv4 only there, with a warning. If its web server fails, the node exits and is restarted instead of running without it.

## [0.1.0](https://github.com/enheragu/husky_navigation/tree/v0.1.0) - 2026-12-04

First release: mapping, localization and autonomous navigation for the Husky A200, developed and tested offline against recorded outings and in closed-loop simulation; not yet run on the robot.

- Feature: lifelong campus map. The robot records one compact map session per run (also made from SLAM bags and multispectral captures); the PC merges sessions into versioned maps (loop closures, GNSS with per-session biases, moving objects removed) and builds the planner's products: elevation and traversability, global costmap, path graph and web map tiles.
- Feature: LiDAR localization in the prior map: FAST-LIO odometry, relocalization, a divergence guard that restarts FAST-LIO, and a localization status (OK, DEGRADED, OUT_OF_MAP, LOST) that navigation obeys.
- Feature: wheel odometry from the wheel velocities and the UM7 yaw, usable despite the left-encoder fault, with a proposed EKF configuration for husky_manager.
- Feature: autonomous routes on the path graph: detours, re-routes, narrow passages, doors and the final heading, on move_base_flex + TEB with a live traversability layer (obstacles, curbs, slopes). Every command leaves through one velocity gate: dry run by default, dead-man trigger, STOP latch, slower near people, never 0.8 m/s or more.
- Feature: navigation web GUI (port 5053, in Spanish) for phone and desktop: campus map, destinations and buildings, saved routes and marked points, STOP, relocalization, modes and arming.
- Feature: black box on the robot: the navigation topics always recorded, the LiDAR packets kept in RAM and one folder per incident, replayable on the PC.
- Feature: deployment as an overlay workspace that leaves the robot's own workspace untouched: push from the PC, an installer that needs no sudo, a read-only pre-flight check on the robot and a pre-deploy check on the PC (tests, map checks, simulation, replay of real outings).
