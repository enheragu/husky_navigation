# Changelog

Note: the version is defined in the `<version>` tag of each `package.xml` of this repository; the nine packages
(including [deploy/husky_nav_robot](deploy/husky_nav_robot/package.xml)) carry the same number.

Versioning note: semantic versioning. Minor releases mark visible feature jumps; patch releases cover bugfixes and maintenance updates, including docs/help polish that does not change behavior. Renamed packages, topics, services, launch arguments or session and map formats count as breaking changes. While in 0.x, a minor release may still break them; the entry says so.

## [Unreleased](https://github.com/enheragu/husky_navigation/compare/v0.1.0...main)

- Feature: the map's absolute position comes from the building outlines of the aerial LiDAR (about 1 m); the orthophoto alone was not enough on this campus.
- Feature: new fixed objects, such as a fence, enter the map with the second day that sees them; before, one older run that had seen the gap was enough to erase them.
- Feature: replay on the PC that loses no LiDAR scans however busy the machine is, and a check that rejects an odometry with gaps or jumps before it goes into a map.
- Feature: the GUI can hide the robot's paths and draws the detour in progress. Marked points stay visible when zooming out, grouped in a number when they are close together. «Volver al lab» always goes to the lab; the handover point kind is removed.
- Feature: the SLAM and the autonomy run as services of the robot, started from the web manager or from the GUI; the autonomy can be stopped and started without losing the localization (new mode `autonomy` of `robot.launch`).
- Breaking: on the robot the code is a git clone in `~/eeha/husky_navigation`, built in `~/nav_ws`, and the maps are in `~/maps/umh`; the data disk only holds what is recorded, and everything works without it. `wheel_odom_fix` goes in the robot's base workspace, started by husky_manager; `robot.launch` no longer starts it.
- Bugfix: the black box's continuous recording could not start on the robot.
- Bugfix: paths of the graph go around bins and trees instead of over them, optional check against false steps on ramps and uneven ground.
- Bugfix: out-and-back routes no longer skip the far waypoint, a route ends only when the robot is really at the goal, detours are checked again while driving, the robot waits at every pass through a door, fewer false blockages next to mapped obstacles.
- Bugfix: GUI line between map tiles at half zooms, negative speed when reversing, nav_gui listed twice in the CPU table, FAST-LIO shown at 0 Hz in the simulation.

## [0.1.0](https://github.com/enheragu/husky_navigation/tree/v0.1.0) - 2026-12-04

First release: mapping, localization and autonomous navigation for the Husky A200, developed and tested offline against recorded outings and in closed-loop simulation; not yet run on the robot.

- Feature: lifelong campus map. The robot records one compact map session per run (also made from SLAM bags and multispectral captures); the PC merges sessions into versioned maps (loop closures, GNSS with per-session biases, moving objects removed) and builds the planner's products: elevation and traversability, global costmap, path graph and web map tiles.
- Feature: LiDAR localization in the prior map: FAST-LIO odometry, relocalization, a divergence guard that restarts FAST-LIO, and a localization status (OK, DEGRADED, OUT_OF_MAP, LOST) that navigation obeys.
- Feature: wheel odometry from the wheel velocities and the UM7 yaw, usable despite the left-encoder fault, with a proposed EKF configuration for husky_manager.
- Feature: autonomous routes on the path graph: detours, re-routes, narrow passages, doors and the final heading, on move_base_flex + TEB with a live traversability layer (obstacles, curbs, slopes). Every command leaves through one velocity gate: dry run by default, dead-man trigger, STOP latch, slower near people, never 0.8 m/s or more.
- Feature: navigation web GUI (port 5053, in Spanish) for phone and desktop: campus map, destinations and buildings, saved routes and marked points, STOP, relocalization, modes and arming.
- Feature: black box on the robot: the navigation topics always recorded, the LiDAR packets kept in RAM and one folder per incident, replayable on the PC.
- Feature: deployment as an overlay workspace that leaves the robot's own workspace untouched: push from the PC, an installer that needs no sudo, a read-only pre-flight check on the robot and a pre-deploy check on the PC (tests, map checks, simulation, replay of real outings).
