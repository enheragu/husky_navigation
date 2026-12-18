# Changelog

Note: the version is defined in the `<version>` tag of each `package.xml` of this repository; the nine packages
(including [deploy/husky_nav_robot](deploy/husky_nav_robot/package.xml)) carry the same number.

Versioning note: semantic versioning. Minor releases mark visible feature jumps; patch releases cover bugfixes and maintenance updates, including docs/help polish that does not change behavior. Renamed packages, topics, services, launch arguments or session and map formats count as breaking changes. While in 0.x, a minor release may still break them; the entry says so.

## [Unreleased](https://github.com/enheragu/husky_navigation/compare/v0.1.0...main)

- Feature: routes are planned on a confidence map of the campus (`products/navgrid`) instead of a network of lines. Ground the robot drove is safe, the same ground beside it a little less, and it fades faster where the texture or the height changes; paths seen but never driven need permission in the GUI and are driven at 0.3 m/s at most. A map without it still uses the path graph, also available for comparisons (`planner:=graph`).
- Feature: draw a route on the map of the GUI with the mouse or a finger, in one or more strokes (a stroke begun away from the end of the line is joined to it by a dashed segment). The line is a guide: the planner fits it to usable ground, shows in red what is not, and goes round whatever is in the way. «Editar como paradas» turns a drawn route into stops to edit.
- Feature: in the GUI, the right mouse button moves the map instead of marking a point (points are marked from «Marcar»), and Esc leaves marking, picking, drawing or relocalizing before it is the STOP. An urgent card keeps the way out of what the operator was doing.
- Feature: the GUI can be used with a finger on a tablet: held sideways, the map beside the card with buttons of 44 px and the toolbar in one row; held upright, the phone layout. A phone held sideways also gets 44 px buttons.
- Feature: second map with the paths of the whole campus seen only from above (aerial photo, aerial LiDAR with near infrared, OpenStreetMap), in blue in the GUI. Routes use it only with `planner:=air` and the permission for ground not driven; what the robot sees always decides.
- Feature: the autonomy can leave the map and explore. Outside it the position follows the RTK and the LiDAR odometry, and the robot stops when it no longer knows well enough where it is, not at 15 m from the map. On the robot the routes can also use the paths seen only from above (`planner:=air`), always with the permission for ground not driven.
- Feature: an obstacle on the route closes only its place, not the whole path: where there is room the robot passes beside it.
- Feature: the autonomy does not leave the campus: its limits (cadastre) are a red line in the GUI, and destinations outside are refused. By joystick the robot can go out.
- Feature: the map's absolute position comes from the building outlines of the aerial LiDAR (about 1 m); the orthophoto alone was not enough on this campus.
- Feature: new fixed objects, such as a fence, enter the map with the second day that sees them; before, one older run that had seen the gap was enough to erase them.
- Feature: map products are built by default with the options of the current map (close-range surface and step checks, covered areas, objects on driven paths as semi-static, conflicts report); `--products-config` is no longer needed for that.
- Feature: the black box also records the controller's local trajectory (TEB), at 2 Hz.
- Feature: replay on the PC that loses no LiDAR scans however busy the machine is, and a check that rejects an odometry with gaps or jumps before it goes into a map.
- Feature: the GUI can hide the robot's paths and draws the detour in progress, the controller's local plan and, close up, the robot at its real size; the map zooms in further. Marked points stay visible when zooming out, grouped in a number when they are close together. «Volver al lab» always goes to the lab; the handover point kind is removed.
- Feature: the robot parks by itself in the lab at the end of a route («Volver al lab» or a saved route that ends there), backing into its gap slowly, and leaves it by itself at the start of the next one. It stops if anything gets in the way or the position is not precise enough, and the operator finishes with the joystick. Other parking spots can be marked points of kind `aparcamiento`.
- Feature: saved routes and the route in progress can be edited in the GUI: move, add (also in between, with a tap on the line) and remove stops. The saved routes also open inside the «Ir a ▾» menu.
- Feature: the GUI shows over the card, in both views, the speed and its limit with the reason when it goes slowly, what is left, the GNSS quality (RTK fixed, float or none) and whether the map session is being recorded; with two dead-men, which one is held and the speed of each.
- Feature: in the advanced view of the GUI, starting and stopping the robot's software has its own section, apart from what is used in a drive; repeated buttons and texts are removed.
- Feature: the SLAM and the autonomy run as services of the robot, started from the web manager or from the GUI; the autonomy can be stopped and started without losing the localization (new mode `autonomy` of `robot.launch`).
- Feature: the autonomy service drives through its own input of the robot's twist_mux (`/nav/cmd_vel`, below every human input, from husky_manager); `robot.launch` by hand keeps `/cmd_vel` unless `armed_topic:=/nav/cmd_vel`. The pre-flight check warns when that input is missing.
- Feature: the autonomy keeps out of passages with less than 0.95 m between fixed obstacles (`min_free_width_m`): it goes round them, or stops before them and asks for the joystick when there is no way round or it is too long. Narrow places are always computed from the map; the marked-point kind for them is removed.
- Feature: the live layer also keeps, within 5 m of the robot, what the LiDAR sees in 5 cm cubes, including returns from 0.3 m and the low objects seen while approaching (`/nav/live_traversability/near`). The GUI shows it coloured by height in a new layer «LiDAR», off by default and sent only while shown.
- Feature: indoors, a narrow place between 0.80 and 0.95 m no longer always waits for the joystick: the robot measures it with those 5 cm cubes before entering and crosses it at 0.15 m/s if it fits (`fine_min_width`; `0`, robot.launch's default until it is tried on the robot, keeps the old rule). The lab's parking gap measures 0.78 m, so the robot still stops before it.
- Feature: the SLAM recorder of the outings is in the repository (`deploy/record_slam_bag.sh`) and also records the topics of this stack.
- Breaking: every odometry is in `/odometry/`: the robot's pose in the map is `/odometry/global` (was `/localization/odometry`) and FAST-LIO's odometry `/odometry/fastlio` (was `/Odometry`), with its other topics in `/fastlio/`. Earlier bags are still read. Update husky_manager together.
- Breaking: on the robot the code is a git clone in `~/eeha/husky_navigation`, built in `~/nav_ws`, and the maps are in `~/maps/umh`; the data disk only holds what is recorded, and everything works without it. `wheel_odom_fix` goes in the robot's base workspace, started by husky_manager; `robot.launch` no longer starts it.
- Bugfix: the wheel odometry measures again up to 0.6 m/s, where the encoders work: until now it integrated the commanded speed, so a held robot went unnoticed. Faster, where both encoders fail once warm, it keeps the command (0.2 % of error over 2.4 km) and says which encoder is failing. The turn rate is no longer 4 % too high, and the heading comes from the gyro: the yaw of the UM7 turned tens of degrees by itself near buildings, and now it only corrects the drift of the gyro.
- Bugfix: the localization no longer restarts FAST-LIO when messages only arrive late; it did so three times in the first outing, without any data lost, and stayed without a position for minutes.
- Bugfix: «Relocalizar en el mapa» locks in repetitive places such as the lab's parking gap (rows of tables), where the right pose fitted but was refused as ambiguous; a look-alike place inside the area marked by the operator still refuses it. «Relocalizar en el mapa» and «Relocalización global» try at once, also with the robot standing still (before, up to 30 s later).
- Bugfix: started in the lab's parking gap, the localization locks by itself; it could stay lost until the robot was moved, because the global search started a few degrees off.
- Bugfix: FAST-LIO no longer writes debug files at every scan; a busy disk could stop the odometry for 2 s.
- Bugfix: the black box's continuous recording could not start on the robot.
- Bugfix: paths of the graph go around bins and trees instead of over them, optional check against false steps on ramps and uneven ground.
- Bugfix: the driven path network no longer breaks where the robot crossed a wide area away from the graph's centerline, so routes over driven paths reach every driven area, plazas included.
- Bugfix: the graph no longer marks as driven a short link that runs over a bin, a post or a step, and a junction on top of such an object moves beside it; routes could stop there without a way out.
- Bugfix: flat paving beside the paths no longer shows false slopes or rough ground where the map has few ground points (a route across campus could stop halfway on them); the ground seen at close range corrects them.
- Bugfix: out-and-back routes no longer skip the far waypoint, a route ends only when the robot is really at the goal, detours are checked again while driving, the robot waits at every pass through a door, fewer false blockages next to mapped obstacles.
- Bugfix: the session recorder on the robot keeps every keyframe when FAST-LIO runs late; before, it lost most of them (68 of 179, gaps of 11 m). Lost scans are counted in its status.
- Bugfix: map sessions made from SLAM bags take the FAST-LIO poses at their own time; before, a 35 ms shift blurred the map by about 3.5 cm at 1 m/s and up to 1 degree in turns.
- Bugfix: the progress no longer jumps back at the end of a detour, which could start a second one.
- Bugfix: routes avoid passages narrower than about 0.9 m, also those the robot has driven, unless there is no reasonable way round.
- Feature: two speeds for the autonomy: L2 held drives at 0.3 m/s at most, R2 held up to 0.7 m/s (`slow_speed`, `max_speed`; before, 0.2 m/s for everything). Letting go still stops it, and near people, obstacles and narrow places both are equally slow.
- Bugfix: a wall or a hedge of the map beside the path no longer slows the autonomy down to 0.15 m/s; that happened in 17 % of the 11.7 km driven so far by hand.
- Feature: the planner and the controller run at a lower priority than the capture and the localization (`low_priority` in `nav.launch`).
- Bugfix: a destination beside a hedge or a wall moves to where the robot fits, up to 1.2 m; before, it could stop 6 m away, waiting for the hedge to leave.
- Bugfix: after driving the robot somewhere else with the joystick, the autonomy plans again from there to the stops left, instead of going back to the nearest point of the old route.
- Bugfix: routes keep 0.6-0.7 m from bins, trees and other fixed objects where there is room; before, they could pass at 0.45 m.
- Bugfix: resuming after a pause or a detour no longer skips the next waypoint of an out-and-back route or of a sharp turn (over 100°), and a detour that runs back along the route no longer makes the robot drive the same loop again.
- Bugfix: the aerial photo in the GUI covers the whole campus, and the colors of where the robot can go cover the same ground at every zoom; zooming out, they grew and closed gaps.
- Bugfix: every box of the GUI closes with its button, its ✕, a click outside or Esc, and Esc no longer sends a STOP when it closes one. With nothing open Esc is always STOP; after ticking a box or using a list it did nothing.
- Bugfix: holding the STOP button of the GUI down on a phone showed its help instead of stopping; now it stops.
- Bugfix: the help texts of the GUI are short, appear beside the control instead of over it and go away with it; before, they were long native tooltips, some of them repeated or in English. After a long press the next tap is no longer lost, nor a click under a notice.
- Bugfix: the GUI gives the battery in volts; the Husky's percentage stays at 100 % with the battery half used.
- Bugfix: on a phone, «Seguir robot» centers the robot also when the card changes size; the light theme is readable in the sun.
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
