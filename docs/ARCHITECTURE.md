# Architecture

## Goal
Autonomous routes on the UMH campus (indoor, outdoor, mixed, trees; paved paths; people, palms): the operator picks a
destination or a route on a web map, and the robot plans along known paths and avoids obstacles.

## Layers
1. **Odometry**: FAST-LIO (Ouster points + Ouster IMU at 100 Hz) and `wheel_odom_fix` (encoders when
   slow, command when fast + UM7 gyro; the controller's odometry is unusable while the encoders are faulty).
2. **Localization** (`lidar_localization`): FAST-LIO odometry + relocalization in the prior UMH map (the only
   `map->odom` publisher), and a divergence guard (jumps, impossible speeds, vertical runaway, data gaps) that restarts
   FAST-LIO and relocalizes. The robot's robot_localization EKF smooths `odom->base_link` and carries the pose while
   FAST-LIO restarts. Contract: `/localization/status` OK / DEGRADED / OUT_OF_MAP / LOST; the navigation stops on
   LOST and OUT_OF_MAP and slows down on DEGRADED. Outside the map the position goes on with RTK and odometry, and OUT_OF_MAP
   means that it is no longer good enough.
3. **Map** (`map_session_logger` + `umh_map_builder`): every run stores compact keyframes (downsampled scans, poses,
   GNSS, time; ~30 MB/km at 0.2 m voxels, ~11 at 0.3 m, ~5 at 0.5 m); a FAST-LIO restart closes the session and starts
   a new one. Sessions can also be generated offline from bags and from the multispectral captures
   ([map_session_logger.md](map_session_logger.md)). The builder merges sessions into a versioned UMH map: inter- and
   intra-session loop closures, GNSS priors weighted by quality with a constant bias per session and GNSS group,
   dynamic-object removal. Products: global point map (tiles), georeference (ENU origin, optional absolute anchoring
   `T_etrs89_map`) and, in `<version>/products/` (derived data, rebuilt with `umh_map_build.py products`): 2.5D
   elevation / traversability tiles, global costmap (map_server PNG + YAML), path graph (centerlines + widths;
   GeoJSON + YAML), `web/` (GUI tiles z16-19, small graph GeoJSON, offline OSM GeoJSON from the cached Overpass
   extract `<map_root>/cache/osm_overpass.json`). See [umh_map_builder.md](umh_map_builder.md),
   [traversability_and_paths.md](traversability_and_paths.md), [nav_gui.md](nav_gui.md).
4. **Planning / control** (`nav_bringup`): global = route on the path graph (coarse corridor, OSM-indicated; the
   planner lives in `umh_map_builder.routing`, `nav_bringup` only wraps it), shaped inside the static configuration
   space of the map version; local = move_base_flex + TEB on costmaps fed by the live 2.5D layer (geometry only:
   obstacle, step / curb, slope, roughness, ledge; standard ObstacleLayer fed with marking / clearing clouds). The
   surface class (experimental reflectivity / roughness rule grown from driven cells; cameras not used yet) is only in
   the static global costmap. A route manager (graph routes, corridor detours, re-routing, narrow passages, doors,
   localization gating) drives move_base_flex, and a velocity gate (the single place where autonomy commands are capped
   and zeroed) sits between move_base_flex and twist_mux. Near unexplained obstacles (live obstacles more than 0.5 m
   from static-map structure, for example people) within 3 m of the footprint the speed is capped at 0.3 m/s (the
   route manager computes it, the gate applies it). Velocity path: dry run by default to `/nav/cmd_vel_dryrun`; armed
   (a dead-man is required) to `/nav/cmd_vel`, the autonomy's own twist_mux input, in the autonomy unit, and to
   `/cmd_vel` in a robot.launch by hand unless `armed_topic:=/nav/cmd_vel`
   ([husky_manager_integration.md](husky_manager_integration.md)). The gate also
   holds the STOP latch (GUI or optional joystick button; released only explicitly: «Reanudar» in the GUI, its
   service or the optional resume button) and the run-time arming. Dead-man = L2 (slow) or R2 (fast) held with fresh `/joy` messages (a
   controller silent for more than 0.5 s counts as released); L2 released = route HELD, it continues on the next
   press; joystick takeover (L1 + stick) = route PAUSED, it continues on a fresh L2 press or «Reanudar»; every resume
   rejoins the route ahead. See [nav_bringup.md](nav_bringup.md).
5. **Mission / UI** (`nav_gui`, [nav_gui.md](nav_gui.md)): navigation web page (port 5053, Flask-SocketIO + Leaflet,
   same look and JS core as the cameras GUI), linked from the husky_manager web manager like the cameras GUIs: map (UMH tiles, traversability, graph,
   offline OSM layer), live pose / route / local occupancy, tap-to-go, routes, building search, marked points,
   relocalization, modes, arming, big STOP, "why is it stopped" details, black-box incidents. OSM is display and goal
   picking only; routes always come from the path graph. The GUI is not a safety device: missions continue if the
   browser disconnects.

## Packages (one catkin package each)
| package | role | robot |
|---|---|---|
| `husky_nav_replay` | offline harness: rebuilds `/ouster/points` + `/ouster/imu` from recorded packets (same fields / frames / stamps as ouster_ros 0.5.2 on the robot) ([husky_nav_replay.md](husky_nav_replay.md)) | NO (dev only) |
| `ouster_ros` (in `dev/ouster_ros_stub`) | messages-only stub for the recorded packet topics ([../dev/README.md](../dev/README.md)) | NO (dev only) |
| `wheel_odom_fix` | `/odometry/wheel_fixed` from `/joint_states` (encoders or command) + `/imu/data` yaw | yes |
| `lidar_localization` | FAST-LIO bringup / config, relocalization, divergence guard | yes |
| `map_session_logger` | keyframe recorder per run | yes |
| `umh_map_builder` | offline multi-session map builder + products (elevation, traversability, costmap, path graph) + route planner | PC / robot while charging; route planner on the robot |
| `nav_bringup` | live traversability layer, move_base_flex + TEB + costmaps, route manager (ROS API used by the GUI), velocity gate | yes |
| `nav_gui` | navigation web GUI (port 5053) | yes |
| `husky_nav_robot` (in `deploy/`) | robot launch with modes record / localize / nav + pydeps env hook | yes |
| `nav_blackbox` | black box: light rosbag of the navigation always on, RAM ring of the Ouster packets, one folder per incident (STOP, takeover, FAILED, long BLOCKED, LOST, FAST-LIO divergence, button / service); PC tool to replay an incident in the simulation or the shadow harness ([nav_blackbox.md](nav_blackbox.md)) | yes |

## Odometries
Every pose estimate the robot publishes as `nav_msgs/Odometry` is in `/odometry/`, named after what it estimates or
fuses; the driver's raw wheel odometry stays in `/husky_velocity_controller/odom`.

| topic | what it is | fuses | frame | published by |
|---|---|---|---|---|
| `/odometry/global` | **the robot in the map**, the pose to use for navigation: no drift while localized | `/odometry/fastlio` + registration of the scan against the map | `map` | `lidar_localization` (`slam` service) |
| `/odometry/fastlio` | LiDAR odometry: smooth, drifts slowly, starts at zero in each run | Ouster points + Ouster IMU | `camera_init` (pose of `os_imu`) | FAST-LIO (`slam` service) |
| `/odometry/combined` | position in the campus without a map, meters of error; the one the captures store | `dead_reckoning` + `gps_aided` | `odom`, jumps with GNSS | husky_manager `ekf_se_map` |
| `/odometry/dead_reckoning` | local motion for control; TF `odom->base_link` | `wheel_fixed` | `odom` | husky_manager `ekf_se_odom` |
| `/odometry/wheel_fixed` | wheel odometry without the encoder faults | encoders up to 0.6 m/s, command above + UM7 gyro | `odom` | `wheel_odom_fix` |
| `/odometry/gps_aided` | the GNSS fix as a position | GNSS | `odom` | husky_manager `navsat_transform` |

`/odometry/global` does not average the wheels or the GNSS in: they are checks (divergence, where to relocalize),
because without RTK their error is far larger than the registration's. Without a localization (LOST) it is not
published. FAST-LIO's other outputs are in `/fastlio/`. Bags recorded before 2026-12 have the first two as `/localization/odometry` and
`/Odometry`: read odometries with `map_session_logger.odometry_bag`, which accepts both names.

## Conventions
- ROS1 Noetic. Python must run on **Python 3.8** (robot) and 3.12 (development environment): no `match`, no `X | Y`
  types, no 3.9+ standard library APIs. Keep algorithms in plain Python / C++ modules separate from the ROS wrappers
  (this eases a later ROS2 / Nav2 port).
- Topics on the robot: `/ouster/points` (frame `os_sensor`, per-point `t` ns), `/ouster/imu` (`os_imu`),
  `/imu/data` (UM7, 20 Hz, orientation_in_robot_frame), `/joint_states`, `/husky_velocity_controller/odom`,
  `/gnss/fix`, `/gnss/nmea_sentence`, `/odometry/{dead_reckoning,combined,gps_aided}`.
- FAST-LIO extrinsics (os_sensor in os_imu, from the Ouster metadata): R = I, T = [-0.006253, 0.011775, -0.007645] m.
  FAST-LIO `/odometry/fastlio` is the os_imu (body) pose at its own stamp (offset 0, measured); trajectory time offsets
  stay a per-source parameter (KISS-ICP poses need one). FAST-LIO is the only odometry; the kiss-icp library is used only for its ICP
  registration (relocalization, map builder).
- GNSS antenna lever arm from os_sensor, in base_link axes (URDF, checked with RTK): (+0.359, 0, -0.474) m; apply it when comparing with
  or fusing GNSS. NavSatFix covariance 13-676 m² (σ ≈ 5 m, no RTK); no fix during the first 5-6 min of a cold start.
  Do not use raw GNSS altitude (σ_up 16-32 m): the map builder uses it only with a vertical bias per session and GNSS
  group anchored on the reference DTM (the 2026 receiver comes out -1 to +0.2 m, the 2024 RTK 28-31 m high;
  [umh_map_builder.md](umh_map_builder.md)).
- TF: `map->odom` only from `lidar_localization`; on the robot `ekf_se_map` must keep `publish_tf: false` (its TF is
  currently remapped to `/tf_redundant`) and no EKF may use `world_frame: map`.
- `map` frame = the local ENU plane at the `enu_origin` of `maps/umh` (`georef.yaml`; set by v0001 and kept by every
  later version). `umh_map_build.py add` re-anchors each new version rigidly to its parent, but loop closures still
  reshape the map locally (v0001 to v0002 moved points up to 3.4 m / 1.8°), and a full build with GNSS biases moves
  it by meters (v0002 to v0005: 1.2 m up, ~1.5 m horizontally). Map coordinates are therefore stable only to a
  few meters: store routes as lat/lon or path-graph edge sequences and re-snap them to the current version; map-frame
  data (marked points, reference routes) of a version are in its `annotations/`. Map-frame lat/lon (what the GUI and
  the products use) inherit the sessions' GNSS errors (v0002: ~2.7 m); absolute ETRS89 = `georef.yaml`
  `T_etrs89_map` when accepted (`umh_map_builder.geodesy.Georef`).
- Map annotations (points marked in the GUI: entrances, doors, narrow passages, the lab) live with the map in
  `<map_root>/annotations/pois.json`, shared by every version and anchored on keyframes so that a build can re-project
  them (`umh_map_builder.annotations`); `deploy/push_to_robot.sh` merges the robot and PC copies by id.
- Wheel speed scale 0.944 (`wheel_odom_fix` `speed_scale`: the wheels over-read ~6 %, measured against the LiDAR
  odometry on straight segments).
- Autonomy velocity path: move_base_flex publishes on `/cmd_vel` by default (= twist_mux `external`, priority 1): it
  is remapped (`/nav/cmd_vel_raw`, where the route manager also drives the parking maneuvers) so that only
  `nav_bringup`'s velocity gate reaches twist_mux (through its own input
  `nav/cmd_vel` in the autonomy unit). The robot's twist_mux: joystick 10 (enable button 4, turbo 5), keyboard 9,
  interactive marker 8, `nav/cmd_vel` 5 (husky_manager), `cmd_vel` 1, `e_stop` lock 255. Never run husky_manager's old
  `nav.launch` together with nav_bringup (its move_base also publishes `/cmd_vel`). The gate rejects a configured
  `max_speed` of 0.79 m/s or more.
- For navigation, `lidar_localization` `~transform_tolerance` >= 0.3 s (with 0.1 s, the node default, TEB fails on a
  stale `map->odom`).
- Never publish `/e_stop` for an autonomy stop (it also locks out the joystick). Joystick (DS4 via ds4drv
  `xpad_wireless`, `/joy_teleop/joy`): L1 = button 4 (teleop enable), R1 = 5 (turbo), left stick axes 0/1, L2 = axis 2,
  R2 = axis 5 (triggers rest at +1; L2 slow / R2 fast autonomy); the dead-man rule needs joy_node's autorepeat (20 Hz measured).
- Sensor metadata identity (for maps and sessions): `calib_sha256`, the hash of the calibration keys of
  `ouster_metadata.json` (beam angles, transforms, mode, serial, firmware; UDP ports, hostname and status are
  ignored; `map_session_logger.sensor`).
- Known data issues: the controller's wheel odometry is corrupted at ~1 m/s by the left-encoder fault (since at least
  March 2026); the UM7 rate-gyro bias warms up to ~+0.003 rad/s (its yaw does not drift, but it is no compass: [wheel_odom_fix.md](wheel_odom_fix.md#the-um7-yaw-is-no-compass); its reported gyro
  variance is too small for that bias); the Ouster gyro z has a -0.0067 to -0.0089 rad/s bias (≈ -0.43 °/s): never
  fuse `/ouster/imu` yaw rate in a plain EKF; the Ouster accelerometer has a ~0.24 m/s² horizontal bias
  (≈ 1.4° of fake tilt; the map builder estimates it per session). The map has ghost ground layers at range and
  mirror floors indoors (polished floors, 0.5-2.6 m below). In the maps up to v0008 base_link sits 0.074 m above the
  mapped ground instead of 0.132 m: their sessions have the LiDAR 5.5 cm too high in the URDF (corrected 2026-12-16).
- The robot's services, their launch lines and sudo rules are in `test_utils` and `husky_manager`; how this stack fits in
  them, and what is still to change on the robot: [husky_manager_integration.md](husky_manager_integration.md).

## Deployment
A git clone built in a catkin overlay of its own (`~/nav_ws`), chained on `husky_noetic_ws`, which holds only
`wheel_odom_fix`. `robot.launch` is run by the robot's `slam` and `autonomy` services or by hand. `husky_nav_replay` and
`dev/` are never built there. Details: [deployment.md](deployment.md); outing plan:
[robot_runbook.md](robot_runbook.md).

## Development environment
See [../dev/README.md](../dev/README.md).
