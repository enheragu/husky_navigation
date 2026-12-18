# nav_bringup

Planning and control on top of the localization layer: a **live local traversability layer** (Ouster scans -> costmap
obstacles), **move_base_flex + TEB** on costmaps, a **route manager** (routes on the map's navigation grid, corridor,
detours, re-routing, localization gating; ROS action / services / GeoJSON for the web GUI) and a **velocity gate** in front of the
robot's twist_mux. Algorithms are plain Python 3.8+ modules (`src/nav_bringup/`, no ROS); the nodes are thin rospy
wrappers. Status: validated offline on the 2026-11-30 bags (shadow mode) and in a kinematic closed-loop simulation;
**not yet run on the robot** (see the [first robot test plan](#first-robot-test-plan)).

```
/ouster/points ────┐
/odometry/fastlio ─┼─> live_traversability ──obstacles/clearing (PointCloud2)──> costmaps (global: static product +
/imu/data ─────────┘       (umh_map_builder cores)  └─grid (OccupancyGrid, odom)──┐   live + inflation; local: live +
                                                                                  │   corridor wall + inflation)
GUI / CLI ──FollowRoute action──> route_manager ──exe_path──> move_base_flex (TEB) ──/nav/cmd_vel_raw──> cmd_gate
          <─status / GeoJSON──   (navigation grid)                ^ corridor (OccupancyGrid)            │ /nav/cmd_vel
/localization/status ──────────────> route_manager, cmd_gate                                           v
/joy_teleop/cmd_vel ───────────────> route_manager (pause), cmd_gate (zero)               robot twist_mux (joy wins)
```


## Live traversability layer (`live_traversability_node`, `live_layer.py`)

**Input and frame.** `/ouster/points` (every 2nd scan = 5 Hz, `process_every`; every 2nd of the 1024 columns,
`col_step`), deskewed per column with the FAST-LIO poses (`/odometry/fastlio`, interpolated between the scan start and
end) and accumulated in FAST-LIO's `camera_init` frame (6-DoF, locally drift-free). The frame is leveled once per
FAST-LIO run with the UM7 roll / pitch (`/imu/data`): `camera_init` is the IMU attitude at FAST-LIO's start, so after a
restart on a ramp it is tilted. The layer does not use `/fastlio/cloud_registered`, which the robot's FAST-LIO
configuration publishes downsampled to 0.5 m (too coarse for curbs), with a 1 m blind radius and every 4th point. It
does not use the 2D EKF `odom` frame either: that frame has no roll / pitch / z, so scans accumulated in it would be
mis-leveled on slopes. A FAST-LIO restart (jump or gap in `/odometry/fastlio`) resets the layer.

**Memory.** Voxels of 0.2 m (the products' grid, same lattice) x 5 cm (point count, z sum, scans that hit them, last
hit), kept within window / 2 + 4 m of the robot and for 300 s. The ground under and just around the robot is never
visible (the lowest beam reaches the ground 2.3 m away), so the memory is what keeps curbs and low objects that the
robot approaches.

**Moving objects.** Each new scan removes the voxels it sees through. From the range image of the scan (128 rings x 256
azimuth bins, ring elevations measured from the scan), a voxel above the ground is "seen through" when no pixel of its
3 x 3 neighborhood returned at or before it (+ max(0.3 m, 2 %)) and at least 3 returned behind it; pixels without a
return are neutral. Two consecutive scans without a hit remove it. The image uses all returns, also those beyond the
20 m stored range. Both choices are needed to clear the trails of people walking with the robot (the operator next to
it): without them the trail stays in memory, and on the tree-lined night segment ([Validation](#validation)) 50
updates would have blocked the driven path instead of 0. Objects that went out of sight (inside the near blind zone,
behind others) stay.

**Classification.** Every 2nd processed scan (2.5 Hz, `update_every`) the 24 x 24 m window (`layer/window_m`) goes
through the products' cores unchanged ([traversability_and_paths.md](traversability_and_paths.md)):
`elevation.elevation_layers` (ground traced from hints = the robot footprint swept along the last 15 m of its path +
virtual hints on the base plane within 2.6 m that bridge the blind zone and are reset to unknown unless scanned ground
confirms them; body band 0.10-1.25 m above the ground = obstacles, above = overhang: canopy, lintels) and
`traversability.classify` (obstacle >= 0.15 m with >= 3 points, step > 0.08 m / 0.12 m over 0.4 m, slope > 15 deg,
roughness > 0.08 m). Live overrides: `ground_merge_m` 0.08 (raw points: a curb face must not lift the cell's ground),
surface rule off (ground cover is the static map's job: non-paved is lethal there and the corridor keeps the robot on
the paved path). **Negative obstacles**: a return lying >= 0.25 m below the last *observed* ground cell its ray passed
over, with only unobserved cells in between, marks the 0.4 m of unobserved cells after that edge as lethal (ledges,
stairs down, the far side of a high curb). A ray that went below observed ground is a mirror image (polished floors)
and is ignored; edges more than 6 m away are not marked, and the rule is suspended under a ceiling (overhang < 5 m
above the robot).

**Fine near zone** (`layer/near_*`, `nav_bringup/near_cloud.py`; `near_enable` true). Around the robot the same scans
also go into 5 cm voxels (x and y the mean of their points): the body band, 0.10-1.25 m over the floor (the last
classification's ground, else the plane of the robot's base), within `near_radius_m` (5 m), with the returns from
`near_min_range_m` 0.3 m on instead of 0.5 m. Parked in its gap the sensor returns the wall behind at 0.52 m and the
furniture at 0.37-0.6 m; driving outdoors nothing returns within 1 m, so the robot's body is invisible to it and only
its footprint + 2 cm is cut (`near_self_box`; points there are of something the robot stands under). Every 2nd processed
scan (`near_every`: 2.5 Hz, 1.7 Hz with robot.launch) adds its points; every scan runs the visibility test of the 0.2 m
voxels on the voxels it did not hit, with a 0.1 m margin instead of 0.3 m (someone who stood close to a wall would
stay); with the test every 2nd scan too, the lowest voxels of a person who left 2 m ahead fell below the lowest beam
before their second miss. Voxels under the robot's footprint are dropped (it stands there). A voxel hit by 2 scans or
more (`near_min_scans`: single-scan noise, mixed pixels at edges) is published on `~near` (PointCloud2 in `odom`, x y
and the height over the floor as z, with the classification: 2.5 Hz). It keeps the low objects the robot saw while
approaching and then lost below its view (lower than ~0.7 m beside the robot). Measurements on the cloud
(`near_cloud.py`, ROS-free): `free_width` across a line or a straight motion, `widths_along` a path, `clearance` of the
footprint along poses, and the same with the robot's outline by height (`PROFILE`: the whole footprint up to 0.5 m, the
top plate being at 0.42 m; above it a 0.5 x 0.4 m mast with the sensors, an estimate to be measured on the robot). Desk
tops 0.7 m high reach within 3 cm of the chassis where the robot parks: with the whole footprint at every height that
gap would measure 0.72 m.

Measured on the 2026-12-16 bags (offline, `tools/live_layer_offline.py --near-out`): 20 000-37 000 voxels in the lab;
the robot's own parking gap from inside 0.78 m at its back (low band, 0.37 m and 0.40 m from the robot's axis) and
0.88 m towards the opening, the same 0.89 m at the opening from 3 m away while approaching. CPU: 0.09-0.10 core on
the development PC at nav.launch's rates, ~0.06 at robot.launch's ([CPU](#cpu)).

**Close-range surface option** (`layer/surface_close`, default false). Per processed scan the node also reads the
full-resolution ground rows of the organized cloud (beams that reach the ground within 6.5 m), deskews them per column
and feeds `map_session_logger.surface.scan_cells` (the session logger's code: range-normalized reflectivity and ring
texture per 0.2 m cell at 2.5-6 m, skipped while standing). The window's per-cell medians
(`umh_map_builder.surface_map.rasterise`) go through the absolute tests of the products' close-range surface rule only
(`surface_close_absolute_only`: texture > 3 mm or reflectivity > 10.5 with >= 8 observations -> unpaved, lethal;
[traversability_and_paths.md](traversability_and_paths.md#surface-traversabilitysurface_layer)). There is no growth
and no uncertain cost online: lawns and beds next to the robot become lethal even where the static map has no
close-range data (a map without the surface stream, or a garden changed since). Cost, measured on the development PC
with real full-resolution night scans of the tree-lined path: 15-20 ms per surface scan at 2.5 Hz (48 ground rows x
1024 columns: deskew + cells) and +19-33 ms per classification (window medians), that is **+0.09-0.15 core** (0.65-0.81
against 0.56-0.66 core for the layer); expect ~0.15-0.25 core on the robot. Agreement with the static map's
close-range layers (two sessions pooled) within 8 m: of the live unpaved cells 62 % are static close-range unpaved,
28 % static paved-like (borders, single-pass medians), 78 % static unpaved overall; the live layer marks 31 % of the
static close-range unpaved cells (one pass, >= 8 observations needed). Off by default: not yet tested on the robot.

**Outputs and why standard costmap_2d layers.** `~obstacles` (PointCloud2 in base_link, stamped at the scan end: 4
points per lethal 0.2 m cell, so a 0.1 m costmap is covered; with `~near_costmap`, a cell within 4.7 m whose only reason
is a body-band obstacle and that holds near points gives those points instead, one per 5 cm column: the obstacle's
surface rather than points at +-5 cm of the cell centre; steps, slopes and drops keep their cells; on the lab bags
14 ms per classification and 2.3 x the points; in the simulator's lab drive the same path and clearance; off by
default: not driven on the robot) and `~clearing` (one point per known traversable cell)
feed a stock `costmap_2d::ObstacleLayer` (marking / ray-trace clearing, `sensor_frame: base_link`) in both costmaps;
`~grid` (OccupancyGrid in odom: 0 free, 100 lethal, -1 unknown) feeds the route manager; `~stats` (String JSON) holds
the timings. No C++ plugin: all 3D reasoning happens in the node, the clouds are small (a few thousand points),
ObstacleLayer handles the TF into `map` (global costmap) and `odom` (local costmap), and both are apt packages on the
robot; a custom plugin would add a C++ build to maintain for no extra information. A StaticLayer fed by the
OccupancyGrid would work in the rolling local costmap only: in the non-rolling global costmap it resizes the whole
costmap to the message.

## move_base_flex, TEB, costmaps (`config/`)

- `mbf_costmap_nav` (`config/mbf.yaml`): controller TEB, planner `global_planner` (only for get_path / move_base; routes
  come from the route manager), no recovery behaviors (the route manager decides), `force_stop_on_cancel`. exe_path fails after
  `controller_patience` 3 s without a valid command (2 retries). A second controller, `TebAlign` (the same TEB
  parameters through a YAML anchor in `teb.yaml`, `yaw_goal_tolerance` 0.12 instead of 3.1), is used only for the final
  turn in place at the goal (route manager `~align_controller`); a third, `TebNarrow` (`min_obstacle_dist` 0.12 m
  instead of 0.2, `inflation_dist` 0.2, max 0.25 m/s, 0.4 rad/s, via-points every 0.25 m with weight 10), for narrow
  passages and doors (route manager `~narrow_controller`). The live layer marks 0.2 m cells by points at +-5 cm of
  their centers, so an obstacle's surface can be ~0.1 m nearer than the nearest point: with 0.08 m the simulated robot
  brushed a box in the lab corridor (2.5 cm, 0.2 m/s). **mbf publishes `cmd_vel` on its public node handle (=
  `/cmd_vel`, the robot's twist_mux input)**: `nav.launch` remaps it to `/nav/cmd_vel_raw`, so only the gate publishes
  to the robot.
- **Global costmap** (`map`): StaticLayer on `products/costmap/global_costmap` (raw semantics, published latched on
  `/nav/route_manager/global_costmap` by the route manager, which resolves `LATEST`), the live ObstacleLayer, inflation
  0.9 m.
- **Local costmap** (`odom`, rolling 10 x 10 m, 0.1 m): live ObstacleLayer, corridor keep-out wall (StaticLayer on the
  route manager's `~corridor`, `use_maximum`), inflation 0.6 m. The static product is not in the local costmap: its
  artifacts on driven paths (1.2 % of the driven cells blocked, for example the double ground layer at (-102, 38), door
  thresholds) would stop the controller; the corridor (the walkable static c-space around the route, below) keeps TEB
  on the mapped paved path.
- **TEB** (`config/teb.yaml`) rather than DWA or a pure-pursuit follower: the Husky is a skid-steer robot driven as a
  differential drive (pivot turns allowed, no lateral motion, `weight_kinematics_nh` 1000, forward preferred,
  reverse <= 0.2 m/s). TEB optimizes a timed trajectory that follows the corridor path (via-points every 0.5 m) and
  keeps a clearance to the costmap obstacles with the exact rectangular footprint (polygon model, `min_obstacle_dist`
  0.2 m), which narrow corridors (p10 widths 0.9-1.3 m on driven edges) need; DWA samples velocities without a horizon
  and handles narrow passages and pivoting poorly. Homotopy-class planning is off (CPU; detours come from the route
  manager). Max `max_speed` (0.5 m/s; 0.7 on the robot), 0.6 rad/s; odometry `/odometry/wheel_fixed` (right despite the encoder faults).

## Launch (`launch/nav.launch`)

Everything runs in the namespace `/nav` except `move_base_flex`. robot.launch (`mode:=nav`) passes its own values for
most of these ([deployment.md](deployment.md)).

| argument | default | |
|---|---|---|
| `map_root`, `map_version` | `/home/administrator/maps/umh`, `LATEST` | the map version of the route manager |
| `planner` | `""` | `grid` (the version's navigation grid), `air` (the same plus the paths known only from above) or `graph` (its path graph); empty: `config/route_manager.yaml` (`grid`) |
| `cmd_vel_out` | `/cmd_vel` | the gate's output when armed (twist_mux "external", priority 1; proposal `/nav/cmd_vel`) |
| `armed`, `cmd_vel_dryrun` | `true`, `/nav/cmd_vel_dryrun` | `armed:=false`: the gate publishes to the dry-run topic, which nothing listens to (robot.launch: `false`) |
| `allow_arm`, `no_deadman` | `false`, `false` | arming at run time (`/nav/cmd_gate/set_armed`); run-time arming without a dead-man |
| `shadow` | `false` | the gate publishes `/nav/cmd_vel_shadow`; the route manager and the gate ignore the joystick |
| `deadman_button`, `deadman_axis`, `deadman_axis_threshold` | -1, -1, -0.5 | autonomy dead-man (-1: none; robot.launch: axis 2) |
| `deadman_fast_button`, `deadman_fast_axis`, `slow_speed` | -1, -1, 0.3 | second dead-man, up to `max_speed`; the first one then drives at `slow_speed` at most (robot.launch: axis 5) |
| `stop_button`, `resume_button` | -1, -1 | joystick STOP latch / resume held 1 s (-1: none) |
| `max_speed` | 0.5 | route manager, TEB (`TebLocalPlannerROS`, `TebAlign`) and gate (robot.launch: 0.7) |
| `near_speed`, `near_slow_m` | 0.3, 3.0 | speed cap near unexpected obstacles (0: off) |
| `shape`, `narrow_mode`, `doors` | `true` | route shaping, narrow-passage mode, door behavior |
| `fine_min_width` | 0.80 | indoor narrow places measured at least this wide by the live layer's near zone are crossed (0: none, as before; robot.launch: 0 until tried on the robot) |
| `near_costmap` | `false` | near the robot the costmaps get the live layer's 5 cm points instead of its 0.2 m cells |
| `local_costmap_res` | 0.1 | local costmap resolution |
| `annotations` | `""` | doors; empty: `<map_root>/annotations/pois.json` |
| `live_layer`, `mbf` | `true` | start the live layer / move_base_flex |
| `odom_topic` | `/odometry/wheel_fixed` | TEB's odometry |
| `live_process_every`, `live_update_every`, `live_window_m` | 2, 2, 24.0 | live layer load (robot.launch: 3, 2, 20) |
| `low_priority` | `nice -n 5` | prefix of the live layer, the route manager and move_base_flex: when the CPU is short, the capture, the localization and `cmd_gate` go first (`cmd_gate` stops the robot when the commands or the live layer are late). `nice -n 0`: the same priority for all |

## Route manager (`route_manager_node`, `grid_router.py`, `route_core.py`, `mission.py`)

**Routes.** Always re-planned on the *current* map version (map coordinates move by a few meters between versions):
- waypoints (lat/lon, map xy, GeoJSON points): leg by leg, each moved to the nearest usable ground (<= 15 m; the
  refusal names the point: `no route: waypoint 2 is 61.1 m from the usable ground (max 15.0)` / `the robot is ...`); the
  GUI snaps clicks with the same rule beforehand (`GridRouter.snap`; points up to 100 m away are moved onto that ground
  and flagged, [nav_gui.md](nav_gui.md)) and sends points on it. A point on usable ground stays where it is, unless the
  robot would touch something there with some heading: then it moves to where it has 0.7 m all round (`goal_room_m`), if
  that is at most 1.2 m away (`goal_room_reach_m`). Map xy
  waypoints are taken in the current version's frame;
- a line (GeoJSON LineString drawn on the OSM map, or the geometry of an edge sequence of the path graph, recorded with
  this or another version): map matching = cheapest route that stays near the line (cost x (1 + (distance / 3 m)^2),
  never farther than 20 m);
- a line drawn by hand in the GUI (the same GeoJSON with the property `drawn`): **orientative**. It becomes a stop every
  40 m (`line_piece_m`) on the usable ground next to it, kept in the order of the drawing, and between two stops the
  route prefers to stay near the line (free up to 1.5 m, at most 6 m away, 20 m when there is no other way). Where the
  line crosses something the route goes round it; a stop that a closed zone took, or that only leads into a dead end,
  is dropped.

**Planner** (`grid_router.py`; costs in `GRID_DEFAULTS`, route_manager.yaml `routing:`). The version's navigation grid
(`products/navgrid`, [umh_map_builder.md](umh_map_builder.md)) gives every 0.2 m cell the confidence (0-100) that the
robot can drive with its center there. A route uses cells from `known_min` on, or from `use_min` on when ground that was
seen but not driven is allowed (`allow_inferred`); below `use_min`, never.
- *Two scales.* Whether the robot fits is decided on the cells. A coarse node is a connected component of usable cells
  inside a block of 4 x 4 cells, and two nodes are linked when two of their cells touch. So a gap one cell wide keeps
  its own node, the two sides of a wall never share one, and two cells are joined on the coarse graph exactly when they
  are joined cell by cell. The route is searched from both ends on the coarse graph; the nodes that lie on routes at
  most 5 % + 4 m costlier than the best one are the band in which it is searched again cell by cell, in 16 directions.
- *Cost* per meter: 1 + what the ground lacks. Confidence: up to 0.15 at `known_min` (small, so that routes do not repeat
  the passes the robot drove), 0.65 to 1.65 on ground seen but not driven. Clearance: up to 2.0 closer than 1.2 m to
  non-traversable ground. A passage with less than about 1.1 m of free width: 4.0, so that a route takes such a squeeze only
  when there is no reasonable way round. Slope: 0.5 per 15 deg.
- *Smooth.* The cell path is pulled straight where the straight line is not costlier, and its corners are rounded.
- *Limits of the campus.* The grid holds confidence 0 outside the perimeter and up to 1.5 m inside it. Routes, their
  shaping, the detours and the connectors stay on cells with confidence, and a robot that stands off them (for example on
  the margin of a path) drives straight to them over at most 1.2 m (`approach_max_m`); farther away it is refused. So
  nothing takes the robot across the limit, also when the joystick took it out. A waypoint outside the perimeter
  (`products/web/perimeter.geojson`) is refused (error kind `outside`).

Loading takes about 3 s; the node uses about 1 GB (peak 1.4 GB) with v0008; a route, 0.1-0.5 s of one core of the development PC, plus its shaping. With
`planner: graph` the node plans on the version's **path graph** (`route_core.GraphRouter`, the center lines of
`umh_map_builder.routing`), the baseline the grid is compared with: waypoints are snapped to the nearest usable edge, and
inferred (not-yet-driven) edges need the same permission as seen ground. A map version without a navigation grid is
planned on its graph (warning at start-up; `~status` `planner`).

`planner: air` (the default of the robot's `robot.launch`) plans on `products/navgrid_air`: the same grid plus the paths known only from above (aerial
photo, aerial LiDAR and OSM), all over the campus. That ground is named `air`, needs the same permission as ground seen
but not driven and is driven at the same reduced speed.

**Closed zones.** What a route has to avoid besides the map is a zone: the live obstacle that blocks it (its cells and
those joined to them by gaps the robot does not fit in, kept 0.6 m away), a place where the controller does not pass with
nothing to see there (1.5 m), or the cut across a narrow place (below). Closing a zone takes its cells away and the route
is planned again from the robot: in a wide place it passes beside the obstacle, in a corridor it goes another way. The
zones of a mission stay closed until it ends (`~status` `closed_zones`). On the path graph a blockage closes its whole
edge, and the robot goes back along it to the node behind.

**Shaping** (`path_shape.py`, route_manager.yaml `shape:`). Every route (start, re-route, rejoin) is shaped inside the
version's **static c-space** (read once at start-up with the static obstacle mask, 2-5 s). On the grid it has little left
to do: centimeters of margin, the obstacles under a path the robot drove, the doors. On the graph it is what makes a route
drivable: the edges are the skeleton of the walkable c-space with the driven tracks forced in, so a graph route zig-zags at
junctions (the medial axis around tree pits on a plaza) and follows the operator's own track. Walkable ground is the
planner's: on the grid, what the robot's body covers when its center is on usable cells; on the graph, paved or driven
(`walkable: paved`). "The planned route" below is the planner's:
- **elastic band**: contraction plus a push away from non-walkable ground and from every static obstacle (also those on
  driven cells) while closer than `clear_pref_m` (1.2 m); coarse 1 m knots, then the 0.25 m poses. Each point keeps
  at least min(`clear_min_m` 0.7 m, the planned route's own clearance within 1 m) from non-walkable ground (in a narrow
  passage at least the free-space centerline's clearance minus 6 cm, so the path is centered there instead of on the
  old track), never moves closer than `lethal_keep_m` (0.45 m) to a static obstacle unless it already was, and stays
  within `band_m` (3 m) of the planned route. On the grid it also stays on cells whose confidence is at least the route's own
  within 1 m (or `known_min`) and off the closed zones. The last pass, contraction only, keeps the distance to static obstacles
  that the push won, up to `clear_min_m`: where there is room, the path passes bins and trees at 0.6-0.7 m. Moves are at most 5 cm per step and every segment is checked, so the band
  cannot jump an obstacle (the topology is kept). Start, waypoints, goal and points
  off the walkable ground (approach segments) stay put;
- **escape**: where the planned route itself passes closer than `lethal_keep_m` to a static obstacle (a skeleton edge over
  a small cluster of step or obstacle cells, or such cells under a path the robot drove, which the band cannot push it
  off), the stretch is first moved
  sideways by the smallest offset (0.1 m to `band_m` - 0.5 m, either side, cosine ramps of `escape_ramp_m` 1.5 m) that
  keeps `lethal_keep_m` there and a walkable clearance at least the planned route's (capped at `lethal_keep_m`), and
  folds no corner (no turn more than 10° sharper than the planned route's, 30° always allowed). Never at the route's
  ends or at waypoints; where no offset works (a threshold across a doorway, an obstacle filling the passage) the
  stretch is kept. Without it, the footprint check would block such a route at its start;
- **validation**: a segment between two points that keep `lethal_keep_m` keeps it too (a coarse chord that would cut
  closer past an obstacle the route bends around shifts the poses with its knots instead), and the final dense check
  covers static obstacles as well (>= `lethal_keep_m`, or the escaped planned route's own distance nearby, minus 6 cm).
  Stretches that fail revert to the (escaped) planned route; if that keeps failing, the escaped planned route as is, else
  the planned route.

Shaping takes 0.2-1.4 s per route on the development PC (790 m: 1.0 s). `shape:=false` (nav.launch) drives the route as
planned. The same pass annotates each pose: clearance to non-walkable ground and to geometric obstacles, free space
left / right, **narrow** flags and the **doors** on the route (below). The route GeoJSON (`~route_geojson`,
`~plan_route`, the action result) carries in its properties `map_version`, `mode`, `length_m`, `driven_length_m`,
`inferred_length_m` (measured along this route: ground that needs no permission + ground that does <= length, the rest is
approach connectors), `ground_m` (on the grid: meters on `driven`, `known`, `seen` and `doubtful` ground), `edges` (empty on
the grid), `shaped`, `corridor_half_width_m` (every 4th pose), `narrow_m` ([[s0, s1], ...]), `narrow_stretches` ([{`s0_m`,
`s1_m`, `free_width_min_m` (smallest static free width across the path there, unknown ground as a wall; None without the
c-space), `latlon0`,
`latlon1`}]), `doors` ([{`name`, `id`, `s`, `glass`, `door`, `width_m` (stored), `need_m` (robot width + 2 x
`door_width_margin_m` 0.08), `too_narrow`, `latlon`}]) and `warnings` (plan-time warnings, below).

**Corridor.** The real free space: walkable ground within
`corridor_max_half_m` (4 m) of the route that is connected to it, plus `corridor_min_half_m` (0.75 m) around the route
(`path_shape.corridor_interior_grid`; without the static c-space: discs of half the free width + 0.3 m). Published
as a 0.4 m keep-out wall just outside it (a local crop of 40 x 40 m, map frame, re-published every 10 m) for the local
costmap, so TEB cannot leave the corridor around an obstacle; the detours plan inside the same corridor, on the grid with the
robot's center on usable cells.

**Narrow-passage mode.** A route pose is narrow where the free width across the path between geometric obstacles is
below 1.3 m (`narrow_width_m`; each side's smallest free space within +-`narrow_window_m` 0.5 m along the path, so two
obstacles staggered along it, one on each side, are a passage too), on edges of the path graph with a p10 width below 0.95 m and
within +-3 m of doors; the stretches
are padded by 1.5 m, and `narrow_cover_classes` can add edge `cover_class` values. There:
- the path is the free-space centerline, shaped on the traversable ground (`shape/narrow_walkable: traversable`:
  known non-lethal or driven), so it is centered between the real walls and not inside the walkable strip (indoor
  floors beside the track are often "uncertain" surface);
- the speed limit scales with the side gap (free space beside the footprint: static across the path ahead, live beside
  it) from 0.15 m/s at <= 0.05 m to 0.25 m/s at >= 0.30 m, and the controller is `TebNarrow` (footprint + 12 cm);
- live obstacles reaching the footprint + `narrow_margin_m` (0.08 m) that protrude more than `narrow_intrude_m`
  (0.25 m) into the free space the static map gives beside the path (its smallest side extent within +-1 m: a box
  against the wall, a person; not the passage's own walls) block the passage (`route_core.intrusions_in_sweep`). A live
  cell within 0.1 m (`static_cell_tol_m`) of an obstacle cell of the static map is that obstacle, not a new one. The
  0.25 m tolerates localization shifts and the live grid's odom lattice; 0.15 m gave false blocks in the simulation;
- the front slow-down ignores the passage's walls (only what is in front of the footprint + 8 cm counts);
- detours stay inside the passage (<= 0.8 m from the path, obstacles inflated by half the width + 0.12 m); otherwise
  the robot stops and waits (BLOCKED with `block_narrow`), then the usual re-route.

**Narrow places.** Where the free width across the route is below `min_free_width_m` (0.95 m; 0 = off), the autonomy does
not enter (unless it measures it, below): of 55 simulations on v0007, none of the 7 whose route had such a place reached the goal. The width is the
one above, at each pose, but only the obstacles of the static map are walls: unknown ground is not, nor cells the robot drove
(`path_shape.narrow_places`). It always comes from the loaded map, so a new map opens or closes a passage by itself.
Every plan and every re-route:
- goes round each narrow place by itself if the way round has no other narrow place and all of them together stay within
  the limit of a re-route, max(3 x the direct length, + 150 m); at most `narrow_round_max` (6) ways round are planned. The
  zone closed is the cut across the place, from obstacle to obstacle, so both its sides are still reached. Warning: `goes
  round a narrow place 0.85 m wide: 295 m instead of 117 m`;
- otherwise keeps the route and warns: `narrow place 0.85 m wide at 80 m: cross it with the joystick`. The robot stops
  with the front bumper `door_stop_m` (1.2 m) before it and waits (BLOCKED, `no_alternative: narrow_place`) with that
  same text, without detours or re-routes, until the joystick has taken it past the end. Places less than 10 m apart are
  one.

**Measured narrow places** (`fine_min_width_m`: 0.80 m in route_manager.yaml and nav.launch `fine_min_width`; 0, the
code default and robot.launch's until it is tried on the robot: none, as above). The width of a narrow place in the
static map comes from 0.2 m cells: a place it gives as 0.8 m may be 0.95 m. Only indoors: the static map's `cover` layer
is at least `fine_cover` (2, interior; 1 also roofed; 0 anywhere) under the whole place; outdoors a narrow place is
mostly kerbs, grass or drops, which the near zone does not see, and a version without the layer has no measured places.
From `fine_measure_m` (3 m) before one, with all of it within 4.5 m of the robot, the route manager measures it every
tick on the live layer's near zone (`~near`): at each route pose of the place the robot's width + the room left + the
room right with its outline by height (`near_cloud.profile_widths_along`, sides up to 1 m), the smallest over the place,
with at least 70 % of its floor seen in the 0.2 m live grid and obstacles within 1 m on both sides at that narrowest
pose (a side open there means the static map narrows it with something out of the body band). At least
`fine_min_width_m`: the place is crossed at `fine_speed` (0.15 m/s) with the controller `TebTight` (`teb.yaml`: 3 cm of
clearance, 0.15 m/s, via-points every 0.25 m), and inside it the 0.2 m cells, which overlap its walls, no longer block
the route (TEB still sees them in its costmap, up to 0.15 m into the passage a side: try it with `near_costmap:=true`,
which gives TEB the 5 cm points instead): the measurement, repeated every tick, does (narrower than `fine_min_width_m` -
3 cm, someone stepping in: the robot stops before it or where it is, as before the place, and goes on by itself when it
measures wide enough again). Not measured or narrower: it stops before it and waits for the joystick, as above. The
version's fine map (`tiles_fine/`, 0.1 m voxels, heights over the products' ground; `near_cloud.load_fine_map`, ~1 s at
start-up) measures every such place at plan time (`fine_map_m` in the warning): one it gives at least `fine_min_width_m`
wide is kept on the route instead of gone round; the robot measures it again before entering. v0008's fine map also
holds the operator who walked beside the robot and other clutter (isolated points in the driven corridors): it gives
places narrower than they are, which only keeps the old choice. Warnings: `narrow place 0.85 m wide at 80 m: the robot
measures it before entering (it needs 0.80 m), else cross it with the joystick`. `~status`: `narrow_measured` (`s_m`,
`width_m`, `why` when not measured: `no fine near zone`, `not all of it within 4.5 m`, `N % of its floor seen`, `open on
a side`), `tight`. In the lab the parking gap measures 0.78 m from inside, and its cells are not interior in v0008 (the
robot stood there): the autonomy does not drive into it (reversing into it is another manoeuvre).

A marked door keeps its own rule (+-1.5 m of its line). A destination inside a narrow place gets the warning and the stop too;
taken with the joystick to 1.5 m or less (`goal_stuck_tol_m`), it counts as arrived. A route that starts inside one
drives out of it slowly, as in a doorway, and says so.

**Doors** (map annotations of kind `puerta` within 2 m of the route: center, `heading_deg`, `door` auto / manual,
`glass`; the file is re-read at each plan or start when it changed). Shaping makes the path cross the doorway straight and perpendicular over
+-1.5 m (only when the marked line lies on walkable ground). The robot approaches at <= 0.25 m/s from 4 m, stops with
the front bumper 1.2 m before the door line (DOOR_WAIT) and crosses (DOOR_CROSSING, `TebNarrow`, 0.2 m/s, no detours)
once the doorway (the footprint swept from 0.6 m before to 1.2 m past the line) holds no unexpected live obstacle and
>= 70 % of it is observed, for 1 s. Glass («acristalada», invisible to the LiDAR when closed) also needs
`door_glass_wait_s` (6 s) waited; a glass door that is not automatic needs the operator (`~door_confirm`, GUI «Puerta
abierta: cruzar», or a fresh dead-man press while waiting). The operator's confirmation skips the waits, never the
obstacle check. If the doorway closes again before the front reaches the line, the robot goes back to DOOR_WAIT. After
`door_wait_timeout_s` (30 s) the status asks the operator (`door.timeout`); the robot keeps waiting.

Every pass through a door counts on its own (`path_shape.door_passes`: each crossing of the doorway line): a route that goes
in through a door and comes back through it stops and waits both times, since an automatic door closes in between and
closed glass is invisible to the LiDAR. `doors` in the route GeoJSON has one entry per pass.

A blockage at a door not passed yet (the next one or a later one, for example the second door of a vestibule), found with the front bumper within `door_own_m` (1 m) of the line, is the closed
door itself (its live cells blur 0.3-0.5 m towards the robot): the normal and narrow-passage blockage checks leave it to
the door logic, whose doorway checks (wait and crossing) cover that stretch, and there is no detour or re-route.
Otherwise the narrow-passage check would stop the robot several meters before a closed automatic door, which opens only
when approached.

A door on a planned route whose stored `width_m` is below the robot's width + 2 x `door_width_margin_m` (0.67 + 0.16 m)
is reported when the route is planned (`~plan_route` and the start): the message gets `; warning: door «NAME» is 0.72 m
wide (the robot needs 0.83 m)`, the route GeoJSON `doors[].too_narrow` and `warnings`, `~status` `warnings`. The route
is still planned, since the stored width may be wrong (for example «Entrada Valverde», stored 0.72 m wide); the
operator decides.

**Mission state machine** (5 Hz; `mission.py`, parameters `MISSION_DEFAULTS`, route_manager.yaml `mission:`). States:
IDLE, WAIT_LOCALIZATION, FOLLOWING, DETOUR, BLOCKED, PAUSED, OVERRIDE (joystick), STOPPED_LOCALIZATION, HELD,
DOOR_WAIT, DOOR_CROSSING, ALIGNING, PARKING, LEAVING, and the terminal SUCCEEDED, FAILED, CANCELED, REFUSED.

| condition | behavior |
|---|---|
| start | refused (code) if no route can be planned (`no_route`), the route needs inferred edges and they are not allowed (`needs_inferred`), the robot pose is unknown (`no_pose`) or, with `start_from_robot` false, the robot is more than 3 m from the route start (`far_from_start`); new goals are also refused while the gate's STOP is latched. Then waits until localization is `OK` (`DEGRADED` is not enough to start); FAILED (`loc_timeout`) after `wait_localization_s` (120 s) without it |
| `DEGRADED` | speed limit 0.25 m/s |
| on ground seen but never driven (`seen`, `doubtful` of the grid), from the robot's length before it | speed limit `seen_speed` 0.3 m/s: the live layer does not tell grass from paving there |
| `LOST`, `OUT_OF_MAP`, status / pose stale (> 1.5 s / 1 s) | stop (cancel exe_path; mbf zero command; gate zero); resume after 3 s of `OK` or `DEGRADED` (`resume_ok_s`) |
| joystick in use (`/joy_teleop/cmd_vel` within 0.5 s: L1 + stick) | stop and PAUSE (`paused_by: joystick`; the joystick wins in twist_mux anyway); resumes on `~resume` (GUI «Reanudar») or a **fresh dead-man press after the takeover ended** (the gate's press counter grew since the pause: keeping L2 held while releasing L1 does not restart the robot) |
| the gate's autonomy STOP latched (`/nav/cmd_gate/stop_latched`) | PAUSE (`paused_by: stop`, also over a takeover pause); only the STOP's release resumes it; `~resume` and new goals are refused while latched |
| the gate holds the output (dead-man released, `/e_stop`, live layer stale: `cmd_gate.HOLD_REASONS`, from `~state`) | HELD: the controller is stopped, no stall / oscillation failure / re-route however long; continues as soon as the hold ends (FOLLOWING at once if the route had started) |
| any resume after a pause / takeover | continue from the nearest route point AHEAD of the progress (at most `rejoin_back_m` 1 m behind it) on the current leg (never past the next waypoint), never back to where the robot stopped; robot > `rejoin_max_offset_m` (2 m) off the route, or beyond ground it may not cross: the route is planned again from where the robot is, through the waypoints it has left (a drawn line: joined ahead, not at its beginning). If that route is much longer than what was left, or the request was a sequence of edges or a line to follow as it is, a planned connector to that point is spliced in (none: stays PAUSED, `paused_by: offroute`); also when the resume first waits in HELD |
| live obstacle inside the footprint swept along the next 6 m of the route (narrow passages: those protruding into the static free space within the footprint + 8 cm too; cells inside the robot's current footprint are ignored: it stands there) | detour: A* on the live grid inside the corridor (obstacles inflated 0.45 m, soft cost up to ~1 m from them, unknown cells +1 / m; in a narrow passage only inside it, above), from the robot to the first free route pose 2 m past the blockage, spliced into the path (<= 20 m longer). The detour must clear the whole blocked stretch: a blockage within the look-ahead after its rejoin point is planned past too (`detour_chain_max` 4), else no detour; without a detour, stop and wait. While it is driven, the detour itself is checked against the live layer and planned again when an obstacle appears on it (at most every `detour_retry_s`, 2 s). Within `detour_rejoin_reach_m` (1 m) of the rejoin point the progress continues from there, even when the detour ran back over an earlier stretch of the route |
| the route turns back on itself by more than 120° (`fold_angle_deg`), for example out to a waypoint and back along the same path; at a waypoint, by more than 100° (`fold_anchor_angle_deg`) | driven leg by leg: the controller gets the path up to the fold, and the progress, the blockage check and the detours stay inside the current leg, so the waypoint is not skipped. The next leg starts with the robot within 0.5 m (`fold_reach_m`) of the fold, or stuck / blocked within `goal_stuck_tol_m` (1.5 m) of it |
| still blocked after 10 s (`blocked_wait_s`) | re-route: the zone of the blockage is closed and the rest is planned again from the robot (max 3 re-routes; on the graph, back along the blocked edge to the node behind the robot, then without that edge; a blockage on a segment without an edge takes the nearest one). Blocked again where it is closed already = boxed in: no alternative (never the same re-route twice). A blockage found again within `block_reentry_s` (20 s) with less than `block_reentry_m` (3 m) of progress is the same blockage: its 10 s keep counting, so a detour around a first blockage that runs into a second, undetourable one cannot restart the wait; once the wait is over the re-route goes before another detour try. `~status` `reroute_in_s` counts down |
| no re-route left | `blocked_no_alternative`: `fail` (code default: FAILED) or `wait` (route_manager.yaml: stays BLOCKED with `no_alternative` for the operator: joystick past it then a fresh L2 press, another route, or cancel; continues by itself if it clears). Code `dest_blocked` when the closed zone was the only way to a waypoint (the destination): `route blocked at (12.4, -30.1), the only way to waypoint 1 (without it the nearest path is 88 m from it)`; `blocked` when it is the robot that is left on the smaller part |
| blocked with less than `reroute_min_remaining_m` (5 m) of the route left | no re-route (a detour of hundreds of meters for the last meters makes no sense): `no_alternative` / code `near_goal` (`route blocked 3 m before the goal: no re-route for the last metres`), handled as above (wait or fail) |
| blocked, and the footprint at the route's end overlaps a live obstacle (the destination itself is occupied; only when the end is inside the live grid) | no re-route (every route ends there): `no_alternative` / code `goal_blocked` (`route blocked: an obstacle at the destination itself`), handled as above |
| stuck within `goal_stuck_tol_m` (1.5 m) of the route's end: no progress for `stuck_s`, the controller failed after its retries, or blocked for `blocked_wait_s` | arrived: SUCCEEDED, code `goal_reached_near`, `goal reached 0.9 m short of the end (no progress for 30 s; 128 m travelled)` (no final heading turn) |
| the re-route found is much longer than what was left: > max(3 x the remaining length, the remaining + 150 m) (`reroute_max_factor`, `reroute_max_extra_m`) | not taken silently: stays BLOCKED with `no_alternative: long_reroute` (nothing closed yet; `~status` `long_reroute`: `length_m`, `remaining_m`, `cap_m`, `zone`, `path_latlon` = the offered route as [[lat, lon], ...], simplified to 0.5 m (<= 300 points), so the GUI can draw it before asking). GUI card «Rodeo muy largo (X m): ¿aceptar?», button «Aceptar rodeo» -> `~accept_reroute` re-plans it from the robot and takes it; or joystick past it, or cancel; continues on the old route if it clears |
| controller failure (any exe_path result other than success and canceled) | resend the path (3 retries, `ctrl_retries`), then handled as a blockage at the robot with nothing to detour around: `stuck`, re-route after `blocked_wait_s`. An empty live layer does not clear it, since nothing there explains the failure. The failure count restarts after 2 m of progress (`ctrl_reset_m`); results arriving while stopped belong to a canceled goal and are ignored |
| narrow passage / door ahead | narrow-passage mode, DOOR_WAIT / DOOR_CROSSING (above) |
| narrow place ahead (free width < `min_free_width_m`) that the route could not go round | stops before it: BLOCKED with `no_alternative: narrow_place` until the joystick takes it past; then the route goes on as after any takeover (above) |
| live obstacle that the static map does not explain (people, parked things) within 3 m of the footprint, ahead or to the sides (`near_*`) | speed limit 0.3 m/s, held 2 s after the last sighting (below) |
| live obstacle in front closer than 2 m to the footprint (within 0.6 m of its sides) | speed limit scaled down to 0.15 m/s at 0.4 m (people stepping in: perception 2.5 Hz + controller latency). What the static map explains counts only where the robot would run into it (`narrow_margin_m`): a wall beside the path is not in front |
| anything closer than `side_gap_hi_m` (0.35 m) beside the robot | speed limit scaled down to `side_speed` (0.25 m/s) at `side_gap_lo_m` (0.1 m); in narrow passages their own rule |
| no progress along the route (>= 0.5 m) for 30 s while active (for example TEB cannot pass a pinch) | handled as blocked: stop, re-route, else no alternative (never hangs); the clock restarts on every return from a wait (pause, takeover, hold, localization) and on every re-route, so a long wait does not count as no progress |
| end of route within 1 m, along the route and in a straight line | SUCCEEDED; with a final heading (`final_yaw_deg`, GeoJSON route property): ALIGNING = turn in place to it (an exe_path goal at the robot's position with that orientation, controller `TebAlign` = the same TEB with `yaw_goal_tolerance` 0.12, mbf angle tolerance 8°) when the footprint swept by the turn (+0.1 m) is free in the live layer and the undilated static obstacles (`route_core.turn_room`; cells already under the robot ignored); only the measured heading counts (±10°; the controller's own "reached" is not trusted); no room / controller failure / 25 s -> SUCCEEDED with code `goal_reached_no_turn` and `turn_note` |

**Parking** (`parking.py`, mission `park_*`, route_manager.yaml `mission: parking:`). TEB keeps 12-20 cm from every
obstacle, and the lab's parking spot leaves 12 cm on each side of the robot and 3-6 cm behind it (six outings measured
on map v0008), so the route manager drives in and out of a parking spot itself, at walking pace, from the localization
(2-3 cm in the lab): a turn in place and a straight line, its own commands on `/nav/cmd_vel_raw` at 10 Hz
(`~maneuver_hz`), through the velocity gate like every other command (dead-man, STOP, speed caps; heartbeat active).

- Parking spots: marked points of kind `aparcamiento`, or `home` (the lab), with a heading `yaw_deg` (the way the parked
  robot faces), re-projected onto the map version like the doors; optional `depth_m` (1.2 m) and `reverse` (true: the
  robot backs in, the approach point lies `depth_m` in front of the spot).
- A route whose last stop lies within `park_snap_m` (0.6 m) of a spot (or GeoJSON `"park": "<id or name>"`; `false`:
  never) ends at the spot's approach point; there, PARKING: to the approach point in a straight line if the route left
  it farther than 4 cm, a turn in place to the parked heading, then the line into the spot at 0.1 m/s (backwards for a
  reverse spot), slowing down over its last 7 cm. Before the turn, the footprint swept by it must be free in the
  live layer (no margin: its 0.2 m cells already place obstacles up to 0.14 m nearer). The lab spot turns 1.1 m in front of
  the gap (`depth_m` of the point: ~16 cm from the furniture of the gap and ~21 cm from the desk in front). SUCCEEDED, code
  `parked`.
- A route started with the robot parked in a spot (within 0.25 m and 10° of it) starts at its approach point: first
  LEAVING, the same line the other way (forwards out of a reverse spot), then the route as usual.
- It stops, and the route ends SUCCEEDED with code `goal_reached_no_park` (parking) or FAILED with code `leave_failed`
  (leaving), with `park_note`: a live obstacle inside the robot's way to the end of the line (its footprint shrunk by
  10 cm: the walls beside the spot do not count), off the line into the spot by more than 5 cm or 5° (after its first
  15 cm), the localization's sigma above 12 cm for more than 5 s (it waits still meanwhile; in the lab the localizer
  says 4-6 cm, up to 10 at times), not done in 60 s, no room for the turn, the route left the robot more than 1.5 m
  from the approach point. The operator finishes with the joystick.
- The gate's holds (dead-man released, STOP) and `~pause` stop it without ending it (its time limit stops too); it goes on
  when they end (`~resume`). The joystick ends it: parking, as above; leaving, the route goes to OVERRIDE as anywhere
  else.
- `~status` `parking` (kind, spot, phase, leg, along / lateral on the line), `park_note`; the route GeoJSON `park` /
  `leave` (the spot's name, lat / lon, approach point, heading).

**Slow near the unexpected** (`route_core.unexpected_obstacles`, mission `near_*`, nav.launch / robot.launch arguments
`near_speed`, `near_slow_m`). Without motion prediction the stack relies on people stepping aside, so near them it
drives slowly enough for that and to stop. Every tick, the live lethal cells within `near_slow_m` (3 m) of the
footprint and in front of a line `near_behind_m` (0.5 m) behind the rear bumper are moved to the map frame and checked
against the static map's obstacles (traversability class lethal for obstacle / step / slope / roughness, NOT for the
surface: a person on the grass counts; dilated by `near_static_tol_m` 0.5 m for the localization error). With at least
`near_min_cells` (3) unexplained cells the speed limit becomes `near_speed` (0.3 m/s) and stays so for `near_hold_s`
(2 s) after the last sighting; the front slow-down above then scales further down from it. The route manager loads the
static mask from the version's traversability tiles at start-up (3000 x 1500 cells for v0002, < 1 s); without them
every live obstacle near the robot caps the speed. `~status` reports `unexpected_obstacle_m`. One implementation: the
mission computes the limit, the gate applies it.

**ROS API** (namespace `/nav/route_manager`; message definitions in `action/`, `srv/`):

| | type | |
|---|---|---|
| `~follow_route` | action `nav_bringup/FollowRoute` | goal: `route_geojson` (LineString = follow, Points with property `order` = waypoints; may carry `final_yaw_deg`, `max_speed`, `allow_inferred`), or `waypoints_lat/lon`, or `waypoints_map` (map xy of the current version), or `edge_ids` (+ `map_version`; another version's edges are followed by geometry when that version's graph is on disk); `allow_inferred`, `max_speed` (never above the configured one), `start_from_robot` (always true with a single waypoint). Feedback: state, message, progress / remaining / length m, speed limit, cross-track, current edge, localization status. Result: outcome SUCCEEDED / FAILED / CANCELED / REFUSED, message, distance, duration, the last route as GeoJSON |
| `~plan_route` | srv `nav_bringup/PlanRoute` | same inputs, plan only: ok, message (with the plan-time warnings), route GeoJSON (with corridor half widths, `narrow_stretches`, `doors`, `warnings`: above), lengths driven / inferred, edge ids (graph), map version (GUI preview) |
| `~get_path_graph` | srv `nav_bringup/GetPathGraph` | the version's `path_graph.geojson` (edges with all attributes, nodes) for the map layer |
| `~pause`, `~resume` | `std_srvs/Trigger` | `~resume` refused while the gate's STOP is latched |
| `~door_confirm` | `std_srvs/Trigger` | the operator says the door the robot waits for is open (refused when no door is waited for) |
| `~accept_reroute` | `std_srvs/Trigger` | the operator accepts the long re-route the route waits BLOCKED for (refused when none waits) |
| `~status` | `std_msgs/String` JSON, 2 Hz | fields below |
| `~route` / `~route_geojson` | `nav_msgs/Path` / String, latched | the active route |
| `~active`, `~speed_limit` | Bool / Float32, 5 Hz | heartbeat for the gate |
| `~corridor` | OccupancyGrid, latched | keep-out wall (local costmap) |
| `~events` | String JSON | `{t, event}`: state changes, detours, re-routes |
| `/nav/route_manager/global_costmap` | OccupancyGrid, latched | the version's `products/costmap/global_costmap` (raw values) for the global costmap |

`~status` fields:
- `state`, `message`, `progress_m`, `remaining_m`, `length_m`, `travelled_m`, `speed_limit`, `cross_track_m`,
  `current_ground` (grid) or `current_edge` (graph), `closed_zones` ([{`kind` obstacle / stuck, `x`, `y`, `latlon`,
  `keep_m`, `edge` (graph)}]), `excluded_edges` (their edges on the graph), `reroutes`, `blockage` (`s`, `cells`,
  `dist_m`), `front_clearance_m`, `unexpected_obstacle_m`, `localization`, `map_version`, `planner`, `shaped`;
- waits: `paused_by` (`request` / `stop` / `joystick` / `offroute`), `hold` (the gate's hold reason), `stop_latched`,
  `reroute_in_s` (BLOCKED: seconds to the re-route), `stuck` (BLOCKED by no progress or controller failures),
  `no_alternative` (BLOCKED waiting: `blocked` / `alternative_inferred` / `dest_blocked` / `long_reroute` /
  `near_goal` / `goal_blocked` / `narrow_place`), `long_reroute` (`length_m`, `remaining_m`, `cap_m`, `zone`,
  `path_latlon`), `narrow_place` (the place waited for, as in `warnings`);
- `detour_latlon` (DETOUR: the detour being driven, `[[lat, lon], ...]` from where it was planned to the rejoin point);
- `code` (why it was refused, waits or ended: `no_route`, `needs_inferred`, `far_from_start`, `no_pose`,
  `loc_timeout`, `blocked`, `alternative_inferred`, `dest_blocked`, `long_reroute`, `near_goal`, `goal_blocked`,
  `narrow_place`, `goal_reached`, `goal_reached_near`, `goal_reached_no_turn`, `canceled`, `internal_error`: an exception in the
  mission core, caught by the node: exe_path canceled, the route ends FAILED, the traceback in the log) and `error` (a
  refused point: kind `snap` / `disconnected` / `outside` (the campus), index 0 = the robot, name, distance, the `zone`
  that cuts it off);
- narrow passages and doors: `narrow` (narrow-passage mode now), `narrow_gap_m` (the free space beside the footprint on
  its tighter side that sets the narrow speed: the static map's side extent across the path over the next meters minus
  half the robot's width, or the live obstacles beside the robot, whichever is smaller; clamped at 0 = no room left
  beside the footprint, for example a route pose within 0.1 m of a mapped door frame; whether the robot passes is the
  blockage checks' decision, not this number's), `block_narrow`, `door` (`name`, `id`, `glass`, `type`, `phase`
  approach / wait / cross, `dist_m`, `waited_s`, `timeout`, `needs_confirm`, `seen_open`, `confirmed`, `width_m`);
- `warnings` (plan-time warnings of the active route: {`kind`: `door_narrow`, `name`, `id`, `width_m`, `need_m`,
  `s_m`}, {`narrow_round`, `width_m`, `need_m`, `length_m`, `direct_m`} and {`narrow_place`, `width_m`, `need_m`, `s_m`,
  `s1_m`, `at` (`start` / `goal` / `waypoint` / None)}; empty once ended), `final_yaw_deg`, `turn_note`.

In: the gate's `~stop_latched` and `~state` (holds, dead-man press count) besides the inputs above. The navigation web
GUI (`nav_gui`, [nav_gui.md](nav_gui.md)) uses this API: `~plan_route` for the preview, `~follow_route` to drive,
`~status` / `~route_geojson` / `~events`, cancel / `~pause` / `~resume`, and the gate's services below.

## Velocity gate (`cmd_gate_node`, `cmd_gate.py`)

The single place where autonomy commands are limited, independent of the TEB configuration (`config/cmd_gate.yaml`,
20 Hz): forward <= `max_speed` (0.5; **configuration values >= 0.79 m/s are rejected by the code** and replaced by the
default, with an error in the log), reverse <= 0.2, |yaw rate| <= 0.8 rad/s (above 1.2 rad/s rejected likewise; when
the linear speed is scaled the yaw rate is scaled by the same factor: same curvature), acceleration limits on increases
(0.8 m/s², 2.0 rad/s²), the route manager's speed limit and 0.25 m/s while DEGRADED. The output is **zero** while the
autonomy STOP is latched, localization is LOST / OUT_OF_MAP / unknown / stale (> 1 s), the live layer is stale (> 1 s),
the route manager heartbeat is missing or inactive (reason `route_manager_inactive`: the route manager is in no state
that drives, that is not FOLLOWING / DETOUR / DOOR_CROSSING / ALIGNING; a route can still be loaded and waiting, for
example BLOCKED, DOOR_WAIT, PAUSED, HELD, WAIT_LOCALIZATION: the operator text comes from the route manager's `~status`
state, not from this reason), the joystick is in use, `/e_stop` is true, or (optional) the autonomy dead-man is not
held. With two dead-men (`deadman_fast_*`) the first one drives at `slow_speed` at most (reason `slow_trigger`), the second
one up to `max_speed`, both together slow; every other limit is the same for both. When the controller stops publishing for 0.3 s, the gate sends one zero command, then stays silent (twist_mux
times the input out).

- **Dead-man** (`deadman_button` or `deadman_axis` + `deadman_axis_threshold`; robot.launch default `deadman_axis:=2`,
  the DS4's L2 trigger, ds4drv layout measured in the bags:
  [nav_gui.md](nav_gui.md#joystick-mapping-measured-to-verify-on-the-robot)): held only while the last
  `/joy_teleop/joy` message shows it pressed AND is fresh (arrival and header stamp within `deadman_timeout_s` 0.5 s;
  the robot's joy_node republishes at 20 Hz, measured max gap 0.06 s). A released trigger stops at the next message; a
  silent or lost controller after 0.5 s. Fresh presses (released or silent -> pressed) are counted (`~state`
  `deadman.presses`) for the route manager's takeover resume.
- **Autonomy STOP** (`~set_stop`, std_srvs/SetBool; optional `stop_button` / `resume_button` held `resume_hold_s` 1 s):
  latched in the gate, zero published at once, `~stop_latched` (Bool, latched) tells the route manager (pause; release
  -> resume). NOT twist_mux's `e_stop` lock (priority 255 would block the joystick too): human inputs keep their
  twist_mux priority. The dead-man never releases it.
- **Arming at run time** (`~set_armed`, SetBool; only with `allow_arm`): the output goes to `cmd_out` (armed) or
  `cmd_dryrun` (`/nav/cmd_vel_dryrun`). Arming is refused without a dead-man (unless `no_deadman`), while the STOP is
  latched or while a route is driven (route manager heartbeat active); disarming always works (one zero on the robot's
  input first). The launch argument `armed` sets the initial state.
- `~state` (String JSON, 2 Hz and on every change): `limit`, `reason`, `hold`, `armed`, `cmd_out` (the topic in use),
  `stop` (latched, source, time, resume), `deadman` (configured, held, presses, two_speeds, fast), `slow_speed`, the last command in / out (`cmd_in`,
  `out`), `last_reason`, `max_speed`.

## Validation

Offline and in simulation on the development PC (i7-11700): the live layer and the shadow mode on the 2026-11-30 bags
with map v0002, the closed loop in a kinematic simulation on maps v0002, v0004 and v0005.

### Live layer offline on four night segments (`tools/live_layer_offline.py`)

Decoded scans (`tools/extract_scans.py`, every 2nd column) + the PC FAST-LIO trajectory, every scan added,
classification every 2nd scan; the static products of v0002 are brought into the FAST-LIO frame by an SE(2) fit to the
version's corrected trajectory of the same run (rms in the table). *Would-block*: lethal cells inside the robot's core
footprint (shrunk 0.15 m) swept along the path it actually drove in the next 4 m, per update while moving.

| segment (night bag) | static fit rms | moving updates | would-block (static class of the cells) | live lethal cells that are static lethal / free / unknown | static obstacle cells live lethal / free |
|---|---|---|---|---|---|
| start hall 30-70 s (indoor, polished floor, columns) | 0.02 m | 183 | 29 (free+driven 31, costly+driven 11, lethal+driven 2 cells: the operator next to the robot) | 88 / 8 / 4.5 % | 72 / 10 % |
| SE door 262-297 s (covered walkway, door) | 0.24 m | 165 | 37 (lethal+driven 36, lethal 27, free+driven 3 cells: the narrow door, marked lethal in the static map too) | 86 / 14 / 0.5 % | 61 / 30 % (fit) |
| tree-lined path 462-507 s | 0.04 m | 185 | **0** | 85 / 14 / 0.4 % | 81 / 14 % |
| curbs and trunks 790-828 s | 0.11 m | 190 | **0** | 86 / 12 / 1.3 % | 73 / 10 % |

- The static map is the reference for structure but not ground truth: "live lethal, static free" is mostly vegetation
  edges and the people walking with the robot; "static obstacle, live free" (10-14 %) is mostly low foliage at
  0.55-1.2 m under tree crowns that the multi-session map holds and one live pass does not (diagnosed on the tree
  segment: live sees observed ground and no body-band points there; static overhang present in 50-80 %).
- Per call: parse + deskew 9-13 ms, add scan 27-34 ms, classification (24 m window) 77-105 ms; with a 20 m window 59 ms.

### Shadow mode on the two bags (`tools/shadow_eval.sh`, `shadow_driver.py`, `eval_shadow.py`)

Whole bags replayed at 1x: husky_nav_replay -> FAST-LIO -> wheel_odom_fix + lidar_localization (map v0002, place
database built ahead) -> nav_bringup with `shadow:=true` (the gate publishes `/nav/cmd_vel_shadow`, the joystick is
ignored). The bag's EKF provides odom -> base_link. `shadow_driver.py` plays a user marking the operator's route: from
the current bag time, the next 150 m of the run's corrected trajectory (v0002 `trajectories/*_base_link.csv`) as
lat/lon waypoints every 20 m, sent as a FollowRoute goal; a chunk ends with the mission's result, or when the operator
leaves the planned route (> 5 m for 8 s) or 60 s after its end time; then the next chunk. The robot moves as the
operator drove it, so the stack's commands are compared where the robot was on the planned route; obstacles are judged
on the path the robot actually drove.

**Missions** (route manager on the graph, re-snapped every 150 m chunk):

| | night (29 min, 1.3 km) | day (34 min, 1.6 km) |
|---|---|---|
| plans (lat/lon waypoints every 20 m) / planned | 14 / 14, 9-19 ms each | 10 / 9 (one chunk started 17.9 m from the graph), 9-42 ms |
| missions succeeded (robot reached the chunk's goal) | 8 (1201 m, consecutive, the whole outdoor loop) | 5 (751 m) |
| failed / timeout / operator left the route | 6 / 0 / 0: all at edge 139, the narrow hall exit (dead end to the start / end hall: no alternative) | 1 (the end hall) / 2 / 1 |
| detours planned / blocked waits / re-routes | 108 / 79 / 0 | 121 / 71 / 0 |
| localization OK / DEGRADED / LOST (time) | 85 / 10 / 5 % | 64 / 15 / 22 % |

LOST comes from FAST-LIO restarts by the divergence guard (13 at night, more in the day run) on odometry / IMU gaps of
the replay (decoder and disk stalls on the PC; the day bag took 2320 s to play its 2028 s): a replay artifact (the
localization's own replay of the night bag had 0.06 % LOST), but it shows the gating working: the route manager stopped
(STOPPED_LOCALIZATION 16-19 % of the time) and resumed each time.

**False obstacles on the driven path** (live grid at 2.5 Hz, localization OK, robot moving; lethal cells in the core
footprint along the next 4 m the robot actually drove, the path taken from `/localization/pose`):

| | night | day |
|---|---|---|
| updates while moving | 2920 | 2412 |
| would-block, all | 116 (4.0 %) | 34 (1.4 %) |
| ... at places the static map marks lethal too (tight passages / thresholds the robot drove with cm to spare: start / end hall (91, -66), the narrow passage (181.6, -94.5), the SE entrance threshold (163, -44), (155, -20)) | 94 | 28 |
| ... elsewhere (static map free: people walking with the robot, the SE building inside (165, -50 / -59)) | 22 (0.75 %) | 6 (0.25 %) |

**Obstacles compared with the static map** (cells 2-10 m from the robot every 2 s; static map = v0002 products):

| | night | day |
|---|---|---|
| known structure (static obstacle >= 0.5 m: walls, trunks, columns, benches) marked lethal / unknown | 63 / 12 % | 63 / 11 % |
| static steps (curbs, planters) lethal / unknown | 49 / 18 % | 46 / 15 % |
| overhang-only cells (canopy, roofs, lintels) wrongly lethal | 5.1 % | 4.7 % |
| driven, statically free cells lethal (people, the operator) | 5.1 % | 6.0 % |
| samples with an obstacle on driven-free cells within 3 m of the robot (the operator walking beside it) | 75 % | 72 % |

The "structure free" share (25 %) is low foliage, vegetation edges and alignment at cell edges (see the offline
diagnosis); curbs are lethal or unknown in two thirds of the views: unknown at range (ground not observed at grazing
angles), lethal from ~6-8 m on. Overhang cells marked lethal are mostly vegetation under the crowns (5 %).

**Shadow commands** (where the mission was FOLLOWING / DETOUR, the robot within 0.5 m of the route and moving
> 0.3 m/s): the operator drove at 0.94 m/s median (joystick at its 2 m/s turbo scale), twice the stack's 0.5 m/s, and on
another line than the graph's centerline (on the route only 30 % of the time), so command agreement is weak by
construction: shadow speed median 0.45-0.47 m/s, turn direction agreement 0.59-0.60, curvature correlation 0.18-0.20.
The controller gave no command (TEB "trajectory not feasible" / NO_VALID_CMD, mbf retries) in 30 % of those samples,
uncorrelated with obstacle proximity (27 % stops overall; 40 % with a lethal cell < 0.2 m from the footprint, 19 % with
none within 1 m): TEB started from the operator's 0.94 m/s and a pose it did not reach itself. Closed-loop tracking is
measured in the simulation below instead.

**Plan / control times**: route plans 9-42 ms (150-200 m, 8 waypoints); A* detours inside the corridor a few ms (not
logged separately); TEB at 10 Hz within mbf (0.08-0.11 core).

### Closed loop: kinematic simulation on the campus geometry (`tools/nav_sim.py`, `sim_scenarios.py`)

The simulation covers what the bags cannot. `nav_sim.py` replaces the robot, the localization and the live layer;
everything else is the real stack plus the **real twist_mux with the robot's current configuration**
(`tools/sim_twist_mux_robot.yaml`): skid-steer kinematics integrating the twist_mux output (first-order lag 0.15 s,
1 m/s², yaw-rate slip 0.92, 0.5 s command timeout like the Husky controller), TF map -> odom (offset and rotated,
map != odom), a scripted `/localization/status`, and a live layer built from the map's geometric obstacles
(traversability reasons obstacle / step / slope / rough; cells the robot drove are left out as map artifacts) plus
scripted people (discs) and barriers, seen through a 2D ray cast (tall obstacles and people occlude) and remembered,
published on the real node's topics. Ground truth: footprint clearance to obstacles / people, speed, cross-track to the
planned route. One scenario at a time. `sim_run.sh interactive <out>` runs the same set-up without a goal for the
navigation GUI (disarmed, arming allowed, dead-man L2 held by the simulator; `/sim/command` places people, LOST
windows, dead-man releases, joystick takeovers; `/initialpose` and `/localization/relocalize` give a short LOST -> OK
cycle).

| scenario (map v0002, wall-clock time) | expected | outcome | time | path | clearance static / people | cross-track median / p95 / max | detours / re-routes |
|---|---|---|---|---|---|---|---|
| S1 follow: wide driven paths, edges 93-91-92-165 (135 m) | SUCCEEDED | SUCCEEDED | 272 s | 133 m | 0.40 m / - | 0.01 / 0.08 / 0.26 m | 0 / 0 |
| S2 detour: two people standing on the centerline (4.2 m wide path) | SUCCEEDED | SUCCEEDED | 273 s | 134 m | 0.40 / 0.63 m | 0.02 / 0.17 / 1.23 m | 1 (9.8 m) / 0 |
| S3 re-route: barrier across the whole path (edge 163) | SUCCEEDED | SUCCEEDED | 412 s | 188 m | 0.20 m / 5.4 m | 0.03 / 1.13 / 3.23 m | 3 / 2 (back to the junction, around; the 12 m barrier also crossed a second edge) |
| S4 localization: DEGRADED 20-45 s, LOST 70-85 s | SUCCEEDED | SUCCEEDED | 302 s | 133 m | 0.40 m / - | 0.01 / 0.08 / 0.28 m | 0 / 0 |
| S5 joystick takeover 40-46 s, resume at 60 s | SUCCEEDED | SUCCEEDED | 292 s | 133 m | 0.40 m / - | 0.02 / 0.08 / 0.26 m | 0 / 0 |
| S6 people: one crossing back and forth at 1.2 m/s, one walking towards the robot along the path, one crossing later | SUCCEEDED | SUCCEEDED, **with contact** | 283 s | 134 m | 0.40 / -0.30 m | 0.02 / 0.52 / 1.21 m | 2 / 0 |
| S7 goal only reachable over inferred edges (allow_inferred false) | REFUSED | REFUSED ("goal 18.3 m from the driven graph") | 0 s | - | - | - | - |
| S8 narrow driven path (edge 176: p10 width 1.24 m, minimum 0.37 m) | SUCCEEDED | FAILED after 45 s at 5 m (stuck at the pinch, no alternative) | 45 s | 5 m | 0.57 m / - | 0.13 / 0.13 / 0.24 m | 1 / 0 |

- Speed never above 0.5 m/s (all scenarios). S4: 0.25 m/s while DEGRADED (max and mean 0.25), stop within 0.6 s of
  LOST (0.5 -> 0.03 m/s with the simulated 1 m/s²), resumed 3 s after OK as configured. S5: the joystick's zero command
  through the real twist_mux stopped the robot in 0.5 s (0.42 -> 0.03 m/s), the mission went OVERRIDE -> PAUSED and
  stayed still until `~resume`.
- CPU in the simulation (the live layer is simulated): move_base_flex 0.07-0.08 core (0.14 in S8 with TEB failing
  continuously), route manager 0.02, gate 0.008, twist_mux 0.003.
- **S6 contact**: the simulated people never yield. The person crossing at 1.2 m/s came from the side and walked into
  the robot's side while it drove at 0.5 m/s (it had braked to 0.03 m/s 0.6 s later); the front slow-down covers
  obstacles *in front*, not this. The stack has no motion prediction for people (TEB treats costmap cells as static,
  the live layer updates at 2.5 Hz): around crossing pedestrians it relies on them yielding, as a person-sized robot at
  walking speed does. Mitigations if needed: lower `max_speed` in crowded areas, a wider proximity sector (slows down
  next to the operator too), TEB dynamic obstacles (costmap_converter tracking).
- **S8**: the pinch of edge 176 (minimum width 0.37 m in the map; the robot passed it with the operator) is narrower
  than TEB's clearance (exact footprint + 0.2 m on a 0.1 m costmap fed by 0.2 m cells): TEB reported the trajectory
  infeasible, the stuck watchdog stopped the mission, it found no alternative without the edge and ended FAILED after
  45 s. Such passages are for the operator.
- S6 and S8 ran with the proximity slow-down and the stuck watchdog, S1-S5 and S7 without them; S1-S5 have no obstacle
  within 2 m in front and no stall, so these do not apply there.

**Slow near the unexpected, S2 and S6 with and without the cap** (mean robot speed while moving, binned by the
footprint's distance to the nearest person):

| scenario | outcome / time | speed at < 1 m / 1-2 m / 2-3 m / > 3 m from people | min clearance to people | capped |
|---|---|---|---|---|
| S2 two people standing on the path, no cap | SUCCEEDED 273 s | 0.50 / 0.50 / 0.50 / 0.50 m/s | 0.63 m | - |
| S2 with the 0.3 m/s cap | SUCCEEDED 288 s | **0.28 / 0.33 / 0.42** / 0.49 m/s | 0.62 m | ~18 s |
| S6 crossing / oncoming people (never yield), no cap | SUCCEEDED 283 s, contact at 0.50 m/s | 0.34 / 0.46 / 0.47 / 0.49 m/s | -0.30 m | - |
| S6 with the cap | SUCCEEDED 290 s, contacts at **0.30** and 0.48 m/s | **0.26 / 0.32 / 0.37** / 0.48 m/s | -0.28 m | ~16 s |

- No cap without a person near: every sighting had a person within 3.5 m (the simulated live layer holds only the
  static map's obstacles besides the people, so this does not test vegetation; see below).
- S6, first crossing (1.2 m/s from the side, out of an occlusion): the person was first in the live grid 1.2-1.5 m from
  the footprint, the cap engaged 1 s before the contact and the side contact happened at 0.30 m/s instead of 0.50.
  Second contact (only in this run: the slower robot reached another crossing at another moment): that person walked
  out of a hedge (static obstacle cells, occluding in the simulator and inside the static mask's 0.5 m tolerance)
  1.2 s before the contact; nothing was in the live grid in time. A pedestrian who never yields and walks into the
  robot's side from cover is not avoidable without prediction; the cap lowers the speed whenever people are seen near,
  which is the condition for them to step aside and for the front slow-down / stop to work.
- On the robot the cap will also trigger on what the live layer marks and the static map does not hold: the operator
  walking beside the robot (in the shadow runs an obstacle on driven, statically free cells was within 3 m in 72-75 %
  of the samples), and vegetation edges / low foliage (12-14 % of the live lethal cells were statically free). With the
  operator within 3 m the autonomy runs at 0.3 m/s: to go faster the operator walks behind the robot (more than 0.5 m
  behind its rear bumper does not count). The frequency of vegetation triggers is still to be measured on a shadow run of a new
  outing.

### Navigation grid against path graph

200 random pairs of points of v0008 on known ground, one in four with permission for seen ground, with the route the robot
would get (planned, round the narrow places, shaped). The grid finds the 200, the graph 179 (the other points are 18-99 m
from its nearest usable edge). On those 179, median (95th percentile):

| | grid | graph |
|---|---|---|
| length (m) | 349 (747) | 390 (788) |
| turning (deg / 10 m), planned / shaped | 15 / 15 (27) | 122 / 20 (40) |
| zig-zags per 100 m, planned / shaped | 2.2 / 1.8 (5.8) | 25 / 3.0 (6.5) |
| closest obstacle (m) | 0.73 | 0.66 |
| length on ground that needs no permission (%) | 100 | 94 |
| planning (s of CPU) | 0.29 (0.60) | 0.05 |
| whole start: planning, ways round, shaping (s of CPU) | 1.3 (3.1) | 1.4 (2.5) |

The planned grid route costs at most 3.5 % more than the cheapest path over all the cells.

### Route shaping, narrow passages and doors

**Shaping on many routes**: random pairs of points on driven edges (>= 40 m apart, driven-only routes) + 8 named
routes, graph route compared with the shaped one; medians over the random routes (turn = total absolute heading change,
heading over +-0.5 m; zig-zags = reversals of the turning direction with >= 5 deg turned; clearance = robot center to
non-walkable ground; lethal cells = static geometric obstacle cells, also those on driven cells, under the footprint
swept along the path). v0004 and v0002 were measured without the escape step and with the per-pose narrow width;
v0005 (below) with both.

| | v0004 (59 routes, 26.2 km) graph -> shaped | v0002 (79 routes, 35.7 km) graph -> shaped |
|---|---|---|
| length | 399 -> 361 m (total -8.2 %; shorter in 100 %) | 417 -> 389 m (total -8.5 %) |
| heading change | 103 -> 15 deg / 10 m | 109 -> 19 deg / 10 m |
| zig-zags | 26 -> 4.2 / 100 m | 26 -> 4.6 / 100 m |
| curvature p95 | 0.62 -> 0.15 1/m | 0.67 -> 0.16 1/m |
| lethal cells under the footprint | 55 -> 48 (fewer in 78 %, more in 8 %: +1-5 cells) | 56 -> 46 (fewer in 86 %, more in 10 %) |
| clearance to non-walkable ground, p5 | 0.98 -> 0.76 m (corners cut, >= min(0.7 m, the graph route's) on walkable ground) | 0.93 -> 0.76 m |
| on non-walkable (uncertain) ground | 0 -> 0.1 % of the length (narrow passages centered on the traversable ground) | 0 -> 0.2 % |
| narrow-passage mode | 12 % of the length (median, padding included) | 20 % |
| time per route (development PC under load) | 1.9 s median, 4.0 s max (0.6 / 1.2 s at a lighter load) | 2.0 s, 4.0 s |

Named routes (v0004): S1 wide path 135 -> 126 m, 88 -> 5 deg / 10 m; around (-43, -52) (the skeleton's medial axis
around tree pits on a paved plaza) 113 -> 103 m, 119 -> 19 deg / 10 m, lethal cells 16 -> 11; into the SE building
past (163, -50) 130 -> 104 m, 125 -> 26 deg / 10 m; the lab corridor 57 -> 56 m, geometric clearance min 0.26 -> 0.40 m
(centered). At (163, -50) the walkable strip itself is the limit (west of it the surface is "uncertain", not walkable):
the path cannot use that space unless the surface layer calls it paved (close-range surface rule, off by default) or
`shape/walkable: traversable` (uncertain ground counts; v0004: similar statistics, corridors over gardens: not the
default).
v0005 (12 random + 8 named routes, with the escape step, the static-obstacle segment rule and the windowed narrow
width): 20 of 20 shaped, lethal cells under the footprint 1305 -> 697 in total (median 35.5 -> 7.5 per route, more
than the graph route in 0 of 20), 120 -> 24 deg / 10 m, zig-zags 26 -> 4.5 / 100 m, 4.1 % of the length in
narrow-passage mode (median), 2.5 s max per route.

**Simulation** (`tools/nav_sim.py` + the real stack on wall-clock time, map v0004; scenario sets `lab`, `shape`, `doors`
of `tools/sim_scenarios.py`). Lab corridor (relevo (105.0, -114.3) <-> the lab, 57 m, narrow-passage mode over ~50 m
of it):

| run | result |
|---|---|
| L1 relevo -> parking (90.35, -65.3), empty | 51 m at 0.21 m/s mean (p10 0.16, max 0.25), min static clearance 0.20 m (cell-quantized), 0 contacts; stops 5.4 m before the parking spot: the columns beside it are inside the footprint + margin (narrow blockage; the last meters by joystick) |
| L2b the hall in front of the lab (90.1, -69.7) -> relevo, empty | SUCCEEDED, 50 m in 232 s, 0.22 m/s mean, 0 contacts |
| L3-L10 relevo -> the hall, seeded random boxes (0.3-0.5 m, against a wall or anywhere: gaps 0.43-1.04 m) and people standing 20-60 s | 8 of 8 without contact: stopped 3.8-6.3 m before the first obstacle (narrow blockage, card «Modo estrecho: paso bloqueado»), waited, no alternative (one way in), waited for the operator until the scenario's 420 s; a person who walks away clears it and the robot goes on (L8). It never squeezes past a box: no gap left is wide enough for the footprint + TebNarrow's 2 x 12 cm |

«Volver al lab» drives the corridor towards the parking spot and stops before it; the last meters are for the joystick:
parked, the walls are within 1-8 cm of the footprint, so the robot neither reaches the spot nor leaves it on its own. Shaping, the same requests with `shape:=false` and with the default (all SUCCEEDED, 0 contacts): R1 (S1 start
-> (-30, -48)) 132 -> 126 m, 271 -> 253 s (-7 %), min static clearance 0.40 -> 0.80 m; R2 ((-30, -48) -> (-128, -70))
165 -> 141 m, 383 -> 321 s (-16 %); R3 ((120, -20) -> (170, -80), SE building) 127 -> 105 m, 309 -> 252 s (-18 %).

Doors (a door across the lab corridor 12 m into a 24 m route; the simulated door opens N s after the robot comes within
3 m; glass is invisible to the simulated LiDAR while closed):

| run | result |
|---|---|
| D1 automatic, opens 3 s after the trigger | SUCCEEDED in 111 s: stops 1.2 m before the line (DOOR_WAIT), crosses 1.4 s after it opened at 0.2 m/s, 0 contacts |
| D2 automatic glass (2 s) | SUCCEEDED in 115 s: crosses after the 6 s glass wait, 0 contacts |
| D3 manual glass, opened after 15 s, the operator confirms 3 s later | SUCCEEDED in 122 s: crosses on the confirmation, 0 contacts |
| D4 never opens | waits in front (operator card after 30 s) until the scenario cancels it at 300 s, 0 contacts |
| D5 automatic glass slower than `door_glass_wait_s` (opens 20 s after the trigger) | known limit: crosses after 6 s into the still-closed glass, contact at 0.20 m/s. Mark slow automatic glass doors `door: manual` (operator confirmation) or raise `door_glass_wait_s` for them |

Map v0005 (the v0004 scenarios moved onto v0005 with the rigid fit of the 2026-11-30 session's keyframes around the
lab, yaw +0.61 deg, residual < 4 mm, which reproduces the v0005 relevo / lab points to 1 cm; `sim_campaign.py one`,
0.5x simulated time, no starved run): hall -> relevo SUCCEEDED in 234 s (v0004 232 s); relevo -> hall, empty,
SUCCEEDED in 243 s; D1 automatic door SUCCEEDED in 108 s (v0004 111 s); R1 shaped SUCCEEDED in 252 s (v0004 253 s);
all without contact. **The corner 4.5 m out of the relevo** (0.07 m side gap for the footprint) is harder on v0005:
going in (relevo -> lab) TEB backed and turned there in both v0005 runs (4 speed reversals, then through; in the run
with boxes it pivoted in place, 6 turn reversals in 20 s without CPU starvation, and the mission went BLOCKED "no
progress for 30 s", reported as `dest_blocked` because the lab edge is the only way). The same scenario on v0004 went
through without reversing. v0005's `global_occupancy` has ~10 occupied cells at the corner's exit (around
(100.0, -110.9)) up to 0.5 m from any v0004 obstacle cell. On the robot: be ready to joystick through that corner, or
start lab routes from the hall.

### CPU

Development PC (i7-11700); cores = CPU time / wall time (`lidar_localization/tools/cpu_monitor.py`), during the
shadow runs:

| node | shadow night avg / p95 | shadow day avg / p95 | RSS | robot i7-9700TE estimate (x1.5-2) |
|---|---|---|---|---|
| `live_traversability` (5 Hz scans, 2.5 Hz classification, 24 m) | 0.50 / 0.90 | 0.36 / 0.76 | 175-185 MB | 0.55-1.0 |
| `move_base_flex` (TEB 10 Hz + global and local costmaps) | 0.11 / 0.23 | 0.08 / 0.24 | 150-165 MB | 0.15-0.4 |
| `route_manager` | 0.04 / 0.07 | 0.03 / 0.06 | 150 MB | ~0.07 |
| `cmd_gate` | 0.02 | 0.01 | 55 MB | ~0.03 |
| **nav_bringup total** | **0.67** | **0.49** | | **0.8-1.4** |
| for reference: FAST-LIO / lidar_localization (with the replay's restarts) | 0.83 / 0.24 | 0.75 / 0.17 | | |

Per call (medians): live layer parse 1.2 ms, scan (deskew + clearing + memory) 40-42 ms, classification 89-99 ms,
publishing 3 ms. The live layer is the main cost, hence robot.launch's reduced profile `live_process_every:=3
live_update_every:=2 live_window_m:=20` (3.3 Hz scans, 1.7 Hz classification; estimated ~0.3 core on the PC, ~0.5 on
the robot). Raise it if the CPU allows (measure with `top` / `cpu_monitor.py` with FAST-LIO, lidar_localization, the
multispectral capture and the driver running).

The fine near zone (2026-12-16 lab bags, `tools/live_layer_offline.py --every 2`, process time of its own calls): 15-17
ms per processed scan (adding points every 2nd one, the visibility test every one) and 4.5 ms per classification, so
0.09-0.10 core at nav.launch's 5 Hz / 2.5 Hz and ~0.06 at robot.launch's 3.3 Hz / 1.7 Hz (robot estimate 0.09-0.12).
`near_enable:=false` removes it. Its cloud (20 000-37 000 points in the lab, ~0.4 MB) is only built for subscribers.

## Safety chain and the robot's twist_mux

Clearpath's inputs, read from the 2026-11-30 bags (`/diagnostics_agg`, twist_mux status;
`/husky_velocity_controller/cmd_vel` is published by `/twist_mux`, nobody publishes `/cmd_vel`), and the autonomy's
own input, which husky_manager adds (`config/husky_control_extras.yaml`,
[husky_manager_integration.md](husky_manager_integration.md#twist_mux-the-autonomys-own-input)):

| twist_mux input | topic | timeout | priority |
|---|---|---|---|
| joy | `joy_teleop/cmd_vel` (teleop_twist_joy, only while its enable button is held) | 0.5 s | 10 |
| kb | `kb_teleop/cmd_vel` | 0.5 s | 9 |
| interactive_marker | `twist_marker_server/cmd_vel` | 0.5 s | 8 |
| nav | `nav/cmd_vel` (cmd_gate in the autonomy unit, `armed_topic:=/nav/cmd_vel`) | 0.5 s | 5 |
| external | `cmd_vel` | 0.5 s | 1 |
| lock e_stop | `e_stop` (Bool) | none | 255 (blocks every input, the joystick too) |

So the joystick always overrides autonomy while its enable button is held (holding it with the stick centered = stop),
and so do the keyboard and the interactive markers. Never publish `/e_stop` for an autonomy stop: it locks the joystick
out as well (the gate's STOP latch is the autonomy stop). `cmd_gate` publishes to `cmd_vel_out`: `/nav/cmd_vel` in
the autonomy unit, so that no other `/cmd_vel` publisher (for example husky_manager's old move_base `nav.launch`) can
be mistaken for the navigation; the launch default is `/cmd_vel` ("external", priority 1). Never run husky_manager's
`nav.launch` (move_base publishing `/cmd_vel`) at the same time as this stack.

Layers of protection, from the operator down:
1. joystick enable button = immediate override in twist_mux;
2. the route manager pauses the mission whenever the joystick is used and resumes it only on `~resume` or a fresh
   dead-man press after the takeover;
3. the gate zeroes the output on its STOP latch (GUI button, joystick STOP button), joystick use, `/e_stop`, LOST
   localization, stale inputs, and unless the autonomy dead-man (L2, `deadman_axis:=2`) is held with fresh `/joy`
   messages;
4. the hardware e-stop (HuskyStatus `e_stop`) cuts the motors.

The navigation GUI is not part of the chain (its WiFi link may drop; missions continue without it).

## Robot deployment

nav_bringup runs in the robot's overlay workspace with `lidar_localization`, `wheel_odom_fix`, `map_session_logger`
and `umh_map_builder` (Python modules); it has messages, so `catkin_make` builds it. `deploy/` holds the push, the
installer and the pre-flight check ([deployment.md](deployment.md), [robot_runbook.md](robot_runbook.md));
`roslaunch husky_nav_robot robot.launch mode:=nav` starts the stack as a dry run unless `armed:=true` (the dead-man
defaults to the DS4's L2, `deadman_axis:=2`). `deploy/install_robot.sh` prints the missing apt packages as one
`sudo apt install` line; for navigation: `ros-noetic-move-base-flex`, `ros-noetic-mbf-msgs`,
`ros-noetic-teb-local-planner`, `ros-noetic-costmap-2d`, `ros-noetic-global-planner`, `ros-noetic-costmap-converter`,
`ros-noetic-twist-mux` and `python3-pil`. Map version on the robot: `<map_root>/<version>/` with `products/` (costmap,
path graph, traversability tiles; ~42 MB) besides the tiles.

**lidar_localization `~transform_tolerance`: 0.3-0.5 s for navigation** (node default 0.1 s; robot.launch sets 0.3 s).
TEB transforms the robot pose into the plan's frame at the pose's stamp; `map -> odom` is future-dated only by this
tolerance, and FAST-LIO's latency exceeded 0.1 s often enough in the replays to make TEB fail ("Could not transform
the global plan", TF extrapolation 0.05-0.3 s); the shadow runs used 0.5 s.

Start on the robot (on top of the robot's services; FAST-LIO, wheel_odom_fix, the session logger and
lidar_localization are included; [deployment.md](deployment.md)):
```bash
roslaunch husky_nav_robot robot.launch mode:=nav                                   # dry run: /nav/cmd_vel_dryrun
roslaunch husky_nav_robot robot.launch mode:=nav armed:=true                       # L2 held = 0.3 m/s, R2 held = 0.7 m/s
roslaunch husky_nav_robot robot.launch mode:=nav allow_arm:=true                   # arm / disarm later (GUI, set_armed)
rosservice call /nav/cmd_gate/set_stop "data: true"     # autonomy STOP (false: release + resume the route)
# drive a route (map xy of the current version, or lat/lon / GeoJSON):
rostopic pub -1 /nav/route_manager/follow_route/goal nav_bringup/FollowRouteActionGoal \
  '{goal: {waypoints_map: [{x: -30.0, y: -48.0}], start_from_robot: true}}'
rosservice call /nav/route_manager/pause "{}" ; rosservice call /nav/route_manager/resume "{}"
rostopic echo /nav/route_manager/status ; rostopic echo /nav/cmd_gate/state
```

## First robot test plan

Goal: verify on the robot what the bags and the simulation cannot (CPU with everything running, TF timing, the real
twist_mux / joystick chain, TEB on the real skid-steer dynamics), at low speed, with the operator able to stop
everything at any moment.

0. **Before going out (lab, robot on its wheels, motors not used)**: build the overlay, run the unit tests on the
   robot (`deploy/install_robot.sh --tests`, Python 3.8 and its numpy), `deploy/check_robot.sh --mode nav` and
   `robot.launch mode:=nav` (dry run: `/nav/cmd_vel_dryrun`, nothing listens to it). Check:
   `rostopic hz /nav/live_traversability/obstacles` (~1.7 Hz with robot.launch's reduced profile),
   `/nav/route_manager/status`, `rosnode info /move_base_flex` publishes `/nav/cmd_vel_raw` (NOT `/cmd_vel`),
   `rostopic info /cmd_vel` has no publisher, `top`: live_traversability < 0.8 core, FAST-LIO `/odometry/fastlio` still
   10 Hz with the multispectral capture running.
1. **Dry run outdoors (shadow, 10 min)**: open, wide, driven path with few people (for example the plaza / wide path
   from (95, -27) to (22, -35), 88 m on v0005, corridor at least 4.2 m wide). Localization OK. The operator drives by joystick at walking
   speed while the stack runs with `robot.launch mode:=nav shadow:=true` (joystick ignored, `/nav/cmd_vel_shadow`) and
   a route along that path: RViz shows the local costmap (operator, people, trees, curbs lethal; ground, canopy not),
   and `/nav/cmd_vel_shadow` follows the route.
2. **Joystick chain check (wheels in the air first, then robot still)**: autonomy armed (`robot.launch mode:=nav
   armed:=true slow_speed:=0.2`, dead-men L2 = `deadman_axis:=2` and R2 = `deadman_fast_axis:=5` by default; check the layout with `rostopic echo
   /joy_teleop/joy`: the teleop enable is button 4 = L1, turbo 5 = R1), no goal: `/cmd_vel` silent. Send a 5 m goal:
   the robot must not move until L2 is held; release it -> stops within ~0.1 s (HELD), press it -> continues; switch the
   controller off / walk out of Bluetooth range -> stops within ~0.5 s (measure: see robot_runbook.md); L1 + stick ->
   twist_mux selects joy (priority 10), the mission goes PAUSED; releasing L1 with L2 still held must NOT restart it;
   release and press L2 -> continues; GUI STOP -> stops, L2 does not release it, «Reanudar» does.
3. **First autonomous meters (0.2 m/s)**: 20-30 m straight on the wide path, operator walking beside with the
   joystick (L2), a colleague as spotter. Then 0.3 m/s (L2), then R2, walking behind, for the full 140 m route of
   [robot_runbook.md](robot_runbook.md#outing-2-first-autonomous-routes) (scenario S1 of the simulation).
4. **Behaviors (0.3 m/s)**: a person steps onto the path 6-8 m ahead and stays (detour inside the corridor or stop);
   a person crosses (stop / slow, resume); `rosservice call /localization/relocalize` (LOST -> stop, resumes 3 s after
   OK); joystick takeover mid-route (PAUSED, then `~resume`).
5. **Record**: the SLAM bag (`deploy/record_slam_bag.sh`; with the raw data it records the route manager, the gate,
   the live grid, the local costmap, `/move_base_flex/exe_path/*`, `/localization/*`, every velocity command and the
   joystick) and `top -b -d 5` to a file (CPU per process). The black box ([nav_blackbox.md](nav_blackbox.md)) records
   most of these continuously.
6. **Abort (release the dead-man / take the joystick, then stop the test) if**: the robot moves with the dead-man
   released or ignores the joystick; any speed > 0.55 m/s (`/odometry/wheel_fixed`); it heads off the paved path or
   > 1 m from the route on a wide path; it does not stop for a person in front (> 1 m before contact); localization
   not OK while it keeps moving; oscillation / repeated pivoting in place; `/odometry/fastlio` < 9 Hz or the CPU
   saturated. Not part of the first tests: the start / end hall (narrow door with threshold, see Open issues), night,
   crowds, ramps.

## Testing at scale

Unit tests and hand-written scenarios check the cases someone thought of. Three tools look systematically for the
others (livelocks, oscillations, waits without a reason, output that must be zero); `deploy/predeploy_check.sh` runs
them all before a push ([deployment.md](deployment.md), "Before pushing"). The PC tools take their paths (map root,
outputs, ROS environments) from [dev/dev_env.sh](../dev/dev_env.sh) (`NAV_*` variables).

**1. Property tests of the mission core** (`test/mission_fuzz.py`; `test/test_mission_properties.py` in the normal unit
tests; failing seeds kept in `test/mission_fuzz_regressions.json`). One seed = a synthetic campus graph (4 x 3 blocks
of ~30 m, random widths, inferred edges, a dead end) and the navigation grid of the same paths, planned on the grid or,
with `--planner graph`, on the graph (same world, start and request; from generator 3 on the paths are paved bands of their p10
width between walls: a static c-space given to the mission (`set_cspace`: route shaping, narrow passages on the 0.9-1.4 m
edges) and walls in the live layer and for the robot; generator 4, the default, also has the narrow places of
`min_free_width_m`, which the operator takes the robot across; `--version 3`: without them, `--version 2`: no walls), a
random request (via
points / drawn line / edge sequence, multi-stop, inferred allowed or not, final heading) and random events, played
against the REAL `Mission` and `CmdGate` through a copy of route_manager_node's glue, with stand-ins for the rest: a
skid-steer robot, a path-following controller (pure pursuit, stops in front of obstacles within a per-seed TEB
clearance of 0-0.2 m (TebNarrow 0-0.12 m), backs up when it cannot turn in place, fails after 4 s, random failures),
the live layer (24 m window in a rotated odom frame), twist_mux and an operator. Events: people / boxes / walls across
the corridor / pinches / crossing and oncoming people appearing ahead and vanishing or staying, dead-man released,
controller silent, takeovers (driving the robot off the route), STOP, GUI pause / resume / cancel / new goal,
localization DEGRADED / LOST / OUT_OF_MAP / stale, pose missing, live layer stale, e_stop, controller failures; then a
calm phase in which the operator clears every wait. Doors are not in the generator (they are covered by
`test_path_shape.py` and the simulation).

Invariants checked at every step:
- **livelock**: no progress, re-route, new route or explicit wait for more than stuck_s + blocked_wait_s + 10 s;
- **oscillation**: > 8 FOLLOWING / DETOUR / BLOCKED transitions in one no-progress episode without any input change;
- **reason**: every wait has its explicit reason; no WAIT / STOPPED_LOCALIZATION while everything is fine;
- **motion**: gate output zero with the dead-man released / STOP / LOST / stale / joystick / e_stop; controller idle
  whenever the mission is not active; speed caps;
- **reroutes** bounded; **progress** monotonic except new routes and operator driving;
- **waypoint**: a waypoint where the route turns back is passed only after the robot was within `goal_stuck_tol_m`
  (+ 0.5 m) of it, unless the operator drove the robot;
- **stuck**: "no progress" only when the progress on the current route grew less than `stuck_min_progress_m` (+ 1 m) in
  the last `stuck_s`;
- **rejoin**: a route resumed with the robot > 3 m off it goes through a connector;
- **ground** (grid): routes on cells their request may use and off the closed zones, but for the approach of a robot that
  stands off them; detours on cells the robot may use;
- **reroute**: on the graph, no re-route of an edge already closed; no "no alternative" just because the blocked point lies on a
  route segment without a graph edge; no re-route longer than the limit unless the operator stand-in accepted it (it
  accepts a waiting long re-route after 1-20 s with p 0.7, always in the calm phase, on its own random stream);
- **goal**: SUCCEEDED only with the robot within `goal_tolerance_m` (+ 0.5 m) of the route's end (`goal_stuck_tol_m`
  + 0.5 m for `goal_reached_near`);
- **terminate**: the calm phase ends in a terminal state or an explicit operator wait;
- **feedback**: JSON without NaN; one **done**; no **crash** (exception) of the core.

A seed takes ~2-4 s on the graph and ~10 s on the grid (Python 3.8); `--jobs` runs them in parallel.
```bash
python nav_bringup/test/mission_fuzz.py --seeds 0:2000 --jobs 8 --out fuzz.json      # campaign; failing seeds + repro
python nav_bringup/test/mission_fuzz.py --seed 108 -v                                 # one seed: events + transitions
python nav_bringup/test/mission_fuzz.py --seeds 0:200 --set reroute_max_factor=1.2 --set reroute_max_extra_m=10
NAV_BRINGUP_SRC=<copy>/nav_bringup/src python nav_bringup/test/mission_fuzz.py ...   # against another copy of the core
```
The regression file keeps `regression` seeds (must pass), `known_bug` seeds and open `known_issues` (run and reported,
never failing the unit tests; `--known <file>` does the same for a campaign, without it `mission_fuzz.py` is strict).
`test_mission_properties.py` runs 4 fixed random seeds on the grid and on the graph (there, generator 2), every
regression seed with its planner and generator, the known bugs, the long re-route confirmation (`--set` as above, with a
mutation that removes the limit and must be flagged) and a livelock mutation check: with the blockage-episode rule
removed in-process (wait restarted at every BLOCKED entry, detours not checked against the stretch they rejoin into)
seeds 5 and 172 must be flagged. With that rule removed from a copy of the core, 10 of 400 seeds of generator 2 fail.

**2. Simulation campaign** (`tools/sim_campaign.py`; nightly `tools/sim_nightly.sh`). The real stack in `nav_sim` on
simulated time (`/clock` at `--rate` x wall time; the simulator subclasses `nav_sim.Sim`), one random scenario per seed
over the whole map: start on a driven edge, 1-3 waypoints (driven or, with allow_inferred, inferred), 30 % with a final
heading, 40-260 m. On a map with a navigation grid the waypoints lie within 1 m of the graph, on ground the robot may
use, and both planners reach them, so a seed is the same scenario for both (`--planner graph` runs the stack on the
graph) and they can be compared; people standing / beside / crossing / oncoming and barriers timed to meet the robot; dead-man
releases, takeovers (then a fresh L2 press or «Reanudar»), STOP windows, LOST / DEGRADED. A start on a piece of the
driven graph from which no request can be planned takes another start. Checks per run: outcome with reason, time budget,
stuck (> 45 s still while driving), oscillation (state cycling, pivoting back and forth), collisions with the
simulator's truth (static map obstacles; people contact while moving = WARN), gate output on `/cmd_vel` while it must be
zero, speed caps. The simulated operator clears the way: standing people and barriers near a robot BLOCKED without
alternative for 60 s leave, so the rest of the route is tested too. 120 s BLOCKED with none of them near is a static
block: the run stops as a budget timeout (WARN) and the finding names the map place. A failing run keeps scenario +
seed, `sim.bag`, the node logs, rosout and, with `--blackbox`, the black box's incidents; `sim_campaign.py one
<scenario.json> <out>` reproduces it. Report `summary.md` / `summary.json`; exit code 0 clean, 1 failing runs, 75 only
INCONC runs, 2 master busy.
```bash
python nav_bringup/tools/sim_campaign.py campaign <out> --n 30 --seed0 100 --port 11501 --blackbox  # LATEST map, 0.5x
python nav_bringup/tools/sim_campaign.py one <out>/c00105/scenario.json <repro dir> --rate 0.5
python nav_bringup/tools/sim_campaign.py campaign <out graph> --planner graph --n 30 --seed0 100    # the same on the graph
python nav_bringup/tools/sim_campaign.py gen <seed>          # print a scenario; report <out>: rebuild the summary
```
`--max-budget-s S` keeps only seeds whose time budget is <= S simulated seconds (the predeploy check: 4 routes
<= 450 s); `--deadline HH:MM` starts no run after it. A run takes ~0.6 x its time budget in simulated time, so
~0.6 x budget / rate + 20 s of wall time (v0005's routes average a 670 s budget: ~14 min each at 0.5x). The nightly
soak (`sim_nightly.sh`, cron line in its header) runs `SIM_N` 12 routes at 0.5x on the LATEST version (no run after
`SIM_DEADLINE` 03:30), then `FUZZ_N` 1500 property-test seeds in chunks of 250 (no chunk that would end after
`DEADLINE` 04:55), new seeds every night, one line per night in `history.tsv`.

**Simulated time and CPU starvation.** A starved stack falls behind `/clock`, and its result says nothing about the
code. The closed-loop tools therefore measure their own starvation (the stack's missed-rate warnings, late controller
cycles, late simulator steps, `/clock` jumps; for the shadow replay, input gaps and latencies: criteria in
[deployment.md](deployment.md)) and call a starved run **INCONC** (listed, neither pass nor failure). Default rates:
`SIM_RATE` 0.5 (`sim_campaign.py`, the nightly soak, the predeploy check, `nav_blackbox/tools/incident_tool.py sim`),
the only rate at which the stack never reported a missed rate on an idle PC and every result matched across runs; at
1x and 2x the results changed with the machine's load (pivoting in place, timeouts of routes that succeed at 0.5x), all in
runs flagged as starved. `SHADOW_RATE` 0.25: the clean replay matched a replay at normal priority (localization OK 93
against 94 %); 0.5x was starved in 1 of 2 runs and lost 4-5 points of OK. A loaded PC gives fewer valid runs, not wrong
ones. The test tools run under `tools/resguard.py` (nice 19, a few pinned CPUs, a RAM cap; [deployment.md](deployment.md));
any other job can use the same policy:
```bash
python3 nav_bringup/tools/resguard.py run --label X --tsv res.tsv --json res.json -- <command>   # any job, same policy
python3 nav_bringup/tools/resguard.py summary <out>/resources.tsv                                # mean / peak
```

**3. Map consistency** (`tools/map_check.py --map-root <map_root> --version <version> [--out DIR] [--strict]`,
read-only, no ROS). It reads the navigation grid (`products/navgrid`, required) and checks:
- ERROR: a product the robot needs is missing, or the grid is not the one of this version and of its tiles; a POI more
  than `max_snap_m` from the ground the robot reaches without permission; a reference route
  (`<map_root>/annotations/reference_routes/*.geojson`) that cannot be planned although the map covers it;
- WARN: the driven ground is not one piece over ground that needs no permission (where each piece comes closest to the
  main one, and what lies between them); a reference route that needs permission or leaves the map;
- INFO: driven ground outside the limits of the campus; driven ground behind a place narrower than `min_free_width_m`,
  which the autonomy does not cross; cells under the robot's own path that the costmap blocks for their geometry (the
  local planner sees them in the static layer).

It writes `map_check_<version>.json` / `.md`; exit code = number of ERRORs (WARNs too with `--strict`).

**Evaluation tools.** Shadow replay, simulation scenarios and the offline live layer (results in
[Validation](#validation)):
```bash
nav_bringup/tools/shadow_eval.sh <bag dir> <out> <session name> [rate start duration]   # reads > 2 GB of the bag
python nav_bringup/tools/eval_shadow.py <out>                          # -> <out>/shadow_summary.json
python nav_bringup/tools/sim_scenarios.py <out dir> [--set base|lab|doors|shape] [--only S1,S6] [--planner graph]   # one master at a time
python nav_bringup/tools/extract_scans.py <bag dir> <scans dir> --seg NAME:START:DUR
python nav_bringup/tools/live_layer_offline.py --scans <scans dir>/NAME.npz --odom <fastlio_rec dir> --out <dir>
```
A shadow replay needs the CPU: if FAST-LIO falls behind, the localization guard restarts it.

## Files

| path | |
|---|---|
| `src/nav_bringup/live_layer.py` | live layer core: deskew, voxel memory, range-image clearing, drop rule, wrapper of `elevation` / `traversability`, fine near zone, costmap points |
| `src/nav_bringup/near_cloud.py` | the near zone's cloud (`~near`) and its measurements: free width across a line or a straight motion, widths along a path, footprint clearance, the robot's outline by height; the version's fine map |
| `src/nav_bringup/grid_router.py` | planner on the navigation grid: loading, two-scale search, cost, smoothing, snapping, closed zones, perimeter |
| `src/nav_bringup/route_core.py` | route specs (GeoJSON, lat/lon, map xy, edges), `Route`, progress tracker, corridor wall, blockage check, A* detour, the cells of a blocking obstacle; `GraphRouter`, the planner on the path graph (baseline) |
| `src/nav_bringup/path_shape.py` | static c-space of a map version (walkable / geometric / all-obstacle clearances), route shaping (elastic band, escape), per-pose annotations (narrow passages, doors), corridor from the c-space, doors from the map annotations, path metrics |
| `src/nav_bringup/mission.py` | route manager state machine (time injected, no ROS): narrow-passage mode, narrow places, doors, parking |
| `src/nav_bringup/parking.py` | parking spots of the map annotations and the maneuver into / out of one (turn in place, straight line; ROS-free) |
| `src/nav_bringup/cmd_gate.py` | velocity gate logic and hard limits |
| `nodes/live_traversability_node`, `route_manager_node`, `cmd_gate_node` | rospy wrappers |
| `action/FollowRoute.action`, `srv/PlanRoute.srv`, `srv/GetPathGraph.srv` | route manager API |
| `config/live_layer.yaml`, `costmap_common.yaml`, `costmap_global.yaml`, `costmap_local.yaml`, `mbf.yaml`, `teb.yaml`, `route_manager.yaml`, `cmd_gate.yaml` | parameters |
| `launch/nav.launch` | live layer + route manager + gate + move_base_flex ([arguments](#launch-launchnavlaunch)) |
| `test/test_live_layer.py`, `test/test_route_mission.py`, `test/sim_scan.py` | 53 unit tests (synthetic ray-cast scans; a synthetic path graph; gate: dead-man axis / freshness / presses, STOP latch, arming; mission: holds, STOP, takeover resume, rejoin (also through HELD), two blockages without livelock, controller failures without livelock, re-route edge choice, long re-route waits for the operator, no alternative / destination blocked, final heading turn) |
| `test/test_grid_router.py`, `test/grid_world.py` | unit tests of the grid planner and the mission on it (synthetic grids): no passage lost nor invented by the coarse nodes in random worlds with one-cell gaps and thin walls, also with zones closed; cost against the best path over all the cells; straight and smooth routes; permission for seen ground; snapping and refusals; a drawn line; the files of a version; blockages in a wide place, in a path, boxed in, stuck; narrow places; the perimeter (robot outside, waypoint outside, detour, shaping, corridor, resume) |
| `test/test_near_cloud.py` | the near zone on synthetic scans (a 0.90 m gap measured to the centimetre, a low box remembered beside the robot, a person who left, close returns, footprint empty) and the measurements |
| `test/test_parking.py` | the maneuver on a kinematic robot with lag, slip and localization noise (lab spot: 6 arrivals up to 40 cm and 75° off, within 3 cm), its stops; the mission parking at the end, leaving first, joystick, holds, obstacles, localization, spots from the annotations |
| `test/test_path_shape.py` | 30 unit tests (synthetic c-space with a zig-zag track, a 1.1 m pinch, an island, a doorway): shaping invariants (in the c-space, clearance >= min(0.7, the graph route's), band, topology, centered in the pinch), waypoint anchors, narrow flags, corridor connectivity, perpendicular doors, plan-time warnings, a box against the wall, escape off a small obstacle but not through a doorway threshold, staggered obstacles as a narrow passage, the band kept off static obstacles; mission narrow speeds / controller, narrow blockage without detour, doors: automatic, timeout, glass automatic / manual (GUI confirm, fresh dead-man press); narrow places: round them, stop before them, start / destination on their edge or inside, doors, re-routes; measured narrow places: crossed slowly with the tight controller, too narrow, not measured, outdoors, without a cover layer or open on a side = waits as before (goes on once it widens), the floor out of view while crossing, someone steps in, the fine map keeps one on the route |
| `test/mission_fuzz.py`, `test/test_mission_properties.py`, `test/mission_fuzz_regressions.json` | randomized property tests of the mission core (harness + CLI; 5 unit tests: random seeds, regression seeds, known bugs, the long re-route confirmation and the livelock mutation check; ~1-3 min) |
| `tools/sim_campaign.py`, `tools/sim_nightly.sh` | DEV: simulation fuzz / soak campaign on simulated time (checks, starvation -> INCONC, artifacts, report) and its nightly runner (cron-ready) |
| `tools/resguard.py` | DEV: resource policy of the PC test tools (nice 19, ionice, `MAX_CPUS` CPUs, process-tree sampler `resources.tsv`, `MAX_RAM_GB` cap) |
| `tools/map_check.py` | map consistency checks of a version (read-only): driven ground in one piece, narrow places, cells the costmap blocks on driven ground, POIs, reference routes |
| `tools/extract_scans.py`, `tools/live_layer_offline.py` | DEV: decode bag segments; the live layer offline compared with the static map |
| `tools/shadow_eval.sh`, `tools/shadow_driver.py`, `tools/eval_shadow.py` | DEV: shadow-mode replay of a bag (private ROS master), its missions, its evaluation |
| `tools/nav_sim.py`, `tools/sim_run.sh`, `tools/sim_scenarios.py`, `tools/sim_twist_mux_robot.yaml` | DEV: closed-loop kinematic simulation (doors: opaque / glass, opening after a trigger, operator confirmation; the near zone, and with `fine_world` from the version's fine map, the truth staying the cells) and its scenario sets `base` / `lab` / `doors` / `shape` (`--set`, `--ros-port`); `sim_run.sh interactive` (+ `NAV_GUI_PORT`) for the navigation GUI ([nav_gui.md](nav_gui.md)) |

Tests: `python -m unittest discover -s nav_bringup/test` (Python 3.8 and 3.12; most of the time goes to the property
tests).

## Open issues

- **Not run on the robot.** CPU figures are development-PC measurements; the robot's i7-9700TE is expected ~1.5-2x
  slower. The live layer is the largest new consumer; knobs: `process_every` (scans), `update_every`, `layer/window_m`
  (20 m: update ~60 ms instead of ~70-90 ms), `col_step`.
- **Start / end hall.** The hall exit (edge 139: p10 width 0.93 m, minimum 0.6 m, door with threshold) is blocked for
  autonomy: the live layer and the static map both mark cells inside the robot's swept footprint (door frame,
  threshold, the operator standing next to the robot); the route manager stops or fails there in shadow mode. First
  tests start outdoors; doors need a per-place decision (the products' open issue "thresholds near the limit").
- **People next to the robot** (< ~0.5 m, for example the operator holding the joystick at its side) are obstacles
  inside or at the edge of the footprint: the robot will not move (correct, but the operator must walk >= 1 m away).
- **Low foliage.** Map "structure" cells (0.5-1.2 m) under tree crowns are free in ~11 % of the live views (the
  multi-session map is denser than one pass); they stay lethal in the global costmap (detours) but not in the local
  one.
- **Negative obstacles**: the ray-march drop rule was tested on synthetic ledges and runs on the bags without false
  marks outdoors, but no real ledge was in the data; it is suspended indoors (mirror floors) and beyond 6 m.
- **No motion prediction for people**: in the simulation a non-yielding pedestrian crossing at 1.2 m/s walked into the
  robot's side (S6). The cap near unexpected obstacles (0.3 m/s within 3 m) lowers the speed around people seen in
  time (contact at 0.30 instead of 0.50 m/s), not around people stepping out of cover; it also slows the robot next to
  the operator and possibly next to vegetation the static map lacks (to measure on the robot).
- **Narrow passages / doors** (validated only in the kinematic simulation): passages narrower than the robot + 2 x 8 cm
  (edge 176's 0.37 m pinch, the 0.72 m «Entrada Valverde») stay impassable for autonomy (BLOCKED, then the operator).
  An automatic **glass** door that takes longer than `door_glass_wait_s` to open is crossed into (closed glass is
  invisible to the LiDAR; sim D5): set the wait per site or mark it manual (operator confirmation). A fresh dead-man
  press while waiting confirms a door (also a Bluetooth gap that the gate counts as a new press). `TebNarrow` on the
  real skid-steer and the side-gap speeds need the robot.
- **Driven ground the costmap blocks.** Where `map_check.py` reports conflicts (cells under the robot's own path that the
  costmap marks lethal for their geometry), the simulated robot may stop in runs without any person, barrier or event too:
  TEB pivots back and forth in place or its oscillation detector (error 105) fires, and the mission waits BLOCKED for the
  operator. Part of them are zero-height "step" cells beside driven tracks (reason 258, not driven), which the simulator
  makes solid: a map-product question.
- **Shadow-mode limits**: the operator drove at ~0.94 m/s on his own line, so the shadow commands (stops in 30 % of
  the on-route samples, TEB infeasible from a state it did not create) say little about closed-loop control; the
  replay stalls (IMU / odometry gaps) made the localization guard restart FAST-LIO 13+ times per bag (LOST 5-22 %).
- **TEB on the real skid-steer** (pivot turns, wheel slip, the 0.6 rad/s limit) is only simulated kinematically; the
  simulator's live layer is idealized (static map obstacles + discs, 2D visibility).
- **Global planner unused**: routes come from the route manager; mbf's `get_path` / `move_base` are available but configured
  only with defaults.
- **Robot numpy**: Ubuntu 20.04 ships numpy 1.17; the code avoids newer APIs, but the unit tests have not been run on
  the robot yet (`deploy/install_robot.sh --tests`).
