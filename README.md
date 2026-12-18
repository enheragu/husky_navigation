# Husky Navigation

Mapping, localization and autonomous navigation for the ARVC Husky A200 (ROS1 Noetic, Ouster OS1-128, UM7 IMU,
TS100 GNSS) on the UMH campus. Every outing adds a session to a lifelong campus map; on the robot, the stack localizes
in that map with the LiDAR and drives routes along the paths it knows, avoiding the obstacles it meets. It runs as a
separate catkin workspace on top of the robot's own services ([husky_manager](https://github.com/enheragu/husky_manager)),
which it never modifies.

<p align="center">
  <img src="media/nav_gui_desktop_dark.png" width="72%" alt="Navigation GUI, desktop, dark theme: a route being followed on the campus map" title="Desktop: route in progress on the campus traversability map"/>
  <img src="media/nav_gui_phone_dark.png" width="20%" alt="Navigation GUI on a phone" title="Phone: same page, same controls"/>
  <br/><sub>Navigation GUI (port 5053) on the campus map, with the demo back end: a route in progress, the paths the robot
  knows (green) and the route ahead (blue).</sub>
</p>

**Status:** developed and tested offline against recorded bags and in closed-loop simulation with the real stack;
installed on the robot since 2026-12-11 and used there for localization and map recording (outings of 2026-12-16);
the autonomy has not yet driven the robot. Autonomy starts in dry run (commands go nowhere) and moves the robot only
when armed and with the operator's dead-man trigger held.

| Package | Description | On the robot |
|---------|-------------|:---:|
| [lidar_localization](lidar_localization/) | FAST-LIO bringup, relocalization in the prior map (the only `map -> odom`), divergence guard ([docs](docs/lidar_localization.md)) | yes |
| [wheel_odom_fix](wheel_odom_fix/) | Wheel odometry from the wheels and the UM7 gyro, robust to the encoder faults ([docs](docs/wheel_odom_fix.md)) | yes |
| [map_session_logger](map_session_logger/) | One compact map session per run (keyframes, poses, GNSS); offline converters from bags and multispectral captures ([docs](docs/map_session_logger.md)) | yes |
| [umh_map_builder](umh_map_builder/) | Multi-session map builder, map products (elevation, traversability, costmap, path graph, web tiles) and the route planner ([docs](docs/umh_map_builder.md), [products](docs/traversability_and_paths.md)) | planner only |
| [nav_bringup](nav_bringup/) | Live traversability layer, move_base_flex + TEB, route manager, velocity gate ([docs](docs/nav_bringup.md)) | yes |
| [nav_gui](nav_gui/) | Navigation web GUI: map, destinations, routes, STOP, relocalization, modes ([docs](docs/nav_gui.md)) | yes |
| [nav_blackbox](nav_blackbox/) | Black box: light rosbag always on, Ouster packets in RAM, one folder per incident ([docs](docs/nav_blackbox.md)) | yes |
| [husky_nav_robot](deploy/husky_nav_robot/) | `robot.launch` with the modes record / localize / nav ([docs](docs/deployment.md)) | yes |
| [husky_nav_replay](husky_nav_replay/) | Offline harness: rebuilds the Ouster topics from recorded packets ([docs](docs/husky_nav_replay.md)) | no (PC only) |

---

## Architecture: nodes on the robot

What runs on the robot with `robot.launch mode:=nav`, from the sensors to the wheels:

```mermaid
flowchart TB
    SENS["Ouster · UM7<br/>wheels · GNSS"]
    FL["FAST-LIO<br/>LiDAR-inertial odometry"]
    WOF["wheel_odom_fix<br/>wheel odometry"]
    LIVE["live_traversability<br/>obstacles · curbs · slopes"]
    MSL["map_session_logger<br/>one map session per run"]
    LL["lidar_localization<br/>pose in the campus map<br/>map → odom · status"]
    GUI["nav_gui :5053"]
    RM["route_manager<br/>route on the<br/>map's path graph"]
    MBF["move_base_flex + TEB<br/>local planner"]
    JOY["DS4 joystick"]
    GATE["cmd_gate<br/>dead-man · STOP<br/>speed cap"]
    MUX["twist_mux → base"]

    SENS --> FL & WOF & LIVE
    FL --> MSL
    FL --> LL
    WOF --> LL
    LL -->|"status"| RM
    GUI -->|"routes"| RM
    RM --> MBF
    LIVE --> MBF
    MBF ==> GATE
    GUI -->|"STOP · arm"| GATE
    JOY -->|"L2 or R2 held"| GATE
    GATE ==>|"/nav/cmd_vel, armed"| MUX
    JOY ==>|"teleop has priority"| MUX
    LL ~~~ GUI
    MBF ~~~ JOY

    classDef ext fill:#e8e8e8,stroke:#888,color:#333
    classDef rec fill:#a8d5ff,stroke:#4a90d9,color:#1a3a5c
    classDef loc fill:#b8e6b8,stroke:#5aa55a,color:#1a3a1a
    classDef nav fill:#ffcc99,stroke:#e6a040,color:#5a3510
    classDef ui fill:#fff3b0,stroke:#c8a800,color:#4a3d00
    classDef store fill:#f5deb3,stroke:#c8a050,color:#5a4010,stroke-dasharray:4 3
    class SENS,JOY,MUX ext
    class FL,WOF,MSL rec
    class LL loc
    class RM,LIVE,MBF,GATE nav
    class GUI ui
```

**Colors:** gray = husky_manager (sensors, joystick, `twist_mux` and the base; not started here) · blue = every
`robot.launch` mode (`record`, `localize`, `nav`) · green = from `localize` on · orange = `nav` only · yellow = the
GUI (its own launch file). Thick arrows = the velocity command path. Not drawn: `nav_blackbox` (from `localize` on),
which records the navigation topics and saves one folder per incident.

Every autonomy command leaves through `cmd_gate`, the only place where commands are capped and zeroed;
`move_base_flex` is remapped so it never reaches `twist_mux` directly. In `twist_mux` the joystick keeps priority over
autonomy, and its triggers are the dead-man (L2 slow, R2 fast): released, the gate outputs zero. `lidar_localization` is the only
publisher of `map -> odom`.

## Workflow: from outings to autonomous routes

```mermaid
flowchart LR
    REC["<b>1 · Record</b><br/>a map session per robot run<br/>(also from SLAM bags and<br/>multispectral captures)"]
    BUILD["<b>2 · Build</b> (PC)<br/>umh_map_build.py add<br/>new map version<br/>+ path graph"]
    CHECK["<b>3 · Check</b> (PC)<br/>predeploy_check.sh<br/>tests, simulation,<br/>replay of outings"]
    DEP["<b>4 · Deploy</b><br/>push_to_robot.sh (PC)<br/>install_robot.sh (robot)"]
    NAV["<b>5 · Navigate</b> (robot)<br/>robot.launch mode:=nav<br/>routes from nav_gui"]

    REC --> BUILD --> CHECK --> DEP --> NAV
    NAV -.->|"every run also records a session"| REC

    classDef robot fill:#ffcc99,stroke:#e6a040,color:#5a3510
    classDef pc fill:#a8d5ff,stroke:#4a90d9,color:#1a3a5c
    classDef both fill:#e8e8e8,stroke:#888,color:#333
    class REC,NAV robot
    class BUILD,CHECK pc
    class DEP both
```

**Colors:** orange = on the robot · blue = on the PC · gray = both.

The map is lifelong: each new session is added to the latest version (`add`), which yields a new version re-anchored
to its parent. Marked points and routes are stored as latitude / longitude or path-graph edges and re-projected onto
each version. Routes always come from the path graph; OpenStreetMap is used only for display and to pick
destinations.

---

## Quick start

### Build a map (PC)

```bash
# Add a session to the latest map version and build its products
umh_map_builder/scripts/umh_map_build.py add --map-root <map_root> <session dir> --products
umh_map_builder/scripts/umh_map_build.py info --map-root <map_root>          # versions and their summaries
```

Sessions come from the robot (`map_session_logger`, in every `robot.launch` mode) or from recorded data
(`map_session_logger/scripts/session_from_bag.py`, `session_from_mult.py`). See [docs/umh_map_builder.md](docs/umh_map_builder.md).

### Deploy to the robot

```bash
deploy/predeploy_check.sh [--quick]           # PC: everything that can be checked without the robot
# on the robot (administrator): the code, as a git clone
git clone https://github.com/enheragu/husky_navigation ~/eeha/husky_navigation      # later: git pull
deploy/push_to_robot.sh --map LATEST          # PC: what is not in git: pinned FAST-LIO, wheels and a map version
# on the robot again, in ~/eeha/husky_navigation:
deploy/install_robot.sh                       # idempotent, never uses sudo
deploy/check_robot.sh --mode localize         # read-only pre-flight check (0 FAIL = go)
```

See [docs/deployment.md](docs/deployment.md) and, for an outing, [docs/robot_runbook.md](docs/robot_runbook.md).

### Run on the robot

From the web manager (SLAM and Autonomy) or the navigation GUI, which start the robot's `slam` and `autonomy` services.
By hand, with those services stopped:

```bash
husky_nav_setup                                                          # this workspace in the terminal (test_utils)
roslaunch husky_nav_robot robot.launch mode:=record                      # odometry + one map session per run
roslaunch husky_nav_robot robot.launch mode:=localize                    # + localization in the map + black box
roslaunch husky_nav_robot robot.launch mode:=nav                         # + navigation, dry run
roslaunch husky_nav_robot robot.launch mode:=nav armed:=true      # moves while L2 (slow) or R2 (fast) is held
roslaunch nav_gui nav_gui.launch                                         # GUI on http://<robot>:5053/
```

### Safety

The GUI is not a safety device: missions continue if the browser disconnects. The safety devices are the joystick and
the hardware e-stop. L2 (slow) or R2 (fast) held is the autonomy dead-man (released or a silent controller for 0.5 s: zero at once, the
route is held); L1 + stick takes over (the route pauses); the GUI's STOP latches the gate until «Reanudar». Autonomy
never exceeds 0.79 m/s. Details: [docs/nav_gui.md](docs/nav_gui.md#safety-design-read-first) and
[docs/nav_bringup.md](docs/nav_bringup.md).

## Tests

Unit tests per package (`python -m unittest discover -s <package>/test`, Python 3.8 and 3.12), property tests of the
mission core, map consistency checks, a closed-loop simulation campaign and a shadow replay of recorded outings: all
of them run from `deploy/predeploy_check.sh` (about 85 min, `--quick` about 20-25 min). Development setup:
[dev/README.md](dev/README.md).

## Documentation

| Document | Content |
|----------|---------|
| [ARCHITECTURE.md](docs/ARCHITECTURE.md) | Layers, packages, conventions (topics, frames, TF ownership, velocity path), known sensor issues |
| [deployment.md](docs/deployment.md) · [robot_runbook.md](docs/robot_runbook.md) | Overlay installer, push, pre-flight, `robot.launch` modes · step by step for an outing |
| [lidar_localization.md](docs/lidar_localization.md) · [wheel_odom_fix.md](docs/wheel_odom_fix.md) | Localization and odometry |
| [map_session_logger.md](docs/map_session_logger.md) · [umh_map_builder.md](docs/umh_map_builder.md) · [traversability_and_paths.md](docs/traversability_and_paths.md) | Sessions, map versions, map products and the path graph |
| [nav_bringup.md](docs/nav_bringup.md) · [nav_gui.md](docs/nav_gui.md) · [nav_blackbox.md](docs/nav_blackbox.md) | Navigation stack, GUI, black box |
| [husky_manager_integration.md](docs/husky_manager_integration.md) | How the stack fits in the robot's services (odometry, SLAM, autonomy, GUI), the SLAM recorder, the autonomy's twist_mux input and what is still to change on the robot (joystick) |
| [husky_nav_replay.md](docs/husky_nav_replay.md) | Offline replay of recorded Ouster packets |

Changes between versions: [CHANGELOG.md](CHANGELOG.md).

## Related Repositories

| Repository | Relation |
|------------|----------|
| [husky_manager](https://github.com/enheragu/husky_manager) | Robot services this stack runs on: base, sensors, the odometry (with `wheel_odom_fix` of this repository) and the web manager (port 5050), which starts and shows the SLAM and the autonomy |
| [multispectral_acquire](https://github.com/enheragu/multispectral_acquire) | Multispectral capture; its sessions can be turned into map sessions (`session_from_mult.py`); the navigation GUI shares its look and JS core |
| [test_utils](https://github.com/enheragu/test_utils) | Shell environment, hardware IPs, systemd units (`slam`, `autonomy` and `nav_gui` among them), safe shutdown and the time-base check after a cold boot (`post_boot_check.sh`) |
