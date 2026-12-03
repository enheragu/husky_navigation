# dev/: development environment and development-only packages

The stack is developed offline against recorded bags, on a machine without system-wide ROS. This file describes
what such a machine needs. Nothing here is deployed: a robot install must skip this folder and `husky_nav_replay`
(`deploy/push_to_robot.sh` never copies them, `deploy/install_robot.sh` refuses them).

## Development-only packages

| folder | package | why |
|---|---|---|
| `ouster_ros_stub/` | `ouster_ros` (messages only) | `ouster_ros/PacketMsg` (`uint8[] buf`, md5 `4f7b5949e76f86d01e96b0e33ba9b5e3`, identical to ouster_ros 0.5.2) for the recorded `/ouster/lidar_packets` and `/ouster/imu_packets`; the development machine has no ouster_ros. On the robot it would shadow the real driver. |
| `../husky_nav_replay/` | `husky_nav_replay` | the offline harness (below) |

## ROS environment

- **ROS Noetic from RoboStack** (a conda / micromamba environment, Python 3.12), nothing installed system-wide.
- **FAST-LIO built from source** in a development catkin workspace: hku-mars 7cc4175, the commit the robot uses
  (`deploy/fastlio/`). The environment's PCL 1.15 needs C++17, and CMake 4 needs `-DCMAKE_POLICY_VERSION_MINIMUM=3.5`;
  the robot build needs neither ([deployment.md](../docs/deployment.md#fast-lio)).
- **Extra packages in that environment**: from pip (`--no-deps`) ouster-sdk 0.15.1, rosbags, zstandard, ruamel.yaml,
  kiss-icp 1.3.0 and scipy; from the robostack channel `ros-noetic-robot-localization` and, for nav_bringup,
  `costmap-2d`, `map-server`, `mbf-msgs`, `mbf-abstract-core`, `mbf-costmap-core`, `mbf-utility`, `nav-core`,
  `costmap-converter`, `global-planner` and `twist-mux` (with their dependencies); the GUI's Flask stack at the robot's
  versions (`deploy/requirements-gui.txt`).
- **Built from source in the development workspace**, because RoboStack lacks or breaks them: move_base_flex 0.4.0
  (`mbf_abstract_nav`, `mbf_costmap_nav`: not in RoboStack) and teb_local_planner 0.9.1 (the RoboStack binary does
  not load: undefined `boost::math::sign` symbol; the source build needs C++17, two missing Boost includes and the
  removal of an obsolete Boost.Optional workaround). On the robot both come from apt.
- **Workspace** (`NAV_DEV_WS`, below): `src/` links this repo's packages (including `husky_nav_replay` and
  `dev/ouster_ros_stub`) next to the FAST-LIO, move_base_flex and teb_local_planner sources. Build:
  `catkin_make -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=OFF -DCMAKE_POLICY_VERSION_MINIMUM=3.5`
  (TEB's g2o also needs the environment's suitesparse include and library paths).

## Python 3.8

The robot runs Python 3.8 with Ubuntu 20.04's numpy 1.17.4, and the code must run there too (rule in
[ARCHITECTURE.md](../docs/ARCHITECTURE.md#conventions)). Keep a plain Python 3.8 virtual environment (no ROS) to check
it: numpy, PyYAML, scipy, kiss-icp 1.3, gtsam 4.2, ouster-sdk 0.11.1 and rosbags are enough for the unit tests of
every package. ouster-sdk 0.11.1 there and 0.15.1 in RoboStack: the versions up to 0.14 pin numpy < 2
([husky_nav_replay.md](../docs/husky_nav_replay.md)). gtsam is only needed by the map builder, so its builder tests
run only in this environment. The check against the exact Ubuntu 20.04 package versions is in
[deployment.md](../docs/deployment.md#python-packages-and-ubuntu-2004s-numpy-1174).

## Local paths

The development tools take every path of the development machine from `NAV_*` environment variables, so no machine
path is in the repository. `dev/dev_env.sh` sets them:
1. `cp dev/local.env.example dev/local.env` (`dev/local.env` is ignored by git) and set three variables there:
   - `NAV_DEV_ROOT`: the development data folder (layout below);
   - `NAV_BAGS_ROOT`: the folder of the Husky SLAM bag folders (`slam_<date>_<time>/`); the predeploy shadow step
     plays `slam_2026-11-30_18h44m` from it;
   - `NAV_HUSKY_MANAGER`: a husky_manager checkout (`wheel_odom_fix/tools/ekf_compare.launch` reads its
     `config/localization1.yaml`).
2. The shell tools (`deploy/predeploy_check.sh`, `deploy/push_to_robot.sh`, the `tools/*.sh` scripts) source
   `dev/dev_env.sh` themselves unless it was already loaded (it exports `NAV_DEV_ENV=1`); for the Python tools,
   `source dev/dev_env.sh` first.

Each variable keeps its value from the environment, else takes the one in `dev/local.env`, else gets its default under
`NAV_DEV_ROOT`. These defaults are the expected layout of the development data folder:

| variable | default under `NAV_DEV_ROOT` | what |
|---|---|---|
| `NAV_MAP_ROOT` | `maps/umh` | the map root (`LATEST`, `vNNNN/`, `cache/`, `annotations/`): the `<map_root>` of the docs on this machine |
| `NAV_DEV_OUT` | `dev_results` | outputs of the development tools (predeploy check, nightly soak, evaluations) |
| `NAV_RESULTS` | `results` | offline trajectories and extracts (lidar_localization's `eval_suite.py`) |
| `NAV_ROBOSTACK_ENV` | `fastlio/env.sh` | script that activates RoboStack Noetic |
| `NAV_DEV_WS` | `nav_ws` | the development catkin workspace, with its own FAST-LIO build |
| `NAV_PY38_ENV` | `env.sh` | script that activates the Python 3.8 environment (it may change directory: the tools return to the repository) |
| `NAV_PY38` | `venv/bin/python` | that environment's interpreter |
| `NAV_HEAVY_IO_LOCK` | `.heavy_io.lock` | `flock` file taken around reads of more than 2 GB (bag replays, scan and session extraction), one at a time |
| `NAV_DEPLOY_CACHE` | `deploy_cache` | the robot and GUI wheels that `push_to_robot.sh` downloads |
| `NAV_FASTLIO_SRC` | `fastlio/sources/FAST_LIO` | the pinned FAST-LIO source that `push_to_robot.sh` sends to the robot |
| `NAV_ROBOT_SLAM_EVAL` | `robot_slam_eval` | a copy of the robot's FAST-LIO setup (its `config/husky_os1_128.yaml`, for husky_nav_replay's `fastlio_acceptance.sh`) |

`NAV_WS` (without `DEV`) is a different variable: the robot overlay of `deploy/install_robot.sh` and
`deploy/check_robot.sh`.

## Running jobs in parallel

- **One ROS master per job, each on its own port**, never the default 11311 (`roscore -p <port>`, `ROS_MASTER_URI`).
  The tools have fixed ports, so two runs on the same port cannot overlap: 11421 for
  `wheel_odom_fix/tools/ekf_compare.sh` and husky_nav_replay's `ros_e2e_check.sh` and `fastlio_acceptance.sh`;
  11441 for `lidar_localization/tools/replay_eval.sh`; 11451 for `nav_bringup/tools/shadow_eval.sh` (also the default
  of `sim_scenarios.py --ros-port` and `sim_run.sh` `ROS_PORT`); 11501 for `sim_campaign.py`, `sim_nightly.sh`,
  `deploy/predeploy_check.sh` and `nav_blackbox/tools/incident_tool.py` (`--port` or `ROS_PORT` to change it).
- **Never two runs of the same FAST-LIO build at once**: FAST-LIO hard-codes its source path and overwrites
  `Log/*.txt` there. Two parallel jobs that both need FAST-LIO need two builds.

## Offline harness and checks

- `husky_nav_replay` rebuilds `/ouster/points` and `/ouster/imu` from the recorded packet bags exactly as the robot's
  driver does, so that FAST-LIO, the localization and the navigation run on the 2026-11-30 outings as on the robot
  ([husky_nav_replay.md](../docs/husky_nav_replay.md)). Its `play_packets.launch` plays the bags with
  `rosbag play --queue 20000`: the default queue drops ~2 % of the Ouster packets.
- `deploy/predeploy_check.sh` runs everything that can be verified without the robot before each push
  ([deployment.md](../docs/deployment.md#before-pushing-pc-deploypredeploy_checksh)). It uses `NAV_PY38_ENV`,
  `NAV_ROBOSTACK_ENV`, `NAV_DEV_WS`, `NAV_BAGS_ROOT` and `NAV_HEAVY_IO_LOCK`; the map root (`--map-root`, default
  `NAV_MAP_ROOT`) and the results folder (`--out`, default `$NAV_DEV_OUT/predeploy/<timestamp>`) can be changed.
- `deploy/push_to_robot.sh` takes `MAP_ROOT_PC` (default `NAV_MAP_ROOT`), `DEPLOY_CACHE` (default
  `NAV_DEPLOY_CACHE`), `FASTLIO_SRC` (default `NAV_FASTLIO_SRC`, verified against `deploy/fastlio/SHA256SUMS`) and
  `PC_PY` (default `NAV_PY38`: a Python 3.8 with pip 24, for the wheel download, the place database and the
  annotations merge).
