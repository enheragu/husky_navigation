# Robot deployment (`deploy/`)

How the stack gets onto the Husky (cpr-gnr107: Ubuntu 20.04, ROS Noetic, Python 3.8, i7-9700TE 8 threads, 31 GB) and
how it is started there. The code is a git clone like the robot's other repositories; it is built in a catkin overlay
of its own and run by the robot's services ([husky_manager_integration.md](husky_manager_integration.md)). The outing
plan is [robot_runbook.md](robot_runbook.md). Status: installed and started in an Ubuntu 20.04 container with the
robot's layout; not yet on the robot ([Verification status](#verification-status)).

## Files

| path | |
|---|---|
| `deploy/push_to_robot.sh` | PC: rsync of what is not in git to the robot: the pinned FAST-LIO source, the Python wheels and a map version; it warns if the robot's clone is at another commit (resumable; `--map vNNNN\|LATEST\|none`, default LATEST: the version, its descriptor / place-database cache, built on the PC first if missing; the robot's `LATEST` moves only to a newer version; `--dry-run`; `--local DIR` for tests). With a map, or `--annotations` alone, it merges the map annotations (GUI marked points, `<map_root>/annotations/pois.json`) of robot and PC by id (newest edit wins, last merge on the robot, never overwrites newer robot-side points) and copies the GUI's reference routes (`<map_root>/annotations/reference_routes/*.geojson`) both ways, new or newer files only |
| `deploy/install_robot.sh` | robot: idempotent installer of the overlay (`--dry-run`, `--tests`, `--fastlio-src DIR`); never sudo, prints the apt line |
| `deploy/check_robot.sh` | robot: read-only pre-flight check (`--mode`, `--duration`), OK / WARN / FAIL lines, exit code = FAILs |
| `deploy/record_slam_bag.sh` | robot, by hand: the SLAM bag of an outing (`start \| stop \| status`), raw sensor data and the topics of this stack in `/media/administrator/data/rosbags/slam_<date>_<time>` ([husky_manager_integration.md](husky_manager_integration.md#recorder-deployrecord_slam_bagsh)) |
| `deploy/predeploy_check.sh` | PC, before every push: unit tests of the robot packages (Python 3.8 venv + RoboStack 3.12, including the mission's randomized property tests), more property-test seeds, `map_check.py` of the version to push, a short simulation campaign and a shadow replay of 150 s of the night bag; under a resource policy (nice 19, 4 CPUs, 8 GB RAM cap: `nav_bringup/tools/resguard.py`); PASS / FAIL / INCONC (starved of CPU) / ABORT (RAM cap) per step, exit code = FAIL + ABORT steps (`--quick`: tests + fuzz + map) |
| `deploy/requirements-robot.txt` | pinned Python packages (kiss-icp 1.3.0, gtsam 4.2, scipy 1.8.1) |
| `deploy/requirements-gui.txt` | the navigation GUI's Flask stack, the robot's cameras-GUI versions (Flask 2.2.3, Flask-SocketIO 5.4.1, python-socketio 5.18.1 ...): fallback only (`pydeps_gui`) |
| `deploy/fastlio/SHA256SUMS`, `fast_lio.patch`, `livox_ros_driver/` | FAST-LIO hku-mars 7cc4175 (+ ikd-Tree e2e3f4e) manifest, build fixes, messages-only Livox stub package |
| `deploy/husky_nav_robot/` | catkin package: `launch/robot.launch` (modes) and the env hook that puts `pydeps/` on PYTHONPATH |
| `nav_blackbox/` (package) | the black box started by robot.launch in `localize` / `nav`: light rosbag always on + RAM ring of the Ouster packets + incident folders ([nav_blackbox.md](nav_blackbox.md)) |

`robot.launch` lives in its own small package rather than in `nav_bringup`: it composes all the packages
(`mode:=record` / `localize` must run without the navigation apt packages), it holds the robot-only defaults (data disk
paths, dry run, reduced live-layer profile, `transform_tolerance`), and the PYTHONPATH hook belongs to the deployment,
not to an algorithm package. `nav_bringup/launch/nav.launch` stays the generic one used by the simulation and the
shadow runs.

## Layout on the robot

```
~/eeha/husky_navigation/                   git clone of this repository: the only copy of the code
~/husky_noetic_ws/src/wheel_odom_fix       link to the clone's package: husky_manager's localization needs it
~/nav_ws/                                  NAV_WS: the overlay
  src/<package>                            links to the clone's packages (made by install_robot.sh)
  src/FAST_LIO/                            vendor copy + fast_lio.patch (made by install_robot.sh)
  vendor/FAST_LIO_7cc4175/                 pristine source pushed from the PC, checked against SHA256SUMS
  wheels/  pydeps/                         pinned wheels -> pip --target (offline, system python untouched)
  wheels_gui/  pydeps_gui/                 the GUI's Flask stack (used only if the system one is missing; never on
                                           PYTHONPATH: nav_gui_node puts it first on its own sys.path, $HUSKY_NAV_PYDEPS_GUI)
  build/  devel/  logs/                    catkin_make Release; logs of the installer and of the GUI
~/maps/umh/                                map versions (+ cache/: Scan Context descriptors, place databases)
~/nav_routes/                              routes saved in the GUI
/media/administrator/data/map_sessions/    one map session per run (map_session_logger)
/media/administrator/data/blackbox/        black box: light/ (continuous light bags, <= 15 GB), incidents/ (<= 30 GB),
                                           ouster_metadata.json
/media/administrator/data/rosbags/         SLAM bags, one slam_<date>_<time>/ per recording (deploy/record_slam_bag.sh)
```

- **The data disk only holds what is recorded.** Without it the SLAM and the autonomy work the same; there is no map
  session («Map session: off» in the web manager) and the black box keeps only its RAM rings. On the system disk the
  overlay takes ~0.3 GB and a map version ~0.6 GB with its cache.
- **wheel_odom_fix only in the base workspace.** It is part of the robot's odometry, which must not depend on this
  overlay. `install_robot.sh` and `check_robot.sh` fail if it is missing there or also in the overlay.
- **Chain**: `/opt/ros/noetic` <- `~/husky_noetic_ws/devel` (ouster_ros, husky_*, husky_manager, multispectral_acquire,
  wheel_odom_fix) <- `~/nav_ws/devel`. The installer checks that no other overlay package shadows one of the base
  workspace, and that `ouster_ros` still resolves to the driver: `husky_nav_replay` and `dev/` are in the clone but never
  linked.
- **In a terminal**: `husky_nav_setup` (test_utils) adds the overlay to the usual environment.
- Remove: `rm -rf ~/nav_ws` (the clone, maps and sessions stay).

## Python packages and Ubuntu 20.04's numpy 1.17.4

The stack runs on the system python3.8 with apt's `python3-numpy` 1.17.4, `python3-yaml` 5.3.1 and `python3-pil`
7.0.0. Only three packages come from pip, installed with `--no-deps` into `NAV_WS/pydeps` (catkin env hook of
`husky_nav_robot` -> PYTHONPATH; nothing in the system python or `~/.local`):

| package | why | numpy compatibility |
|---|---|---|
| kiss-icp 1.3.0 | its C++ ICP (`kiss_icp.pybind`) for lidar_localization and the builder | pybind11 module, no numpy C-API build dependency |
| gtsam 4.2 | the builder's pose graph | pybind11; declares numpy >= 1.11 |
| scipy 1.8.1 | cKDTree, ndimage | built against numpy 1.17.3 (oldest-supported-numpy for cp38), requires >= 1.17.3, < 1.25: the newest scipy that accepts 1.17.4 (1.9 needs 1.18.5) |

All three are `cp38 manylinux2014` wheels, which Ubuntu 20.04's pip 20.0 would also accept; the installer runs pip
24.0 from its own wheel (`python3 pip-24.0-py3-none-any.whl/pip install ...`), so `python3-pip` is not needed and
nothing is downloaded on the robot (push_to_robot.sh downloads the wheels on the PC into `$NAV_DEPLOY_CACHE`,
[../dev/README.md](../dev/README.md#local-paths)). kiss-icp's declared dependencies (pydantic, typer, rich ...) are
for its CLI pipeline and gtsam's pyparsing only for `gtsam.utils.plot`: neither is imported by this stack.

**Checked on the PC** with Python 3.8.10 and exactly these versions installed with pip --target (numpy 1.17.4,
PyYAML 5.3.1, Pillow 7.0.0, matplotlib 3.1.2 + the three wheels): the unit tests of wheel_odom_fix,
map_session_logger, umh_map_builder, nav_bringup and lidar_localization (including its ray-cast relocalization tests)
pass. The robot's own Python is checked by `install_robot.sh` (imports) and `install_robot.sh --tests`.

## FAST-LIO

The robot's validated FAST-LIO is the slam_eval build (`/media/administrator/data/slam_eval/catkin_ws`: hku-mars
7cc4175, messages-only `livox_ros_driver`, built Debug-type with `-O3`). The overlay rebuilds the same source instead
of depending on that ad-hoc folder:
- `deploy/fastlio/SHA256SUMS`: the 49 files of 7cc4175 + ikd-Tree e2e3f4e (without `.git`, `doc/`); push and install
  both verify the source against it (the robot's slam_eval copy also matches it, so `--fastlio-src` can take it).
- `deploy/fastlio/fast_lio.patch`: `CMAKE_BUILD_TYPE` Release (upstream hard-codes Debug), `add_dependencies` for the
  generated `Pose6D.h` (a parallel-build race upstream) and the missing `eigen_conversions` build dependency. The
  changes of a development build ([../dev/README.md](../dev/README.md)) are left out: C++17 (needed by RoboStack's PCL
  1.15, not by Ubuntu 20.04's PCL 1.10) and a lower thread count. `MP_PROC_NUM` stays upstream's 3 on the 8-thread
  robot.
- `deploy/fastlio/livox_ros_driver/`: CustomMsg / CustomPoint from Livox-SDK livox_ros_driver 3d240d5, no SDK.
- Config: `lidar_localization/config/fastlio_os1_128.yaml` = the robot's `husky_os1_128.yaml` (PCD saving off).
  FAST-LIO writes its `Log/` files under its source path (`NAV_WS/src/FAST_LIO/Log`); only one instance may run.

## robot.launch (`roslaunch husky_nav_robot robot.launch mode:=...`)

| mode | starts | needs |
|---|---|---|
| `record` (default) | FAST-LIO (respawn), map_session_logger | sensors |
| `localize` (`slam.service`) | + lidar_localization (`transform_tolerance` 0.3 s) + the black box (`nav_blackbox`, `blackbox:=false` to leave it out) | + map + place database, `ekf_se_odom`'s odom -> base_link; ~1.7 GB RAM and ~15 GB free on the data disk for the black box |
| `autonomy` (`autonomy.service`) | only nav_bringup: live layer (robot profile 3.3 Hz / 1.7 Hz / 20 m), move_base_flex + TEB, route manager, cmd_gate | a running `localize`, navigation apt packages, twist_mux |
| `nav` | `localize` + `autonomy` in one launch, by hand | both |

By hand and as a service at once there would be two FAST-LIO: stop the services first (web manager). The navigation GUI
is separate (`nav_gui.service`, port 5053), [nav_gui.md](nav_gui.md). Map versions need `products/web`
(`umh_map_build.py products` builds it; older versions: `products --web-only`).

Arguments: `map_root`, `map_version` (LATEST), `sessions_root`, `logger`, `session_scan_source` (`ouster_raw`:
/ouster/points deskewed with FAST-LIO, all points with reflectivity in the os_sensor frame like the sessions of the
current map; `fastlio_body`: FAST-LIO's own scan, every 4th point, no reflectivity, less CPU; FAST-LIO then publishes
`/fastlio/cloud_registered_body`), `transform_tolerance`,
`max_speed` (0.7: with R2), `slow_speed` (0.3: with L2), `near_speed` (0.3) / `near_slow_m` (3.0), `armed` (false), `armed_topic` (`/cmd_vel`; the autonomy
unit: `/nav/cmd_vel`, its own twist_mux input), `deadman_axis` (**2 = the DS4's L2 trigger**, held = autonomy, slow),
`deadman_fast_axis` (**5 = R2**, held = autonomy, fast; -1: L2 drives up to `max_speed`), `deadman_axis_threshold` (-0.5), `deadman_button` (-1), `no_deadman`, `allow_arm` (false: arm / disarm at run time from
the GUI), `stop_button` / `resume_button` (-1; proposal 14 = d-pad down / 13 = d-pad up held 1 s, after verifying the
layout), `shadow` (false: the gate publishes `/nav/cmd_vel_shadow` and the joystick is ignored, to compare with the
operator's driving), `live_*`, `fine_min_width` (0: narrow places under 0.95 m always to the joystick; 0.80 lets the
robot measure and cross those indoors, once tried on the robot), `near_costmap` (false), `blackbox` (true), `blackbox_root` (`/media/administrator/data/blackbox`),
`incident_button` (-1; a `/joy_teleop/joy` button held 1 s saves a black-box incident).
- **Dry run by default**: `cmd_gate` publishes `/nav/cmd_vel_dryrun`, which nothing subscribes to.
  `armed:=true` (or arming at run time) needs an autonomy dead-man (`deadman_axis` >= 0, the default L2, or
  `deadman_button:=N`) or `no_deadman:=true`. A wrong `mode` aborts robot.launch; `armed:=true` without a dead-man,
  or with `shadow:=true`, aborts in `nav_bringup/launch/nav.launch` (included in `autonomy` and `nav`; the same checks, with
  `armed` false and no dead-man axis by default, apply to nav.launch on its own).
- **No conflict with husky_manager**: robot.launch starts none of its nodes (no Ouster driver, no wheel odometry, no
  `ekf_se_*`, no navsat_transform, no twist_mux, no recorder); its own node names are `/laserMapping`,
  `/map_session_logger`, `/lidar_localization`, `/blackbox`,
  `/blackbox_light_rec`, `/nav/*`, `/move_base_flex`. FAST-LIO's TF (`camera_init -> body`) is a separate tree;
  `map -> odom` comes only from lidar_localization (currently nobody else publishes it: `ekf_se_map`'s TF goes to
  `/tf_redundant`). check_robot.sh fails if a move_base runs or anything else publishes `/cmd_vel`.

## Pre-flight (`deploy/check_robot.sh --mode record|localize|nav`)

Read-only (it only subscribes for `--duration` s, default 8): overlay, python 3.8 / numpy / scipy / kiss-icp / gtsam /
Pillow, packages in the overlay and `ouster_ros` not shadowed, navigation apt packages; map version + products + place
database; data disk mounted and free (< 60 GB warns: a SLAM bag takes ~55 GB/h; < 5 GB fails), sessions folder
writable, system disk, ROS logs; services roscore / husky_base / sensors / localization; topic rates `/ouster/points`
10 Hz, `/ouster/imu` 100 Hz, `/imu/data` 20 Hz, `/joint_states`, `/gnss/fix` (+ fix status) and the median age of
their header stamps against the system clock (a sensor on another time base fails), the Ouster PTP guard status, who
publishes `odom -> base_link` and `map -> odom`, `/cmd_vel` publishers, `move_base`, a second FAST-LIO, the twist_mux
inputs (a warning if `nav/cmd_vel`, the autonomy unit's input, is missing; a failure if a human input does not
outrank it), the joystick; date / NTP / chrony; CPU idle over 3 s (< 45 % warns, < 25 % fails), the 8 busiest
processes, available memory. While robot.launch runs it also checks `/odometry/fastlio`,
`/odometry/wheel_fixed` and `/localization/status`, and the black box (`/blackbox/status`: Ouster packets in RAM,
metadata, incidents, the light recorder running; the black box folder writable, its size, >= 20 GB free in `localize`
/ `nav`). The time base of the whole capture system (PHC offsets, ptp4l, RTC) is test_utils' `post_boot_check.sh`.

## Before pushing (PC: `deploy/predeploy_check.sh`)

One command for everything that can be checked without the robot; results in `--out DIR` (default
`$NAV_DEV_OUT/predeploy/<timestamp>`: one log per step, `summary.json`, `resources.tsv`). It needs the
development environment and the `NAV_*` paths of [../dev/README.md](../dev/README.md#local-paths).

| step | what | fails when |
|---|---|---|
| `unit38` | `python -m unittest discover -s <pkg>/test` of the 7 robot packages in the Python 3.8 venv (the robot's Python), including nav_bringup's property tests | any test fails |
| `unit312` | the same in RoboStack Noetic 3.12, without umh_map_builder (its builder tests need gtsam) | any test fails |
| `fuzz` | `nav_bringup/test/mission_fuzz.py --seeds 0:400 --known ...` (60 with `--quick`; `FUZZ_JOBS` workers, at most `MAX_CPUS`): the real mission + gate against random events | an invariant violated that is not an open known issue of `nav_bringup/test/mission_fuzz_regressions.json` (seeds + repro command in `fuzz.log`) |
| `map` | `nav_bringup/tools/map_check.py` on the version to push (`--version`, default `LATEST` of `--map-root`, itself default `$NAV_MAP_ROOT`) | an ERROR (missing product, POI not reachable, unplannable reference route) |
| `sim` | `nav_bringup/tools/sim_campaign.py campaign --n 4 --seed0 100 --max-budget-s 450 --rate $SIM_RATE` (default 0.5) on ROS port 11501 (`--port`): the first 4 seeds from 100 with a time budget <= 450 simulated s, routes generated on the version checked | a FAIL finding (timeout, stuck, oscillation, collision, output while it must be zero ...) in a run that was not starved |
| `shadow` | `tools/shadow_eval.sh` (a copy on the same port) on 150 s of the 2026-11-30 night bag (`$NAV_BAGS_ROOT/slam_2026-11-30_18h44m`, under `$NAV_HEAVY_IO_LOCK`) from 460 s at `$SHADOW_RATE` x (default 0.25), localizing on the version checked with its place database from `<map_root>/cache/lidar_localization/` (as on the robot), + `eval_shadow.py` | localization OK < 50 %, no route plan, the route followed < 50 % of the time without a mission event saying why, would-block (core) > 10 % of the moving updates, a Python traceback in a node log (shutdown interrupts ignored) |

Results per step: PASS, FAIL, SKIP (`--skip a,b`), **INCONC** (the closed-loop step was starved of CPU: not verified,
not a failure; re-run later or at a lower rate) and **ABORT** (stopped by the RAM cap). The exit code is the number of
FAIL + ABORT steps. Measured on v0005 with 4 CPUs on a busy machine (load average 26): `--quick` (tests + fuzz 60 +
map) 20-25 min, lidar_localization's tests alone ~6 min; the full check 83 min, all PASS (tests 21 min, fuzz 19,
sim 31, shadow 11; 1.3 cores mean, 4.0 peak, 3.4 GB RSS peak).

**Resource policy** (`nav_bringup/tools/resguard.py`, also used by the nightly soak `nav_bringup/tools/sim_nightly.sh`):
the check is meant to run on a machine busy with other work and to take only what is left over. It runs at nice 19
and ionice best-effort 7, pinned to `MAX_CPUS` logical CPUs (default 4, taken as two whole physical cores;
`NAV_CPUS=a,b,...` picks others), with at most `MAX_CPUS` parallel jobs; each step's process tree is sampled every 10 s
(`resources.tsv`: cores, RSS, load average; mean / peak cores and peak RSS per step in the summary table and
`summary.json`) and stopped with a message if its RSS exceeds `MAX_RAM_GB` (default 8). The caps are self-enforced
(cgroup quotas would need root or cgroup delegation). At nice 19 the steps take what is left: the closed-loop steps run
on simulated time slower than real time and measure their own starvation instead of trusting the load average:
- `sim`: the stack's own missed-rate warnings (move_base_flex "Calculation needs too much time", costmap "Map update
  loop missed its desired rate": >= 10 in a 20 s window of simulated time), share of move_base_flex's 10 Hz cycles
  late by > 50 % (> 5 %, or > 12 % in a 20 s window), simulated time lost by the simulator's late physics steps
  (> 1 %), largest `/clock` jump (> 0.5 s);
- `shadow`: IMU / odometry gaps reported by the localization's guard after the first 15 s of the replay (the bag has
  none: a gap means the replay dropped data), latency (bag clock) of the light wheel-odometry node (p95 > 0.1 s), live
  grid rate (< 1.2 Hz), localization pose latency after the first 20 s (p95 > 0.5 s, the TF tolerance of the replay).

A starved run is INCONC whatever its findings. Measured costs and the choice of the default rates:
[nav_bringup.md, testing at scale](nav_bringup.md#testing-at-scale).

## Verification status

Installed on the robot on 2026-12-11 (`push_to_robot.sh` with map v0007, `install_robot.sh --tests`: 0 errors) and
used for localization and recording on 2026-12-16; the autonomy has not driven the robot yet. Before that, checked in
a container with the robot's system (Ubuntu 20.04, GCC 9, PCL 1.10, Python 3.8, numpy 1.17.4, the apt packages of
`install_robot.sh`, no network) and its layout: the clone, a base workspace with husky_manager, `wheel_odom_fix` and
the message stub of the Ouster driver, and map v0006.
- `push_to_robot.sh --local` (without the map) and `install_robot.sh`: the dry run asks for `wheel_odom_fix` in the base
  workspace and prints the line that fixes it; the install builds everything, FAST-LIO included, a second run changes
  nothing but the incremental build, and the unit tests of the 7 packages pass (`--tests`).
- The start lines of the services `roscore`, `localization`, `slam`, `autonomy` and `nav_gui`, as written in test_utils,
  without sensors: every node comes up, the autonomy disarmed (`/nav/cmd_vel_dryrun`); stopping it leaves the SLAM
  running, and all of them close cleanly. With and without the data disk.

Checked on the PC:
- `roslaunch --nodes` / `--dump-params` of every mode, shadow and armed; `mode:=foo`, `armed:=true` without dead-man and
  `armed` + `shadow` abort with their message.
- `check_robot.sh` against a private master with fake sensor topics: rates, stamp ages, PTP status, TF publishers;
  a bad case (IMU stamps 2 s old, a second `map -> odom`, a `/cmd_vel` publisher, no twist_mux) gives the FAILs.

**Only the robot can verify**: systemd itself starting and stopping the units, the real husky_noetic_ws and Ouster
driver, real topic rates and stamps, the TF tree with the live EKFs, CPU with the multispectral capture running, the
joystick / twist_mux / dead-man chain and everything that moves the robot ([robot_runbook.md](robot_runbook.md)).
