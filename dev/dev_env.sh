# husky_navigation development paths (PC only, never used on the robot). The dev tools take every path of the
# development PC from these NAV_* variables, so no machine path lives in the repository.
#   source dev/dev_env.sh        (the tools source it themselves when NAV_DEV_ROOT is not set)
# Each value comes from the environment, else from dev/local.env (not in git: copy dev/local.env.example; KEY=value
# lines), else from the default below, derived from NAV_DEV_ROOT (the development data folder, see dev/README.md).
# NAV_DEV_ENV=1 marks the variables as loaded. NAV_WS is not used here: it is the robot overlay of deploy/*_robot.sh.
_nav_dev_env=$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/local.env
if [ -f "$_nav_dev_env" ]; then
    while IFS='=' read -r _k _v; do
        _k=${_k//[[:space:]]/}; _v=${_v%%#*}; _v=${_v%"${_v##*[![:space:]]}"}
        case "$_k" in ''|\#*) continue ;; esac
        if [ -z "${!_k:-}" ]; then export "$_k=$_v"; fi
    done < "$_nav_dev_env"
fi
unset _nav_dev_env _k _v
if [ -z "${NAV_DEV_ROOT:-}" ]; then
    echo "dev_env.sh: NAV_DEV_ROOT is not set (copy dev/local.env.example to dev/local.env and fill it in)" >&2
    return 1 2>/dev/null || exit 1
fi
export NAV_DEV_ROOT
export NAV_MAP_ROOT=${NAV_MAP_ROOT:-$NAV_DEV_ROOT/maps/umh}                  # map versions (LATEST, vNNNN/, cache/)
export NAV_DEV_OUT=${NAV_DEV_OUT:-$NAV_DEV_ROOT/dev_results}                 # outputs of the dev tools
export NAV_RESULTS=${NAV_RESULTS:-$NAV_DEV_ROOT/results}                     # offline trajectories and extracts
export NAV_ROBOSTACK_ENV=${NAV_ROBOSTACK_ENV:-$NAV_DEV_ROOT/fastlio/env.sh}  # activates RoboStack Noetic
export NAV_DEV_WS=${NAV_DEV_WS:-$NAV_DEV_ROOT/nav_ws}                         # dev catkin workspace (own FAST-LIO)
export NAV_PY38_ENV=${NAV_PY38_ENV:-$NAV_DEV_ROOT/env.sh}                     # activates the Python 3.8 venv
export NAV_PY38=${NAV_PY38:-$NAV_DEV_ROOT/venv/bin/python}                   # its interpreter
export NAV_HEAVY_IO_LOCK=${NAV_HEAVY_IO_LOCK:-$NAV_DEV_ROOT/.heavy_io.lock}  # flock for reads of more than 2 GB
export NAV_DEPLOY_CACHE=${NAV_DEPLOY_CACHE:-$NAV_DEV_ROOT/deploy_cache}      # wheels for push_to_robot.sh
export NAV_FASTLIO_SRC=${NAV_FASTLIO_SRC:-$NAV_DEV_ROOT/fastlio/sources/FAST_LIO}   # pinned FAST-LIO source
export NAV_ROBOT_SLAM_EVAL=${NAV_ROBOT_SLAM_EVAL:-$NAV_DEV_ROOT/robot_slam_eval}    # copy of the robot's FAST-LIO setup
export NAV_BAGS_ROOT=${NAV_BAGS_ROOT:-}            # Husky SLAM bag folders (pre-deploy shadow replay)
export NAV_HUSKY_MANAGER=${NAV_HUSKY_MANAGER:-}    # husky_manager checkout (wheel_odom_fix/tools/ekf_compare.sh)
export NAV_DEV_ENV=1
