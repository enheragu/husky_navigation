#!/usr/bin/env bash
# Installer of the husky_navigation overlay workspace on the Husky (cpr-gnr107: Ubuntu 20.04, ROS Noetic, Python 3.8).
# Idempotent: every item is checked first and only (re)done when it differs; safe to re-run after each git pull or push.
# Runs as the robot user (administrator), never as root, and never calls sudo: the apt packages it needs are printed
# for the user to install. Nothing is written outside NAV_WS (system python, ~/.local, husky_noetic_ws untouched).
#
#   deploy/install_robot.sh              apply
#   deploy/install_robot.sh --dry-run    report what would change, change nothing
#   deploy/install_robot.sh --tests      apply, then run the unit tests of the robot packages (system python3)
#   deploy/install_robot.sh --fastlio-src DIR   take FAST-LIO from DIR instead of NAV_WS/vendor (verified the same way;
#                                        e.g. /media/administrator/data/slam_eval/catkin_ws/src/FAST_LIO)
#
# The code is this git clone (~/eeha/husky_navigation, the only copy on the robot). wheel_odom_fix is the exception to the
# overlay: husky_manager's localization needs it, so it is linked and built in BASE_WS and never here (checked below).
#
# Layout (NAV_WS; deploy/push_to_robot.sh fills vendor/ and wheels/ from the PC):
#   src/<package>           links to the packages of this clone (made here)
#   src/FAST_LIO            copy of vendor/FAST_LIO_7cc4175 + deploy/fastlio/fast_lio.patch (made here)
#   vendor/FAST_LIO_7cc4175 hku-mars/FAST_LIO 7cc4175 + ikd-Tree e2e3f4e, checked against deploy/fastlio/SHA256SUMS
#   wheels/  pydeps/        pinned wheels (deploy/requirements-robot.txt) -> pip --target pydeps (env hook of
#                           husky_nav_robot puts it on PYTHONPATH)
#   wheels_gui/ pydeps_gui/ the GUI's Flask stack (deploy/requirements-gui.txt) -> pip --target pydeps_gui: NOT on
#                           PYTHONPATH, nav_gui_node appends it only if the system Flask / Flask-SocketIO are missing
#   build/  devel/          catkin_make Release, chained on BASE_WS/devel (husky_noetic_ws: ouster_ros, husky_*)
# Items:
#   system   Ubuntu 20.04, ROS Noetic, Python 3.8, numpy, base workspace, data disk, free space
#   apt      packages the stack needs; the missing ones are printed as one sudo apt install line
#   sources  links to the packages; no dev-only package (husky_nav_replay, the ouster_ros messages stub);
#            wheel_odom_fix in the base workspace
#   fastlio  FAST-LIO source verified and patched into src/FAST_LIO (redone only when the source or patch changes)
#   pydeps   kiss-icp, gtsam, scipy from wheels/ into pydeps/ (redone only when requirements-robot.txt changes)
#   gui      Flask stack: the system one (cameras GUI) or pydeps_gui/ from wheels_gui/ (requirements-gui.txt)
#   build    catkin_make of the overlay (incremental)
#   verify   rospack finds every package in the overlay, ouster_ros still the driver's, Python imports, FAST-LIO binary
#   map      map version, products and place database present (report only; push_to_robot.sh copies them)
set -uo pipefail
NAV_WS=${NAV_WS:-/home/administrator/nav_ws}
BASE_WS=${BASE_WS:-/home/administrator/husky_noetic_ws}
ROS_SETUP=${ROS_SETUP:-/opt/ros/noetic/setup.bash}
DATA_DISK=${DATA_DISK:-/media/administrator/data}
MAP_ROOT=${MAP_ROOT:-/home/administrator/maps/umh}
PY=${PYTHON:-python3}
JOBS=${JOBS:-4}
FASTLIO_COMMIT=7cc4175de6f8ba2edf34bab02a42195b141027e9
SRC=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." && pwd)
DEPLOY=$SRC/deploy
ROBOT_PKGS="lidar_localization map_session_logger umh_map_builder nav_bringup nav_gui nav_blackbox"
ALL_PKGS="$ROBOT_PKGS husky_nav_robot livox_ros_driver fast_lio"
FORBIDDEN_PKGS="husky_nav_replay ouster_ros"
# apt: build / run of the overlay (record + localize) | navigation (mode:=nav) | map builder renders (optional)
APT_CORE="ros-noetic-robot-localization ros-noetic-pcl-ros ros-noetic-eigen-conversions ros-noetic-tf2-ros
          ros-noetic-diagnostic-msgs ros-noetic-std-srvs ros-noetic-actionlib ros-noetic-actionlib-msgs
          ros-noetic-message-generation ros-noetic-rosbag libpython3-dev python3-numpy python3-yaml"
APT_NAV="ros-noetic-move-base-flex ros-noetic-mbf-msgs ros-noetic-teb-local-planner ros-noetic-costmap-2d
         ros-noetic-global-planner ros-noetic-costmap-converter ros-noetic-twist-mux python3-pil"
APT_OPT="python3-matplotlib"

MODE=apply; TESTS=0; FASTLIO_SRC=""
while [ $# -gt 0 ]; do
    case "$1" in
        --dry-run) MODE=dry ;;
        --tests) TESTS=1 ;;
        --fastlio-src) FASTLIO_SRC=$2; shift ;;
        -h|--help) sed -n '2,/^set -uo/p' "$0" | sed '$d'; exit 0 ;;
        *) echo "unknown argument $1"; exit 2 ;;
    esac; shift
done
FASTLIO_SRC=${FASTLIO_SRC:-$NAV_WS/vendor/FAST_LIO_7cc4175}
[ "$(id -u)" -ne 0 ] || { echo "Run as the robot user (administrator), not as root."; exit 1; }

diffs=0; changed=0; errors=0; warns=0
ok()   { printf '  ok      %s\n' "$*"; }
info() { printf '  info    %s\n' "$*"; }
warn() { printf '  WARN    %s\n' "$*"; warns=$((warns + 1)); }
todo() { printf '  WOULD   %s\n' "$*"; diffs=$((diffs + 1)); }
did()  { printf '  done    %s\n' "$*"; changed=$((changed + 1)); }
err()  { printf '  ERROR   %s\n' "$*"; errors=$((errors + 1)); }
LOGDIR=$NAV_WS/logs
logfile() { mkdir -p "$LOGDIR" && echo "$LOGDIR/$1_$(date +%Y%m%d_%H%M%S).log"; }
# run a command in the environment of the base workspace (ROS + husky_noetic_ws) or of the overlay, in a subshell
# (the positional parameters are cleared first: catkin's setup.bash would take them as its own arguments)
# shellcheck source=/dev/null
in_base()    { ( set +u; c=("$@"); set --; source "$ROS_SETUP" && source "$BASE_WS/devel/setup.bash" && "${c[@]}" ); }
# shellcheck source=/dev/null
in_overlay() { ( set +u; c=("$@"); set --; source "$ROS_SETUP" && source "$NAV_WS/devel/setup.bash" && "${c[@]}" ); }

echo "[system]"
if [ -r /etc/os-release ] && . /etc/os-release && [ "${VERSION_ID:-}" = 20.04 ]; then ok "Ubuntu $VERSION_ID"
else warn "not Ubuntu 20.04 (${PRETTY_NAME:-unknown}): the pinned wheels / apt names assume it"; fi
pyv=$($PY -c 'import sys; print("%d.%d" % sys.version_info[:2])' 2>/dev/null)
[ "$pyv" = 3.8 ] && ok "python3 $pyv" || err "python3 is '${pyv:-missing}', the stack and the wheels need 3.8"
npv=$($PY -c 'import numpy; print(numpy.__version__)' 2>/dev/null)
if [ -z "$npv" ]; then err "system numpy missing (apt python3-numpy)"
elif [ "$npv" = 1.17.4 ]; then ok "system numpy $npv (the wheels were checked against it)"
else warn "system numpy $npv (tested with Ubuntu 20.04's 1.17.4; >= 1.17.3 and < 1.25 is fine for scipy 1.8.1)"; fi
[ -f "$ROS_SETUP" ] && ok "ROS: $ROS_SETUP" || err "no ROS Noetic at $ROS_SETUP"
[ -f "$BASE_WS/devel/setup.bash" ] && ok "base workspace $BASE_WS (the overlay chains on it)" \
    || err "base workspace $BASE_WS/devel/setup.bash missing"
if grep -qs " $DATA_DISK " /proc/mounts; then ok "data disk mounted at $DATA_DISK"
else warn "$DATA_DISK is not a mount point (husky_setup.sh mounts it: udisksctl mount -b /dev/disk/by-label/data)"; fi
free_gb() { df -BG --output=avail "$1" 2>/dev/null | tail -1 | tr -dc 0-9; }
d=$NAV_WS; while [ ! -d "$d" ]; do d=$(dirname "$d"); done
fg=$(free_gb "$d"); { [ -n "$fg" ] && [ "$fg" -ge 3 ]; } && ok "$fg GB free for $NAV_WS" || err "only ${fg:-?} GB free on $d (need >= 3 GB)"
fg=$(free_gb "$HOME"); { [ -n "$fg" ] && [ "$fg" -ge 2 ]; } && ok "$fg GB free on the system disk" \
    || warn "only ${fg:-?} GB free on the system disk (ROS logs go to ~/.ros/log)"

echo "[apt]"
missing() { for p in "$@"; do dpkg-query -W -f='${Status}' "$p" 2>/dev/null | grep -q "install ok installed" || printf '%s ' "$p"; done; }
m_core=$(missing $APT_CORE); m_nav=$(missing $APT_NAV); m_opt=$(missing $APT_OPT)
[ -z "$m_core" ] && ok "build / record / localize packages installed" || err "missing (needed to build): $m_core"
[ -z "$m_nav" ] && ok "navigation packages installed (mode:=nav)" || warn "missing for mode:=nav: $m_nav"
[ -z "$m_opt" ] && ok "map builder renders (python3-matplotlib) installed" || info "optional, map builder on the robot: $m_opt"
if [ -n "$m_core$m_nav$m_opt" ]; then
    echo "  >> run yourself (this script never uses sudo):"
    echo "     sudo apt update && sudo apt install $m_core$m_nav$m_opt"
fi

echo "[sources]"
for p in $ROBOT_PKGS deploy/husky_nav_robot deploy/fastlio/livox_ros_driver; do
    link=$NAV_WS/src/$(basename "$p")
    if [ ! -f "$SRC/$p/package.xml" ]; then err "$SRC/$p missing: incomplete clone (git status)"
    elif [ "$(readlink "$link")" = "$SRC/$p" ]; then ok "$p linked"
    elif [ -e "$link" ] && [ ! -L "$link" ]; then err "$link is not a link: move it away (the only copy is $SRC/$p)"
    elif [ "$MODE" = dry ]; then todo "link $link -> $SRC/$p"
    else mkdir -p "$NAV_WS/src" && ln -sfn "$SRC/$p" "$link" && did "$p linked"; fi
done
loc=$(in_base rospack find wheel_odom_fix 2>/dev/null)
if [ -n "$loc" ] && [ "$(readlink -f "$loc")" = "$SRC/wheel_odom_fix" ]; then ok "wheel_odom_fix in the base workspace"
else
    [ -n "$loc" ] && why="resolves to $loc, not to this clone" || why="is not in the base workspace"
    err "wheel_odom_fix $why (husky_manager's localization needs it there):"
    echo "          ln -sfn $SRC/wheel_odom_fix $BASE_WS/src/wheel_odom_fix && cd $BASE_WS && catkin_make"
fi
[ -e "$NAV_WS/src/wheel_odom_fix" ] && err "wheel_odom_fix is also in the overlay: rm $NAV_WS/src/wheel_odom_fix"
for f in requirements-robot.txt fastlio/SHA256SUMS fastlio/fast_lio.patch; do
    [ -f "$DEPLOY/$f" ] || err "$DEPLOY/$f missing: incomplete clone (git status)"
done
bad=""
if [ -d "$NAV_WS/src" ]; then
    while IFS= read -r x; do
        n=$(sed -n 's:.*<name>\(.*\)</name>.*:\1:p' "$x" | head -1)
        for f in $FORBIDDEN_PKGS; do [ "$n" = "$f" ] && bad="$bad $x"; done
    done < <(find -L "$NAV_WS/src" -name package.xml -not -path '*/.git/*' 2>/dev/null)
fi
[ -z "$bad" ] && ok "no dev-only package in the overlay" \
    || err "dev-only packages in the overlay (they would shadow the robot's drivers), remove them:$bad"
clash=""
for p in $ALL_PKGS; do
    loc=$(in_base rospack find "$p" 2>/dev/null) && [ -n "$loc" ] && clash="$clash $p ($loc)"
done
[ -z "$clash" ] && ok "no overlay package also in the base workspace" || warn "the overlay shadows:$clash"

echo "[fastlio]"
patch_file=$DEPLOY/fastlio/fast_lio.patch
want="fast_lio $FASTLIO_COMMIT patch $(sha256sum "$patch_file" 2>/dev/null | cut -c1-16)"
have=$(cat "$NAV_WS/src/FAST_LIO/.husky_nav_vendor" 2>/dev/null)
if [ "$have" = "$want" ]; then ok "src/FAST_LIO = $FASTLIO_COMMIT + patch"
elif [ ! -d "$FASTLIO_SRC" ]; then err "FAST-LIO source $FASTLIO_SRC missing (push_to_robot.sh, or --fastlio-src DIR)"
elif ! (cd "$FASTLIO_SRC" && sha256sum -c --quiet --strict "$DEPLOY/fastlio/SHA256SUMS" >/dev/null 2>&1); then
    err "$FASTLIO_SRC is not FAST-LIO $FASTLIO_COMMIT (files differ from deploy/fastlio/SHA256SUMS)"
elif [ "$MODE" = dry ]; then todo "copy $FASTLIO_SRC to src/FAST_LIO and apply fast_lio.patch"
else
    tmp=$NAV_WS/src/.FAST_LIO.new; rm -rf "$tmp"; mkdir -p "$tmp"
    if (cd "$FASTLIO_SRC" && cut -c67- "$DEPLOY/fastlio/SHA256SUMS" | xargs -d '\n' cp -a --parents -t "$tmp/") \
       && patch -s -p1 -N -d "$tmp" < "$patch_file"; then
        mkdir -p "$tmp/Log" "$tmp/PCD"           # FAST-LIO writes its debug files under its source path
        echo "$want" > "$tmp/.husky_nav_vendor"
        rm -rf "$NAV_WS/src/FAST_LIO"; mv "$tmp" "$NAV_WS/src/FAST_LIO"; did "src/FAST_LIO = $FASTLIO_COMMIT + patch"
    else rm -rf "$tmp"; err "copy / patch of FAST-LIO failed"; fi
fi

echo "[pydeps]"
REQ=$DEPLOY/requirements-robot.txt
want="$(sha256sum "$REQ" 2>/dev/null | cut -c1-16) py$pyv"
have=$(cat "$NAV_WS/pydeps/.husky_nav_stamp" 2>/dev/null)
pipwhl=$(ls "$NAV_WS"/wheels/pip-*.whl 2>/dev/null | head -1)
if [ "$have" = "$want" ]; then ok "pydeps match requirements-robot.txt"
elif [ -z "$pipwhl" ]; then err "no wheels in $NAV_WS/wheels (push_to_robot.sh copies them)"
elif [ "$MODE" = dry ]; then todo "pip install --target $NAV_WS/pydeps -r requirements-robot.txt (from wheels/, offline)"
else
    log=$(logfile pip); rm -rf "$NAV_WS/pydeps.new"
    # pip runs from its wheel: no python3-pip needed, nothing installed system-wide
    if PIP_DISABLE_PIP_VERSION_CHECK=1 PIP_NO_CACHE_DIR=1 PYTHONNOUSERSITE=1 $PY "$pipwhl/pip" install --no-index \
         --find-links "$NAV_WS/wheels" --no-deps --only-binary=:all: --no-warn-script-location \
         --target "$NAV_WS/pydeps.new" -r "$REQ" > "$log" 2>&1; then
        echo "$want" > "$NAV_WS/pydeps.new/.husky_nav_stamp"
        rm -rf "$NAV_WS/pydeps"; mv "$NAV_WS/pydeps.new" "$NAV_WS/pydeps"; did "pydeps installed (log $log)"
    else rm -rf "$NAV_WS/pydeps.new"; err "pip failed, see $log"; fi
fi

echo "[gui]"
REQG=$DEPLOY/requirements-gui.txt
sys_flask=$($PY -c 'import flask, flask_socketio, importlib; print("Flask %s, Flask-SocketIO %s (%s)" % (flask.__version__,
    getattr(flask_socketio, "__version__", "?"), flask.__file__.rsplit("/", 2)[0]))' 2>/dev/null)
[ -n "$sys_flask" ] && ok "system $sys_flask (the GUI uses it)" || info "no system Flask / Flask-SocketIO: the GUI uses pydeps_gui"
want="$(sha256sum "$REQG" 2>/dev/null | cut -c1-16) py$pyv"
have=$(cat "$NAV_WS/pydeps_gui/.husky_nav_stamp" 2>/dev/null)
if [ "$have" = "$want" ]; then ok "pydeps_gui match requirements-gui.txt"
elif [ ! -d "$NAV_WS/wheels_gui" ] || [ -z "$pipwhl" ]; then
    [ -n "$sys_flask" ] && warn "no GUI wheels in $NAV_WS/wheels_gui (fallback only; push_to_robot.sh copies them)" \
        || err "no Flask for the GUI: no system Flask and no $NAV_WS/wheels_gui (push_to_robot.sh)"
elif [ "$MODE" = dry ]; then todo "pip install --target $NAV_WS/pydeps_gui -r requirements-gui.txt (from wheels_gui/, offline)"
else
    log=$(logfile pip_gui); rm -rf "$NAV_WS/pydeps_gui.new"
    if PIP_DISABLE_PIP_VERSION_CHECK=1 PIP_NO_CACHE_DIR=1 PYTHONNOUSERSITE=1 $PY "$pipwhl/pip" install --no-index \
         --find-links "$NAV_WS/wheels_gui" --no-deps --only-binary=:all: --no-warn-script-location \
         --target "$NAV_WS/pydeps_gui.new" -r "$REQG" > "$log" 2>&1; then
        echo "$want" > "$NAV_WS/pydeps_gui.new/.husky_nav_stamp"
        rm -rf "$NAV_WS/pydeps_gui"; mv "$NAV_WS/pydeps_gui.new" "$NAV_WS/pydeps_gui"; did "pydeps_gui installed (log $log)"
    else rm -rf "$NAV_WS/pydeps_gui.new"; err "pip (GUI wheels) failed, see $log"; fi
fi

echo "[build]"
if [ "$MODE" = dry ] && [ "$errors" -gt 0 ]; then info "catkin_make once the errors above are fixed"
elif [ "$MODE" = dry ]; then todo "catkin_make -j$JOBS Release in $NAV_WS (chained on $BASE_WS/devel)"
elif [ "$errors" -gt 0 ]; then err "not building: fix the errors above first"
else
    log=$(logfile catkin_make)
    echo "  ...     catkin_make -j$JOBS (log $log; FAST-LIO takes a few minutes the first time)"
    if in_base bash -c "cd '$NAV_WS' && nice -n 10 catkin_make -j$JOBS -DCMAKE_BUILD_TYPE=Release \
                        -DCATKIN_ENABLE_TESTING=OFF" > "$log" 2>&1; then did "overlay built"
    else err "catkin_make failed: tail of $log:"; tail -n 25 "$log" | sed 's/^/          /'; fi
fi

echo "[verify]"
if [ ! -f "$NAV_WS/devel/setup.bash" ]; then
    [ "$MODE" = dry ] && info "overlay not built yet" || err "no $NAV_WS/devel/setup.bash"
else
    for p in $ALL_PKGS; do
        loc=$(in_overlay rospack find "$p" 2>/dev/null)
        case "$loc" in "$NAV_WS"/*) ok "rospack $p" ;; "") err "rospack does not find $p" ;;
                       *) err "$p resolves to $loc, not the overlay" ;; esac
    done
    loc=$(in_overlay rospack find ouster_ros 2>/dev/null)
    case "$loc" in "$NAV_WS"/*) err "ouster_ros resolves into the overlay ($loc)" ;;
                   "") warn "ouster_ros not found (the robot's Ouster driver is in $BASE_WS)" ;; *) ok "ouster_ros = $loc" ;; esac
    [ -x "$NAV_WS/devel/lib/fast_lio/fastlio_mapping" ] && ok "fastlio_mapping built" || err "fastlio_mapping missing"
    out=$(in_overlay $PY -c '
import numpy, scipy, gtsam, kiss_icp, yaml
from kiss_icp.pybind import kiss_icp_pybind
from scipy import ndimage
from scipy.spatial import cKDTree
import wheel_odom_fix.core, map_session_logger.recorder, umh_map_builder.routing, lidar_localization.localizer
import nav_bringup.mission, nav_bringup.cmd_gate, nav_bringup.live_layer, nav_blackbox.core, rosbag
from nav_bringup.msg import FollowRouteAction
print("numpy %s, scipy %s (%s), kiss-icp %s" % (numpy.__version__, scipy.__version__, scipy.__file__.rsplit("/", 2)[0],
      kiss_icp.__version__))' 2>&1)
    [ $? -eq 0 ] && ok "python imports: $out" || err "python imports failed: $(echo "$out" | tail -n 3 | tr '\n' ' ')"
    out=$(in_overlay $PY -c 'import PIL; print(PIL.__version__)' 2>&1) && ok "Pillow $out (route manager, products)" \
        || warn "Pillow missing (python3-pil): the route manager and the map products need it"
    out=$(in_overlay $PY -c '
import os, sys
b = set(sys.modules)
try:
    import flask_socketio
except ImportError:
    [sys.modules.pop(m) for m in set(sys.modules) - b]
    sys.path.insert(0, os.environ.get("HUSKY_NAV_PYDEPS_GUI", ""))
import flask, flask_socketio, nav_gui.app, nav_gui.ros_backend
print("GUI: Flask %s from %s" % (flask.__version__, flask.__file__.rsplit("/", 2)[0]))' 2>&1) && ok "$out" \
        || err "nav_gui imports failed: $(echo "$out" | tail -n 2 | tr '\n' ' ')"
fi

echo "[map]"
if [ ! -f "$MAP_ROOT/LATEST" ]; then warn "no map in $MAP_ROOT (push_to_robot.sh --map vNNNN): localize / nav need one"
else
    v=$(cat "$MAP_ROOT/LATEST")
    for f in manifest.yaml georef.yaml tiles/index.yaml products/costmap/global_costmap.yaml \
             products/path_graph/path_graph.yaml products/path_graph/path_graph.geojson products/web/meta.json; do
        [ -f "$MAP_ROOT/$v/$f" ] || { warn "map $v: $f missing"; continue; }
    done
    [ -f "$MAP_ROOT/$v/products/path_graph/path_graph.yaml" ] && ok "map $v ($(du -sh "$MAP_ROOT/$v" 2>/dev/null | cut -f1))"
    db=$MAP_ROOT/cache/lidar_localization/${v}_placedb.npz
    [ -f "$db" ] && ok "place database $db" \
        || warn "no place database $db: without it only GNSS / operator priors relocalize (push it from the PC)"
fi

if [ "$TESTS" = 1 ] && [ "$MODE" = apply ] && [ "$errors" -eq 0 ]; then
    echo "[tests]"
    for p in wheel_odom_fix $ROBOT_PKGS; do
        log=$(logfile "test_$p")
        if in_overlay bash -c "cd '$SRC' && OMP_NUM_THREADS=1 nice -n 10 $PY -m unittest discover -s $p/test" \
             > "$log" 2>&1; then ok "$p: $(grep -E '^Ran ' "$log")"
        else err "$p unit tests failed: $log"; fi
    done
fi

echo
if [ "$MODE" = dry ]; then echo "dry run: $diffs change(s) would be made, $errors error(s), $warns warning(s)"
else echo "$changed change(s), $errors error(s), $warns warning(s)"; fi
if [ "$errors" -eq 0 ] && [ "$MODE" = apply ]; then
    echo "Use it: the slam and autonomy services (web manager, navigation GUI). In a terminal: husky_nav_setup"
    echo "Then:                  $DEPLOY/check_robot.sh --mode record   (docs/robot_runbook.md)"
fi
exit $(( errors > 0 ))
