#!/usr/bin/env bash
# Pre-flight check of the Husky for husky_navigation. Read-only: starts nothing, changes nothing, never uses sudo (it
# only subscribes to topics for a few seconds). Run on the robot as administrator, with the robot services up; run it
# again while robot.launch runs to check the stack itself (its nodes are detected).
#
#   deploy/check_robot.sh [--mode record|localize|nav] [--duration S]      (default: record, 8 s of topic sampling)
#
# Prints OK / WARN / FAIL per line; the exit code is the number of FAILs (0 = go). Sections: software (overlay, Python
# packages, apt), map, disks, services, sensors (rates, stamps vs the system clock), clock / PTP, conflicts (/cmd_vel,
# map -> odom, move_base, a second FAST-LIO), running stack, CPU / memory. The full time-base check of the capture
# system is test_utils' post_boot_check.sh (run it after a cold boot).
set -uo pipefail
NAV_WS=${NAV_WS:-/home/administrator/nav_ws}
ROS_SETUP=${ROS_SETUP:-/opt/ros/noetic/setup.bash}
DATA_DISK=${DATA_DISK:-/media/administrator/data}
MAP_ROOT=${MAP_ROOT:-/home/administrator/maps/umh}
SESSIONS=${SESSIONS:-/media/administrator/data/map_sessions}
BLACKBOX_ROOT=${BLACKBOX_ROOT:-/media/administrator/data/blackbox}
PY=${PYTHON:-python3}
MODE=record; DUR=8
while [ $# -gt 0 ]; do
    case "$1" in
        --mode) MODE=$2; shift ;;
        --duration) DUR=$2; shift ;;
        -h|--help) sed -n '2,12p' "$0"; exit 0 ;;
        *) echo "unknown argument $1"; exit 2 ;;
    esac; shift
done
case "$MODE" in record|localize|nav) ;; *) echo "--mode must be record, localize or nav"; exit 2 ;; esac
fails=0; warns=0
ok()   { printf '  OK    %s\n' "$*"; }
info() { printf '  info  %s\n' "$*"; }
warn() { printf '  WARN  %s\n' "$*"; warns=$((warns + 1)); }
fail() { printf '  FAIL  %s\n' "$*"; fails=$((fails + 1)); }
# FAIL in the modes listed in $1, WARN otherwise
need() { case " $1 " in *" $MODE "*) shift; fail "$@" ;; *) shift; warn "$@" ;; esac; }

echo "== husky_navigation pre-flight, mode $MODE, $(date -Is) on $(hostname)"
echo "== software"
MASTER=${ROS_MASTER_URI:-http://localhost:11311}      # the caller's master (husky_setup.sh: cpr-gnr107:11311)
if [ -f "$NAV_WS/devel/setup.bash" ]; then
    set +u
    # shellcheck source=/dev/null
    source "$ROS_SETUP"
    # shellcheck source=/dev/null
    source "$NAV_WS/devel/setup.bash"
    set -u
    ok "overlay $NAV_WS, code $(git -C "$(dirname "$(readlink -f "$0")")" describe --always --dirty --tags 2>/dev/null)"
else fail "overlay not built ($NAV_WS/devel/setup.bash): deploy/install_robot.sh"; fi
export ROS_MASTER_URI=$MASTER
pyv=$($PY -c 'import sys; print("%d.%d.%d" % sys.version_info[:3])' 2>/dev/null)
case "$pyv" in 3.8.*) ok "python3 $pyv" ;; *) fail "python3 '$pyv' (the stack needs 3.8)" ;; esac
out=$($PY -c '
import numpy, scipy, kiss_icp, yaml
from kiss_icp.pybind import kiss_icp_pybind
print("numpy %s (%s), scipy %s, kiss-icp %s, PyYAML %s" % (numpy.__version__, numpy.__file__.rsplit("/", 2)[0],
      scipy.__version__, kiss_icp.__version__, yaml.__version__))' 2>&1) && ok "$out" || fail "python packages: $(echo "$out" | tail -1)"
$PY -c 'import gtsam' 2>/dev/null && ok "gtsam importable (map builder)" || warn "gtsam not importable (map builder only)"
$PY -c 'import PIL' 2>/dev/null && ok "Pillow importable" || need "nav" "Pillow missing (python3-pil): route manager"
out=$($PY -c '
import os, sys
b = set(sys.modules)
try:
    import flask_socketio
except ImportError:
    [sys.modules.pop(m) for m in set(sys.modules) - b]
    sys.path.insert(0, os.environ.get("HUSKY_NAV_PYDEPS_GUI", ""))
import flask, flask_socketio
print("GUI Flask %s (%s)" % (flask.__version__, flask.__file__.rsplit("/", 2)[0]))' 2>&1) && ok "$out" \
    || warn "navigation GUI: Flask / Flask-SocketIO not importable (install_robot.sh: pydeps_gui)"
if (exec 3<>/dev/tcp/127.0.0.1/5053) 2>/dev/null; then info "navigation GUI answers on :5053"
else info "navigation GUI not running (roslaunch nav_gui nav_gui.launch; docs/nav_gui.md)"; fi
case "$(rospack find wheel_odom_fix 2>/dev/null)" in
    "") fail "package wheel_odom_fix not found: husky_manager's localization needs it in the base workspace" ;;
    "$NAV_WS"/*) fail "wheel_odom_fix is in the overlay: it belongs only in the base workspace (install_robot.sh)" ;;
    *) ok "wheel_odom_fix from the base workspace" ;;
esac
for p in lidar_localization map_session_logger umh_map_builder nav_bringup nav_gui nav_blackbox husky_nav_robot fast_lio; do
    loc=$(rospack find "$p" 2>/dev/null)
    case "$loc" in "$NAV_WS"/*) ;; "") fail "package $p not found" ;; *) warn "package $p from $loc, not the overlay" ;; esac
done
[ -x "$NAV_WS/devel/lib/fast_lio/fastlio_mapping" ] && ok "packages + fastlio_mapping in the overlay" || fail "fastlio_mapping not built"
loc=$(rospack find ouster_ros 2>/dev/null)
case "$loc" in "$NAV_WS"/*) fail "ouster_ros resolves into the overlay ($loc): a dev stub shadows the driver" ;; *) ;; esac
miss=""
for p in ros-noetic-move-base-flex ros-noetic-teb-local-planner ros-noetic-costmap-2d ros-noetic-global-planner \
         ros-noetic-costmap-converter ros-noetic-twist-mux python3-pil; do
    dpkg-query -W -f='${Status}' "$p" 2>/dev/null | grep -q "install ok installed" || miss="$miss $p"
done
[ -z "$miss" ] && ok "navigation apt packages installed" || need "nav" "missing for mode:=nav:$miss (sudo apt install ...)"

echo "== map"
if [ -f "$MAP_ROOT/LATEST" ]; then
    v=$(cat "$MAP_ROOT/LATEST"); bad=""
    for f in georef.yaml tiles/index.yaml products/costmap/global_costmap.yaml products/path_graph/path_graph.yaml; do
        [ -f "$MAP_ROOT/$v/$f" ] || bad="$bad $f"; done
    [ -z "$bad" ] && ok "map $MAP_ROOT/$v" || need "localize nav" "map $v incomplete:$bad"
    [ -f "$MAP_ROOT/cache/lidar_localization/${v}_placedb.npz" ] && ok "place database of $v" \
        || need "localize nav" "no place database for $v (push_to_robot.sh --map $v)"
else need "localize nav" "no map version in $MAP_ROOT (push_to_robot.sh --map vNNNN)"; fi

echo "== disks"
gb() { df -BG --output=avail "$1" 2>/dev/null | tail -1 | tr -dc 0-9; }
if grep -qs " $DATA_DISK " /proc/mounts; then
    g=$(gb "$DATA_DISK")
    if [ "$g" -lt 5 ]; then fail "data disk: $g GB free"; elif [ "$g" -lt 60 ]; then warn "data disk: $g GB free (a SLAM bag takes ~55 GB/h)"
    else ok "data disk: $g GB free"; fi
    mkdir -p "$SESSIONS" 2>/dev/null; [ -w "$SESSIONS" ] && ok "sessions folder $SESSIONS writable" || fail "$SESSIONS not writable"
else need "record" "no map session nor black box: data disk not mounted at $DATA_DISK (udisksctl mount -b /dev/disk/by-label/data)"; fi
if [ -d "$DATA_DISK" ]; then          # black box (robot.launch mode:=localize / nav): light bags + incident folders
    mkdir -p "$BLACKBOX_ROOT" 2>/dev/null
    if [ -w "$BLACKBOX_ROOT" ]; then
        lb=$(du -sm "$BLACKBOX_ROOT/light" 2>/dev/null | cut -f1); ib=$(du -sm "$BLACKBOX_ROOT/incidents" 2>/dev/null | cut -f1)
        ni=$(ls -d "$BLACKBOX_ROOT"/incidents/*/ 2>/dev/null | wc -l)
        ok "black box $BLACKBOX_ROOT writable: light bags ${lb:-0} MB (cap 15 GB), $ni incidents ${ib:-0} MB (cap 30 GB)"
        g=$(gb "$DATA_DISK")
        [ "${g:-0}" -ge 20 ] || need "localize nav" "data disk: $g GB free: the black box writes no heavy dump below 15 GB"
    else need "localize nav" "black box folder $BLACKBOX_ROOT not writable"; fi
fi
g=$(gb /); [ "$g" -ge 5 ] && ok "system disk: $g GB free" || warn "system disk: $g GB free"
l=$(du -sm "${ROS_LOG_DIR:-$HOME/.ros/log}" 2>/dev/null | cut -f1)
[ "${l:-0}" -lt 2000 ] && ok "ROS logs ${l:-0} MB" || warn "ROS logs $l MB in ${ROS_LOG_DIR:-$HOME/.ros/log} (rosclean purge)"

echo "== services"
for u in roscore husky_base sensors localization; do
    s=$(systemctl is-active "$u" 2>/dev/null)
    if [ "$s" = active ]; then ok "$u active"
    elif [ "$u" = localization ]; then need "localize nav" "$u $s: no odom -> base_link (ekf_se_odom)"
    else fail "$u $s"; fi
done

echo "== ROS graph, sensors, clock, conflicts (sampling $DUR s on $ROS_MASTER_URI)"
pyout=$(MODE=$MODE DUR=$DUR timeout $((DUR + 40)) $PY - <<'PYEOF' 2>&1
import json, os, struct, sys, time
import rosgraph, rospy
from rospy import AnyMsg
mode, dur = os.environ["MODE"], float(os.environ["DUR"])
nav, loc = mode == "nav", mode in ("localize", "nav")
def out(level, msg): print("%s %s" % (level, msg))
master = rosgraph.Master("/check_robot")
try:
    pubs, subs, _ = master.getSystemState()
except Exception as e:
    out("FAIL", "no ROS master (%s): roscore.service?" % e); sys.exit(0)
pubs = dict(pubs)
nodes = set(n for _, ns in list(pubs.items()) + subs for n in ns)
rospy.init_node("check_robot", anonymous=True, disable_signals=True)
ours = {"/laserMapping", "/map_session_logger", "/lidar_localization",
        "/nav/live_traversability", "/nav/route_manager", "/nav/cmd_gate", "/move_base_flex", "/blackbox",
        "/blackbox_light_rec"}
running = sorted(ours & nodes)
stats = {}
def header_stamp(buff):
    secs, nsecs = struct.unpack_from("<II", buff, 4)
    return secs + nsecs * 1e-9
def cb(topic, with_stamp, extra=None):
    def f(m):
        now = time.time()
        s = stats.setdefault(topic, {"n": 0, "t0": now, "t1": now, "age": [], "extra": None})
        s["n"] += 1; s["t1"] = now
        if with_stamp:
            try:
                s["age"].append(now - header_stamp(m._buff))
            except Exception:
                pass
        if extra:
            s["extra"] = extra(m._buff, m._connection_header.get("callerid"), s["extra"])
    return f
def fix_status(b, caller, prev):
    L = struct.unpack_from("<I", b, 12)[0]
    return struct.unpack_from("<b", b, 16 + L)[0]
def tf_pairs(b, caller, prev):
    prev = prev or {}
    from tf2_msgs.msg import TFMessage
    m = TFMessage(); m.deserialize(b)
    for t in m.transforms:
        prev.setdefault((t.header.frame_id.lstrip("/"), t.child_frame_id.lstrip("/")), set()).add(caller)
    return prev
def string_data(b, caller, prev):
    L = struct.unpack_from("<I", b, 0)[0]
    return b[4:4 + L].decode("utf-8", "replace")
def diag_message(b, caller, prev):
    # diagnostic_msgs/DiagnosticStatus: int8 level, string name, string message, ...
    L = struct.unpack_from("<I", b, 1)[0]
    M = struct.unpack_from("<I", b, 5 + L)[0]
    return b[9 + L:9 + L + M].decode("utf-8", "replace")
# topic: (expected Hz, tolerance, header stamp, required: all | nav | ours | "", extra parser)
T = {"/ouster/points": (10, 1.0, True, "all", None), "/ouster/imu": (100, 10, True, "all", None),
     "/imu/data": (20, 5, True, "all", None), "/joint_states": (None, None, True, "all", None),
     "/gnss/fix": (1, 0.5, True, "", fix_status), "/tf": (None, None, False, "all", tf_pairs),
     "/ouster/ptp_guard/status": (None, None, False, "", string_data), "/joy_teleop/joy": (None, None, True, "", None)}
if running:
    T.update({"/odometry/fastlio": (10, 1.0, True, "ours", None),
              "/odometry/wheel_fixed": (None, None, True, "ours", None)})
    if "/lidar_localization" in running:
        T["/localization/status"] = (None, None, False, "ours", diag_message)
    if "/blackbox" in running:
        T["/blackbox/status"] = (None, None, False, "", string_data)
for t, (hz, tol, st, req, ex) in T.items():
    rospy.Subscriber(t, AnyMsg, cb(t, st, ex), queue_size=50, buff_size=2 ** 24)
time.sleep(dur)
for t, (hz, tol, st, req, ex) in T.items():
    s = stats.get(t)
    n = s["n"] if s else 0
    needed = req in ("all", "ours") or (req == "nav" and nav)
    if t == "/ouster/ptp_guard/status":
        if n == 0:
            out("WARN", "%s: nothing received (ouster_ptp_guard in sensors.service)" % t)
            continue
        try:
            d = json.loads(s["extra"])
            out("OK" if d.get("ok") else "FAIL", "Ouster PTP guard ok=%s (%s)" % (
                d.get("ok"), ", ".join("%s=%s" % kv for kv in list(d.items())[:5])))
        except Exception:
            out("WARN", "%s: unreadable" % t)
        continue
    if t == "/tf":
        continue
    if t == "/blackbox/status":
        try:
            d = json.loads(s["extra"])
            h = d["heavy"]
            out("OK" if h["span_s"] > 30 and d["metadata"] else "WARN",
                "black box: Ouster packets in RAM %.0f s / %.0f MB, light ring %.0f s, Ouster metadata %s, %s incidents, "
                "%s GB free%s" % (h["span_s"], h["mb"], d["light"]["span_s"], "ok" if d["metadata"] else "MISSING (no "
                "replay of heavy dumps)", d["incidents"], d["free_gb"],
                "" if "/blackbox_light_rec" in running else "; the light recorder /blackbox_light_rec is NOT running"))
        except Exception:
            out("WARN", "black box: /blackbox/status unreadable or not received")
        continue
    if n == 0:
        if t == "/joy_teleop/joy":
            out("WARN" if nav else "info", "%s: no messages (move a stick during the check; dead-man button)" % t)
        else:
            out("FAIL" if needed else "WARN", "%s: no messages in %.0f s" % (t, dur))
        continue
    rate = (n - 1) / max(s["t1"] - s["t0"], 1e-3) if n > 1 else 0.0
    msg, lvl = "%s: %.1f Hz" % (t, rate), "OK"
    if hz is not None and abs(rate - hz) > tol:
        lvl = "FAIL" if needed else "WARN"
        msg += " (expected %g)" % hz
    if s["age"]:
        a = sorted(s["age"])
        med = a[len(a) // 2]
        msg += ", stamp age median %.3f s" % med
        lim = (0.3, 1.0) if t == "/ouster/points" else (0.2, 1.0)
        if abs(med) > lim[1]:
            lvl = "FAIL"
            msg += " (sensor time base != system clock)"
        elif abs(med) > lim[0] and lvl == "OK":
            lvl = "WARN"
    if t == "/gnss/fix" and s["extra"] is not None:
        msg += ", fix status %d" % s["extra"]
        if s["extra"] < 0:
            msg += " (no fix: normal indoors and for 5-6 min after a cold start)"
            lvl = "WARN" if lvl == "OK" else lvl
    if t == "/localization/status":
        msg += ", status %s" % s["extra"]
    out(lvl, msg)
# TF: who publishes what
pairs = (stats.get("/tf") or {}).get("extra") or {}
ob = pairs.get(("odom", "base_link"))
if ob:
    out("OK" if len(ob) == 1 else "FAIL", "odom -> base_link from %s" % ", ".join(sorted(ob)))
else:
    out("FAIL" if loc else "WARN", "no odom -> base_link on /tf (ekf_se_odom, localization.service)")
mo = pairs.get(("map", "odom"))
if mo:
    others = sorted(mo - {"/lidar_localization"})
    if others:
        out("FAIL", "map -> odom published by %s (only lidar_localization may: ekf_se_map publish_tf false, no world_frame map)" % ", ".join(others))
    else:
        out("OK", "map -> odom only from /lidar_localization")
else:
    out("OK" if "/lidar_localization" not in running else "WARN", "no map -> odom on /tf yet" if running else "nobody publishes map -> odom (lidar_localization will)")
# conflicts
cmd = sorted(set(pubs.get("/cmd_vel", [])) - {"/nav/cmd_gate"})
if cmd:
    out("FAIL", "/cmd_vel published by %s: only nav_bringup's cmd_gate may command autonomy" % ", ".join(cmd))
else:
    out("OK", "/cmd_vel: %s" % ("published by /nav/cmd_gate" if pubs.get("/cmd_vel") else "no publisher"))
for n in ("/move_base", "/move_base_node"):
    if n in nodes:
        out("FAIL", "%s is running: never together with nav_bringup" % n)
fl = [n for n in nodes if "laserMapping" in n or "fastlio" in n.lower()]
if fl and "/map_session_logger" not in nodes and "/lidar_localization" not in nodes:
    out("FAIL", "a FAST-LIO is already running (%s): stop it before robot.launch (only one may run)" % ", ".join(fl))
if "/twist_mux" in nodes:
    try:
        topics = rospy.get_param("/twist_mux/topics")
        desc = ", ".join("%s:%s/%s" % (d.get("name"), d.get("topic"), d.get("priority")) for d in topics)
        nav_in = [d for d in topics if d.get("topic", "").strip("/") == "nav/cmd_vel"]
        if not nav_in:
            out("WARN", "twist_mux inputs %s: no nav/cmd_vel, the autonomy unit's input (husky_base started without "
                "husky_manager's config/husky_control_extras.yaml?); by hand, robot.launch armed_topic:=/cmd_vel" % desc)
        else:
            p_nav = nav_in[0].get("priority", 0)
            low = [d.get("name") for d in topics if d.get("name") in ("joy", "kb", "interactive_marker")
                   and d.get("priority", 0) <= p_nav]
            if low:
                out("FAIL", "twist_mux inputs %s: %s not above the autonomy's nav/cmd_vel" % (desc, ", ".join(low)))
            else:
                out("OK", "twist_mux inputs %s: the autonomy's nav/cmd_vel below every human input" % desc)
    except Exception:
        out("info", "twist_mux running (inputs not readable)")
else:
    out("FAIL" if nav else "WARN", "no /twist_mux node (husky_base.service)")
if running:
    out("info", "robot.launch nodes running: %s" % ", ".join(running))
PYEOF
)
while IFS= read -r line; do
    lvl=${line%% *}; msg=${line#* }
    case "$lvl" in OK) ok "$msg" ;; WARN) warn "$msg" ;; FAIL) fail "$msg" ;; info) info "$msg" ;;
                   *) [ -n "$line" ] && info "$line" ;; esac
done <<< "$pyout"

echo "== clock"
y=$(date +%Y); [ "$y" -ge 2026 ] && ok "system date $(date -Is)" || fail "system date $(date -Is) (dead CMOS battery, no time source yet)"
[ "$(timedatectl show -p NTPSynchronized --value 2>/dev/null)" = yes ] && ok "NTP / chrony synchronised" \
    || warn "clock not synchronised (outdoors: GNSS time takes over once there is a fix)"
tr=$(chronyc -n tracking 2>/dev/null)
if [ -n "$tr" ]; then
    ref=$(echo "$tr" | awk -F': ' '/Reference ID/{print $2}'); st=$(echo "$tr" | awk -F': ' '/System time/{print $2}')
    lp=$(echo "$tr" | awk -F': ' '/Leap status/{print $2}')
    [ "$lp" = Normal ] && ok "chrony: $ref, $st" || warn "chrony leap status '$lp' ($ref, $st)"
fi

echo "== CPU / memory"
read -r _ u1 n1 s1 i1 w1 q1 sq1 st1 _ < /proc/stat; sleep 3
read -r _ u2 n2 s2 i2 w2 q2 sq2 st2 _ < /proc/stat
tot=$(( (u2+n2+s2+i2+w2+q2+sq2+st2) - (u1+n1+s1+i1+w1+q1+sq1+st1) )); idle=$(( (i2+w2) - (i1+w1) ))
pidle=$(( 100 * idle / (tot > 0 ? tot : 1) )); nc=$(nproc)
msg="CPU idle $pidle % of $nc threads, load $(cut -d' ' -f1-3 /proc/loadavg)"
if [ "$pidle" -lt 25 ]; then fail "$msg"; elif [ "$pidle" -lt 45 ]; then warn "$msg (the nav stack needs ~3 threads)"; else ok "$msg"; fi
LC_ALL=C top -b -c -w 512 -n 2 -d 2 -o %CPU 2>/dev/null | awk '/^ *PID/{blk++} blk==2 && $1 ~ /^[0-9]+$/ {
    c = ""; for (k = 12; k <= NF; k++) c = c " " $k; printf "  info  %5s %%%s\n", $9, substr(c, 1, 90); if (++n == 8) exit}'
ma=$(awk '/MemAvailable/{print int($2/1048576)}' /proc/meminfo)
[ "$ma" -ge 4 ] && ok "memory available $ma GB" || warn "memory available $ma GB"

echo
echo "$fails FAIL, $warns WARN (mode $MODE)"
exit "$fails"
