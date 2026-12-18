#!/bin/bash
# PC pre-deploy check of husky_navigation: what can be verified WITHOUT the robot, in one command, before
# deploy/push_to_robot.sh. Starts nothing on the robot, writes only under --out.
#
#   deploy/predeploy_check.sh [--quick] [--version vNNNN] [--map-root DIR] [--out DIR] [--skip a,b] [--port 11501]
#
# Steps (PASS / FAIL / SKIP / INCONC / ABORT each; the exit code is the number of FAILs + ABORTs; a summary table at
# the end + summary.json).
# Resource policy (the PC is shared with GPU trainings; nav_bringup/tools/resguard.py): everything runs at nice 19,
# ionice best-effort 7, pinned to MAX_CPUS CPUs (default 4; NAV_CPUS=list to choose them), parallel jobs <= MAX_CPUS;
# each step's process tree is sampled every 10 s (OUT/resources.tsv; mean / peak cores and peak RSS per step in
# summary.json) and stopped if its RSS exceeds MAX_RAM_GB (default 8): step ABORT.
# sim and shadow run on simulated time slower than real time (SIM_RATE, SHADOW_RATE) and measure their own CPU
# starvation (controller / simulator / clock rates; replay latencies): a starved result is INCONC (not verified, not
# counted as a failure; re-run later or at a lower rate), never PASS or FAIL.
#   unit38   unit tests of the robot packages in the Python 3.8 venv (the robot's Python; $NAV_PY38_ENV), incl. the
#            randomized property tests of the mission core (nav_bringup test_mission_properties: random seeds, kept
#            regression seeds, known bugs still failing, the 2026-12-02 livelock mutation)
#   unit312  the same in RoboStack Noetic (Python 3.12; umh_map_builder's builder tests need gtsam: skipped there)
#   fuzz     more property-test seeds: nav_bringup/test/mission_fuzz.py --seeds 0:N (N 400, --quick 60; generator v4:
#            synthetic c-space, narrow passages; FUZZ_JOBS workers, default 4); violations of the open known_issues of
#            nav_bringup/test/mission_fuzz_regressions.json are listed as known and do not fail the step
#   map      nav_bringup/tools/map_check.py on the version to push (ERROR = fail; narrow places and driven ground
#            that the costmap blocks are listed as warnings)
#   sim      short closed-loop simulation campaign (nav_bringup/tools/sim_campaign.py, ROS --port: the first 4 seeds
#            from 100 whose time budget is <= 450 simulated s, generated on the map version checked) at
#            SIM_RATE x wall time (default 0.5: at 1x the loaded PC changes the closed-loop results)
#   shadow   shadow-mode replay of 150 s of the 2026-11-30 night bag through the whole stack (husky_nav_replay ->
#            FAST-LIO -> lidar_localization -> nav_bringup shadow; tools/shadow_eval.sh on --port) on the map version
#            checked (its place database from MAP_ROOT/cache/lidar_localization, as on the robot) + eval_shadow.py
#            against fixed thresholds; reads ~2.5 GB under the heavy-IO lock. Bag played at SHADOW_RATE x real time
#            (default 0.25). Starved (INCONC) when the localization's guard reports IMU / odometry gaps after the
#            first 15 s of play (the bag has none: the replay dropped data), the light wheel-odometry node lags
#            (p95 > 0.1 s), the live grid runs below half its rate or the localization pose lags (p95 > 0.5 s after
#            the first 20 s, the TF tolerance).
# --quick: unit38 + unit312 + fuzz (60 seeds) + map (~20-25 min on the loaded PC; lidar_localization's tests ~6 min).
# Full: ~85 min (2026-12-03, v0005, load average 26: tests 21 min, fuzz 19, sim 31, shadow 11 + the heavy-IO lock).
set -uo pipefail
REPO=$(cd "$(dirname "$0")/.." && pwd)
[ -n "${NAV_DEV_ENV:-}" ] || . "$REPO/dev/dev_env.sh" || exit 2   # NAV_* paths (dev/dev_env.sh)
MAP_ROOT=$NAV_MAP_ROOT
VERSION=""
OUT=$NAV_DEV_OUT/predeploy/$(date +%Y%m%d_%H%M%S)
PORT=11501
QUICK=0; SKIP=","
while [ $# -gt 0 ]; do
    case "$1" in
        --quick) QUICK=1 ;;
        --version) VERSION=$2; shift ;;
        --map-root) MAP_ROOT=$2; shift ;;
        --out) OUT=$2; shift ;;
        --port) PORT=$2; shift ;;
        --skip) SKIP=",$2,"; shift ;;
        -h|--help) sed -n '2,/^set -uo/{/^set -uo/!p}' "$0"; exit 0 ;;
        *) echo "unknown argument $1"; exit 2 ;;
    esac; shift
done
[ -n "$VERSION" ] || VERSION=$(cat "$MAP_ROOT/LATEST")
mkdir -p "$OUT"
export MAX_CPUS=${MAX_CPUS:-4} MAX_RAM_GB=${MAX_RAM_GB:-8}
eval "$(python3 "$REPO/nav_bringup/tools/resguard.py" shell)"
POLICY=$(res_policy) || { echo "could not apply the resource policy"; exit 2; }
SIM_RATE=${SIM_RATE:-0.5}; SHADOW_RATE=${SHADOW_RATE:-0.25}
FUZZ_JOBS=$(( ${FUZZ_JOBS:-$MAX_CPUS} < MAX_CPUS ? ${FUZZ_JOBS:-$MAX_CPUS} : MAX_CPUS ))
VENV38=$NAV_PY38_ENV
ROBOSTACK=$NAV_ROBOSTACK_ENV
NAVWS=$NAV_DEV_WS/devel/setup.bash
PKGS="wheel_odom_fix lidar_localization map_session_logger umh_map_builder nav_bringup nav_gui nav_blackbox"
declare -A RES; declare -A NOTE; ORDER=()
step() {   # step <name> <note> <command...>: runs it, logs to OUT/<name>.log
    local name=$1 note=$2; shift 2
    ORDER+=("$name")
    if [[ "$SKIP" == *",$name,"* ]]; then RES[$name]=SKIP; NOTE[$name]="--skip"; return; fi
    local t0; t0=$(date +%s)
    echo "== $name: $note"
    res_guard "$name" "$OUT/resources.tsv" "$OUT/resources_$name.json" "$@" > "$OUT/$name.log" 2>&1
    case $? in 0) RES[$name]=PASS ;; 75) RES[$name]=INCONC ;; 86) RES[$name]=ABORT ;; *) RES[$name]=FAIL ;; esac
    NOTE[$name]="$note, $(( $(date +%s) - t0 )) s, $(python3 -c "import json, sys; d = json.load(open(sys.argv[1]))
print('%.1f cores mean / %.1f peak, %.1f GB RSS' % (d['mean_cores'], d['peak_cores'], d['peak_rss_gb']))" \
        "$OUT/resources_$name.json" 2>/dev/null)"
    echo "   ${RES[$name]} (${NOTE[$name]}; log $OUT/$name.log)"
    tail -n 4 "$OUT/$name.log" | sed 's/^/   | /'
}
skip() { ORDER+=("$1"); RES[$1]=SKIP; NOTE[$1]=$2; }

units() {   # units <env script> <label> <packages>
    local envs=$1 label=$2; shift 2
    local bad=0
    for p in "$@"; do
        ( set +u; source "$envs" >/dev/null 2>&1; cd "$REPO" && OMP_NUM_THREADS=1 python -m unittest discover \
            -s "$p/test" ) > "$OUT/${label}_$p.txt" 2>&1
        r=$?; echo "$p: $(grep -E '^Ran |^OK|^FAILED' "$OUT/${label}_$p.txt" | tr '\n' ' ') -> exit $r"
        [ $r -eq 0 ] || bad=$((bad + 1))
    done
    return $bad
}
fuzz() {
    ( set +u; source "$VENV38" >/dev/null 2>&1; cd "$REPO" && OMP_NUM_THREADS=1 python \
        nav_bringup/test/mission_fuzz.py --seeds "0:$1" --jobs "$FUZZ_JOBS" --out "$OUT/fuzz.json" \
        --known nav_bringup/test/mission_fuzz_regressions.json )
}
mapcheck() {
    ( set +u; source "$VENV38" >/dev/null 2>&1; cd "$REPO" && python nav_bringup/tools/map_check.py \
        --map-root "$MAP_ROOT" --version "$VERSION" --out "$OUT/map_check" )
}
sim() {
    ( set +u; source "$ROBOSTACK" >/dev/null 2>&1; source "$NAVWS"; cd "$REPO" && OMP_NUM_THREADS=1 python \
        nav_bringup/tools/sim_campaign.py campaign "$OUT/sim" --n 4 --seed0 100 --max-budget-s 450 --rate "$SIM_RATE" \
        --port "$PORT" \
        --map-version "$VERSION" --map-root "$MAP_ROOT"; rc=$?; cat "$OUT/sim/summary.md"; exit $rc )
}
shadow() {
    # shadow_eval.sh hard-codes its master port (11451): a copy on our port
    local bags=${NAV_BAGS_ROOT:?set NAV_BAGS_ROOT in dev/local.env}/slam_2026-11-30_18h44m
    sed "s/11451/$PORT/g; s#NT=\$(rospack find nav_bringup)/tools#NT=$REPO/nav_bringup/tools#" \
        "$REPO/nav_bringup/tools/shadow_eval.sh" > "$OUT/shadow_eval_port.sh"
    chmod +x "$OUT/shadow_eval_port.sh"
    MAP_ROOT=$MAP_ROOT MAP_VERSION=$VERSION PLACEDB=$MAP_ROOT/cache/lidar_localization/${VERSION}_placedb.npz \
        flock "$NAV_HEAVY_IO_LOCK" \
        "$OUT/shadow_eval_port.sh" "$bags" "$OUT/shadow" husky_a200_2026-11-30_18h44m_fastlio "$SHADOW_RATE" 460 150 \
        || return 1
    # CPU starvation of the replay, from the recorded output (latencies in simulated time = the bag clock)
    ( set +u; source "$ROBOSTACK" >/dev/null 2>&1; python - "$OUT/shadow/shadow_out.bag" <<'PYEOF'
import json, re, sys
import numpy as np
import rosbag
lat, n = {}, {}
for topic, m, t in rosbag.Bag(sys.argv[1]).read_messages(
        topics=["/odometry/wheel_fixed", "/localization/pose", "/nav/live_traversability/grid"]):
    n[topic] = n.get(topic, 0) + 1
    lat.setdefault(topic, []).append((m.header.stamp.to_sec(), t.to_sec() - m.header.stamp.to_sec()))
def p95(topic, skip=0.0):
    q = sorted(lat.get(topic, []))
    v = [l for s, l in q if s >= q[0][0] + skip] if q else []
    return round(float(np.percentile(v, 95)), 3) if v else None
m = {"wheel_odom_latency_p95_s": p95("/odometry/wheel_fixed"),
     "pose_latency_p95_s": p95("/localization/pose", 20.0),        # after the first 20 s (initial lock)
     "live_grid_hz": round(n.get("/nav/live_traversability/grid", 0) / 150.0, 2)}
# the bag's IMU / odometry are continuous: a gap the localization's guard reports during the replay (after the start-up
# burst of the first 15 s) means the replay pipeline was starved (decoder, FAST-LIO or the localization node itself)
t_play = min(s for s, _ in lat.get("/odometry/wheel_fixed", [(0.0, 0.0)]))
log = open(sys.argv[1].replace("shadow_out.bag", "localization.log"), errors="replace").read()
gaps = [(round(float(t) - t_play, 1), r) for t, r in re.findall(r"\[(\d+\.\d+)\] odometry_failure: ((?:imu_gap|odometry gap)[^\n]*)", log)]
m["input_gaps"] = [g for g in gaps if g[0] > 15.0]
m["input_gaps_startup"] = [g for g in gaps if g[0] <= 15.0]
why = []
if m["input_gaps"]:
    why.append("%d IMU / odometry gaps reported by the localization during the replay" % len(m["input_gaps"]))
if m["wheel_odom_latency_p95_s"] is None or m["wheel_odom_latency_p95_s"] > 0.1:
    why.append("wheel odometry latency p95 %s s > 0.1" % m["wheel_odom_latency_p95_s"])
if m["live_grid_hz"] < 1.2:
    why.append("live grid %.1f Hz < 1.2" % m["live_grid_hz"])
if m["pose_latency_p95_s"] is not None and m["pose_latency_p95_s"] > 0.5:
    why.append("localization pose latency p95 %.2f s > 0.5 (TF tolerance)" % m["pose_latency_p95_s"])
m["starved"] = "; ".join(why)
json.dump(m, open(sys.argv[1].replace("shadow_out.bag", "starvation.json"), "w"), indent=1)
print("starvation metrics: %s" % json.dumps(m))
sys.exit(75 if why else 0)
PYEOF
    ); local starved=$?
    ( set +u; source "$VENV38" >/dev/null 2>&1; cd "$REPO" && python nav_bringup/tools/eval_shadow.py "$OUT/shadow" \
        --map-root "$MAP_ROOT" --version "$VERSION" --out "$OUT/shadow/shadow_summary.json" > "$OUT/shadow_eval.txt" 2>&1 ) \
        || { echo "eval_shadow.py failed"; return 1; }
    python3 - "$OUT/shadow/shadow_summary.json" "$OUT/shadow" <<'PYEOF'
import glob, json, sys
d = json.load(open(sys.argv[1]))
loc = d.get("localization_status_frac") or {}
ev = d.get("route_manager_events") or {}
wb = d.get("would_block") or {}
plans = d.get("plans") or {}
follow = (d.get("commands") or {}).get("following_frac") or 0.0
checks = [
    ("localization OK >= 50 % of the time", (loc.get("OK") or 0.0) >= 0.5, loc),
    # a clean run (following the route, never blocked) has no events: FOLLOWING counts as driving
    ("route manager followed the route >= 50 % of the time or reported why not (events)",
     follow >= 0.5 or sum(ev.values()) > 0, dict(ev, following_frac=follow)),
    ("route plans requested and planned", (plans.get("ok") or 0) >= 1, {k: plans.get(k) for k in ("n", "ok", "failures")}),
    ("would-block (core) <= 10 % of the moving updates", wb.get("moving", 0) > 0 and wb.get("block_core", 0) <= 0.10 * wb["moving"],
     {k: wb.get(k) for k in ("moving", "block_core")}),
]
logs = "".join(open(f, errors="replace").read() for f in glob.glob(sys.argv[2] + "/*.log"))
tb = [b for b in logs.split("Traceback (most recent call last)")[1:] if "ROSInterruptException" not in b[:3000]]
checks.append(("no Python traceback in the node logs (shutdown interrupts ignored)", not tb, "%d" % len(tb)))
bad = 0
for name, ok, info in checks:
    print("%s  %s  %s" % ("ok  " if ok else "FAIL", name, info))
    bad += not ok
sys.exit(bad)
PYEOF
    local rc=$?
    if [ $starved -eq 75 ]; then
        echo "INCONCLUSIVE: the replay was starved of CPU (see the starvation metrics): re-run later or with a lower SHADOW_RATE"
        return 75
    fi
    [ $starved -eq 0 ] || return 1
    return $rc
}

echo "husky_navigation pre-deploy check $(date -Is): map $MAP_ROOT/$VERSION, out $OUT$([ $QUICK = 1 ] && echo ', quick')"
echo "$POLICY"
step unit38 "unit + property tests, Python 3.8" units "$VENV38" py38 $PKGS
step unit312 "unit tests, RoboStack Python 3.12" units "$ROBOSTACK" py312 wheel_odom_fix lidar_localization \
    map_session_logger nav_bringup nav_gui nav_blackbox
if [ $QUICK = 1 ]; then step fuzz "mission property tests, 60 seeds, $FUZZ_JOBS jobs" fuzz 60
else step fuzz "mission property tests, 400 seeds, $FUZZ_JOBS jobs" fuzz 400; fi
step map "map checks of $VERSION" mapcheck
if [ $QUICK = 1 ]; then skip sim "--quick"; skip shadow "--quick"
else
    step sim "simulation campaign, 4 routes at ${SIM_RATE}x (ROS $PORT)" sim
    step shadow "shadow replay of 150 s of the night bag at ${SHADOW_RATE}x (ROS $PORT)" shadow
fi
echo
echo "| step | result | |"
echo "|---|---|---|"
fails=0
inconc=0
for s in "${ORDER[@]}"; do echo "| $s | ${RES[$s]} | ${NOTE[$s]} |"
    case "${RES[$s]}" in FAIL|ABORT) fails=$((fails + 1)) ;; INCONC) inconc=$((inconc + 1)) ;; esac; done
python3 - "$OUT" "$VERSION" "$fails" "$POLICY" "$REPO/nav_bringup/tools/resguard.py" \
    $(for s in "${ORDER[@]}"; do echo "$s=${RES[$s]}"; done) <<'PYEOF'
import json, os, subprocess, sys
out, version, fails, policy, guard = sys.argv[1:6]
steps = dict(a.split("=", 1) for a in sys.argv[6:])
res = {}
for s in steps:
    p = os.path.join(out, "resources_%s.json" % s)
    if os.path.exists(p):
        res[s] = {k: v for k, v in json.load(open(p)).items() if k in ("wall_s", "mean_cores", "peak_cores",
                                                                     "peak_rss_gb", "cpu_core_h", "aborted")}
tsv = os.path.join(out, "resources.tsv")
total = json.loads(subprocess.check_output(["python3", guard, "summary", tsv])) if os.path.exists(tsv) else {}
json.dump({"out": out, "version": version, "fails": int(fails), "steps": steps, "policy": policy,
           "resources": {"total": total, "steps": res}}, open(os.path.join(out, "summary.json"), "w"), indent=1)
if total:
    print("resources: %.2f cores mean, %.2f peak, %.2f GB RSS peak, %.2f core-h (mean load average %.1f) -> %s" % (
        total["mean_cores"], total["peak_cores"], total["peak_rss_gb"], total["cpu_core_h"], total["mean_load1"], tsv))
PYEOF
echo "$fails step(s) failed or aborted$([ $inconc -gt 0 ] && echo ", $inconc NOT VERIFIED (INCONC: starved of CPU, re-run later)") -> $OUT/summary.json"
exit $fails
