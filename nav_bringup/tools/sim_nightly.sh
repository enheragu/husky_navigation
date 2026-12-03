#!/bin/bash
# DEV: nightly soak of the navigation stack on the PC (cron-ready, crontab line below), under the resource policy of
# nav_bringup/tools/resguard.py: nice 19, ionice best-effort 7, pinned to MAX_CPUS CPUs (default 4), parallel jobs
# <= MAX_CPUS, process tree sampled every 10 s (resources.tsv) and stopped above MAX_RAM_GB (default 8). New seeds
# every night, two phases:
#   1. closed-loop simulation campaign: tools/sim_campaign.py, SIM_N random routes (default 12) from day * 100 on
#      the LATEST map version, at SIM_RATE x (default 0.5) on ROS_PORT (default 11501), with the black box
#      (nav_blackbox) in the stack; no run starts after SIM_DEADLINE (default 03:30). Wall time per run ~0.6 x its
#      time budget (simulated s) / SIM_RATE + 20 s (v0005: ~14 min at 0.5x, using ~0.4 of the 4 cores). Runs starved
#      of CPU are INCONC (not valid, not failing).
#   2. mission property tests: nav_bringup/test/mission_fuzz.py, FUZZ_N seeds (default 1500) from day * 10000 in
#      chunks of 250 seeds, MAX_CPUS jobs (~1000-1400 seeds/h on the loaded PC); no chunk starts if it would end
#      after DEADLINE (default 04:55; the last chunk's duration as the estimate)
# Results in $ROOT/<YYYYmmdd>/: sim/summary.md (+ failing runs with their bags and incidents), fuzz.json / fuzz_*.log,
# resources.tsv + resources_<phase>.json; one line per night appended to $ROOT/history.tsv (header on creation).
# Open known issues of nav_bringup/test/mission_fuzz_regressions.json are reported as known, not as failures.
# Night folders older than KEEP_DAYS (default 30) are deleted from $ROOT.
# Exit code: 0 all clean, 1 something failed (or a phase was stopped by the RAM cap), 2 not run (master busy),
# 75 no failure but some simulation runs INCONC.
#
# crontab -e (user arvc): every night at 00:30 (sim until ~03:15, fuzz until ~04:45, 04:55 at the latest; the 02:00
# backup adds ~7 min of IO to another disk), skipped if the dev data disk is not mounted or the previous night still
# runs (<out> = $NAV_DEV_OUT/nightly, paths written out in the crontab):
#   30 0 * * * mountpoint -q <dev data disk> && mkdir -p <out> && flock -n <out>/.lock <repo>/nav_bringup/tools/sim_nightly.sh >> <out>/cron.log 2>&1
set -uo pipefail
REPO=$(cd "$(dirname "$0")/../.." && pwd)
[ -n "${NAV_DEV_ENV:-}" ] || . "$REPO/dev/dev_env.sh" || exit 1   # NAV_* paths (dev/dev_env.sh)
ROOT=${ROOT:-$NAV_DEV_OUT/nightly}
FUZZ_N=${FUZZ_N:-1500}; SIM_N=${SIM_N:-12}; SIM_RATE=${SIM_RATE:-0.5}; ROS_PORT=${ROS_PORT:-11501}; KEEP_DAYS=${KEEP_DAYS:-30}
SIM_DEADLINE=${SIM_DEADLINE:-03:30}; DEADLINE=${DEADLINE:-04:55}; CHUNK=250
export MAX_CPUS=${MAX_CPUS:-4} MAX_RAM_GB=${MAX_RAM_GB:-8}
MAP_VERSION=${MAP_VERSION:-$(cat "$NAV_MAP_ROOT/LATEST")}
DAY=$(( ( $(date +%s) - $(date -d 2026-01-01 +%s) ) / 86400 ))
OUT=$ROOT/$(date +%Y%m%d); mkdir -p "$OUT"
eval "$(python3 "$REPO/nav_bringup/tools/resguard.py" shell)"
echo "$(date -Is) nightly: day $DAY, sim $SIM_N routes from $((DAY * 100)) at ${SIM_RATE}x until $SIM_DEADLINE, fuzz" \
     "$FUZZ_N seeds from $((DAY * 10000)) until $DEADLINE, on $MAP_VERSION; $(res_policy)"
until_epoch() { python3 -c "import sys, time; h, m = map(int, sys.argv[1].split(':')); n = time.localtime()
t = time.mktime((n.tm_year, n.tm_mon, n.tm_mday, h, m, 0, 0, 0, -1)); print(int(t + 86400 if t < time.time() - 43200 else t))" "$1"; }
END=$(until_epoch "$DEADLINE")

sim_phase() {
    set +u; source "$NAV_ROBOSTACK_ENV" >/dev/null 2>&1
    source "$NAV_DEV_WS/devel/setup.bash"; cd "$REPO"
    export ROS_MASTER_URI=http://localhost:$ROS_PORT
    if rosparam list >/dev/null 2>&1; then echo "a ROS master answers on $ROS_PORT: no simulation tonight"; exit 2; fi
    OMP_NUM_THREADS=1 python nav_bringup/tools/sim_campaign.py campaign "$OUT/sim" --n "$SIM_N" --seed0 $((DAY * 100)) \
        --rate "$SIM_RATE" --port "$ROS_PORT" --map-version "$MAP_VERSION" --blackbox --deadline "$(until_epoch "$SIM_DEADLINE")"
}
fuzz_phase() {   # chunks of CHUNK seeds until FUZZ_N or the deadline (minus the last chunk's duration)
    set +u; source "$NAV_PY38_ENV" >/dev/null 2>&1; cd "$REPO"
    local a=$((DAY * 10000)) b k=0 t0 last=0 rc=0
    rm -f "$OUT"/fuzz_*.json "$OUT"/fuzz_*.log
    while [ $k -lt "$FUZZ_N" ]; do
        [ $(( $(date +%s) + last )) -lt "$END" ] || { echo "deadline: $k of $FUZZ_N seeds run"; break; }
        b=$(( k + CHUNK < FUZZ_N ? k + CHUNK : FUZZ_N )); t0=$(date +%s)
        OMP_NUM_THREADS=1 python nav_bringup/test/mission_fuzz.py --seeds "$((a + k)):$((a + b))" --jobs "$MAX_CPUS" \
            --out "$OUT/fuzz_$k.json" --known nav_bringup/test/mission_fuzz_regressions.json > "$OUT/fuzz_$k.log" 2>&1 || rc=1
        tail -n 1 "$OUT/fuzz_$k.log"
        last=$(( $(date +%s) - t0 )); k=$b
    done
    python3 - "$OUT" <<'PYEOF'
import glob, json, os, sys
parts = [json.load(open(p)) for p in sorted(glob.glob(os.path.join(sys.argv[1], "fuzz_*.json")))]
out = {"seeds": sum(p["seeds"] for p in parts), "failing": [s for p in parts for s in p["failing"]],
       "known_only": [s for p in parts for s in p["known_only"]], "wall_s": round(sum(p["wall_s"] for p in parts), 1),
       "violations": [v for p in parts for v in p["violations"]]}
json.dump(out, open(os.path.join(sys.argv[1], "fuzz.json"), "w"), indent=1)
print("fuzz: %d seeds, %d failing %s, %d known only" % (out["seeds"], len(out["failing"]), out["failing"][:20],
                                                       len(out["known_only"])))
PYEOF
    return $rc
}

res_guard sim "$OUT/resources.tsv" "$OUT/resources_sim.json" sim_phase > "$OUT/sim.log" 2>&1
SM=$?
res_guard fuzz "$OUT/resources.tsv" "$OUT/resources_fuzz.json" fuzz_phase > "$OUT/fuzz.log" 2>&1
FZ=$?
row=$(python3 - "$OUT" "$REPO/nav_bringup/tools/resguard.py" <<'PYEOF'
import json, os, subprocess, sys
out = sys.argv[1]
def load(p):
    try:
        return json.load(open(os.path.join(out, p)))
    except (IOError, ValueError):
        return {}
f = load("fuzz.json")
s = load("sim/summary.json").get("summary", {})
r = json.loads(subprocess.check_output(["python3", sys.argv[2], "summary", os.path.join(out, "resources.tsv")]))
q = lambda k, d=s: len(d[k]) if k in d else "?"
print("\t".join(str(x) for x in (f.get("seeds", "?"), q("failing", f), s.get("runs", "?"), q("failing"), q("warn"),
                                 q("inconc"), r["mean_cores"], r["peak_cores"], r["peak_rss_gb"], r["mean_load1"],
                                 round(r["sampled_s"] / 3600.0, 2))))
PYEOF
)
[ -f "$ROOT/history.tsv" ] || printf 'date\tmap\tfuzz_seeds\tfuzz_failing\tsim_runs\tsim_failing\tsim_warn\tsim_inconc\tmean_cores\tpeak_cores\tpeak_rss_gb\tmean_load1\thours\n' > "$ROOT/history.tsv"
printf '%s\t%s\t%s\n' "$(date +%F)" "$MAP_VERSION" "$row" >> "$ROOT/history.tsv"
find "$ROOT" -mindepth 1 -maxdepth 1 -type d -name '20[0-9][0-9][01][0-9][0-3][0-9]' -mtime +"$KEEP_DAYS" -exec rm -rf {} +
echo "$(date -Is) done: sim exit $SM, fuzz exit $FZ -> $OUT"
paste <(head -1 "$ROOT/history.tsv" | tr '\t' '\n') <(tail -1 "$ROOT/history.tsv" | tr '\t' '\n') | sed 's/^/   /'
[ $SM -eq 2 ] && exit 2
if [ $FZ -ne 0 ] || { [ $SM -ne 0 ] && [ $SM -ne 75 ]; }; then exit 1; fi
[ $SM -eq 75 ] && exit 75
exit 0
