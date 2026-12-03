#!/usr/bin/env bash
# Pushes the husky_navigation robot packages, the pinned FAST-LIO source, the Python wheels and a map version from this
# PC to the Husky (resumable rsync over ssh; re-run to resume or to update). It installs nothing: afterwards, on the
# robot, run  /media/administrator/data/nav_ws/src/husky_navigation/deploy/install_robot.sh
#
#   [ROBOT=<ip>] deploy/push_to_robot.sh [--map vNNNN|LATEST|none] [--dry-run] [--local DIR]
#   [ROBOT=<ip>] deploy/push_to_robot.sh --annotations [--dry-run]     only sync the map's marked points (below)
#
#   ROBOT        default the wired lab IP 10.1.85.107 (WiFi Husky5G: ROBOT=192.168.88.234); user RUSER=administrator
#   --map        map version of MAP_ROOT_PC to copy (default LATEST): the version folder (tiles, products, graph),
#                the descriptor / place-database cache; the robot's LATEST moves to it only if it is newer
#   --dry-run    show what would be copied, change nothing (on either side)
#   --local DIR  test: push into DIR/<robot paths> on this PC instead of the robot (no ssh)
#   --annotations  only the annotations sync: MAP_ROOT/annotations/pois.json (points marked in the GUIs, shared by
#                every map version) merged both ways by id, the newest edit winning (deleted points are tombstones);
#                the final merge runs on the robot, so a point marked there meanwhile is kept. Also done by every
#                push with a map. A map push never copies annotations/ (newer robot-side points are never overwritten).
#                The GUI's reference routes (annotations/reference_routes/*.geojson, drawn only) are copied both ways,
#                new or newer files only (rsync --update; nothing deleted: remove a route on both sides).
#
# What goes where on the robot (paths of deploy/install_robot.sh):
#   NAV_WS/src/husky_navigation/  wheel_odom_fix lidar_localization map_session_logger umh_map_builder nav_bringup
#                                 nav_gui nav_blackbox deploy docs (mirror: anything else there is deleted, e.g. a stray
#                                 dev package)
#   NAV_WS/vendor/FAST_LIO_7cc4175/  the files of deploy/fastlio/SHA256SUMS from FASTLIO_SRC (verified first)
#   NAV_WS/wheels/               deploy/requirements-robot.txt + pip, downloaded here into DEPLOY_CACHE when missing
#   NAV_WS/wheels_gui/           deploy/requirements-gui.txt (Flask stack of the GUI, the robot's versions; fallback only)
#   MAP_ROOT/<version>/, MAP_ROOT/cache/   the map; the place database is built here first if missing
# Never pushed: husky_nav_replay, dev/ (the ouster_ros messages stub would shadow the robot's driver).
set -uo pipefail
REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
ROBOT=${ROBOT:-10.1.85.107}
RUSER=${RUSER:-administrator}
NAV_WS_R=/media/administrator/data/nav_ws
MAP_ROOT_R=/media/administrator/data/maps/umh
[ -n "${NAV_DEV_ENV:-}" ] || . "$(dirname "$(readlink -f "$0")")/../dev/dev_env.sh" || exit 1   # NAV_* paths of this PC
MAP_ROOT_PC=${MAP_ROOT_PC:-$NAV_MAP_ROOT}
DEPLOY_CACHE=${DEPLOY_CACHE:-$NAV_DEPLOY_CACHE}
FASTLIO_SRC=${FASTLIO_SRC:-$NAV_FASTLIO_SRC}
PC_PY=${PC_PY:-$NAV_PY38}     # Python 3.8 with pip 24 (place db, wheels)
PKGS="wheel_odom_fix lidar_localization map_session_logger umh_map_builder nav_bringup nav_gui nav_blackbox deploy docs"
SSH="ssh -o BatchMode=yes -o ServerAliveInterval=15 -o ConnectTimeout=10"

MAP=LATEST; DRY=0; LOCAL=""; ANN_ONLY=0
ROBOT_PY=${ROBOT_PY:-python3}                     # the robot's Python 3.8 (numpy) for the annotations merge
while [ $# -gt 0 ]; do
    case "$1" in
        --map) MAP=$2; shift ;;
        --dry-run) DRY=1 ;;
        --local) LOCAL=$(readlink -m "$2"); shift ;;
        --annotations) ANN_ONLY=1 ;;
        -h|--help) sed -n '2,26p' "$0"; exit 0 ;;
        *) echo "unknown argument $1"; exit 2 ;;
    esac; shift
done
if [ -n "$LOCAL" ]; then NAV_WS_R=$LOCAL$NAV_WS_R; MAP_ROOT_R=$LOCAL$MAP_ROOT_R; fi
dest()   { if [ -n "$LOCAL" ]; then echo "$1"; else echo "$RUSER@$ROBOT:$1"; fi; }
remote() { if [ -n "$LOCAL" ]; then bash -c "$1"; else $SSH "$RUSER@$ROBOT" "$1"; fi; }
RSYNC=(rsync -a --partial -h -e "$SSH")
[ "$DRY" = 1 ] && RSYNC+=(--dry-run --itemize-changes) || RSYNC+=(--info=stats1)
fail() { echo "ERROR: $*"; exit 1; }
step() { echo; echo "== $*"; }

# Map annotations (GUI marked points): merge PC <-> robot by id (umh_map_builder.annotations merge), newest edit wins
sync_annotations() {
    step "annotations: $MAP_ROOT_PC/annotations <-> $MAP_ROOT_R/annotations (merge by id, newest edit wins)"
    local pc=$MAP_ROOT_PC/annotations/pois.json ra=$MAP_ROOT_R/annotations t
    t=$(mktemp -d)
    local empty='{"format": "umh_annotations/1", "pois": []}'
    if remote "test -f '$ra/pois.json'"; then
        rsync -a -e "$SSH" "$(dest "$ra/pois.json")" "$t/robot.json" || fail "cannot read $ra/pois.json"
    else echo "$empty" > "$t/robot.json"; fi
    if [ -f "$pc" ]; then cp "$pc" "$t/pc.json"; else echo "$empty" > "$t/pc.json"; fi
    PYTHONPATH=$REPO/umh_map_builder/src "$PC_PY" -m umh_map_builder.annotations merge "$t/pc.json" "$t/robot.json" \
        --out "$t/merged.json" || fail "annotations merge failed"
    if [ "$DRY" = 1 ]; then echo "dry run: PC and robot copies not changed"; rm -rf "$t"; return 0; fi
    remote "mkdir -p '$ra'" || fail "cannot create $ra"
    rsync -a -e "$SSH" "$t/merged.json" "$(dest "$ra/pois.json.incoming")" || fail "cannot send the merged annotations"
    # last merge on the robot (a point marked there since the read above is kept), then the result back to the PC
    local rpkg=$NAV_WS_R/src/husky_navigation/umh_map_builder/src
    remote "cd '$ra' && if [ -f pois.json ]; then PYTHONPATH='$rpkg' $ROBOT_PY -m umh_map_builder.annotations merge \
            pois.json pois.json.incoming --out pois.json && rm pois.json.incoming; else mv pois.json.incoming pois.json; fi" \
        || fail "annotations merge on the robot failed"
    mkdir -p "$(dirname "$pc")"
    [ -f "$pc" ] && cp -p "$pc" "$pc.bak"
    rsync -a -e "$SSH" "$(dest "$ra/pois.json")" "$pc.tmp" && mv "$pc.tmp" "$pc" || fail "cannot copy the annotations back"
    echo "annotations synced: $pc (previous copy: pois.json.bak)"
    rm -rf "$t"
    # reference routes (GeoJSON lines drawn by the GUI, never planned): new / newer files both ways, nothing deleted
    local rr=$MAP_ROOT_PC/annotations/reference_routes
    mkdir -p "$rr"
    remote "mkdir -p '$ra/reference_routes'" || fail "cannot create $ra/reference_routes"
    rsync -au --include='*.geojson' --include='*.json' --exclude='*' -e "$SSH" "$rr/" "$(dest "$ra/reference_routes/")" \
        || fail "cannot send the reference routes"
    rsync -au --include='*.geojson' --include='*.json' --exclude='*' -e "$SSH" "$(dest "$ra/reference_routes/")" "$rr/" \
        || fail "cannot copy the reference routes back"
    echo "reference routes synced: $rr ($(ls "$rr" | grep -c json) files)"
}

if [ "$ANN_ONLY" = 1 ]; then
    [ -z "$LOCAL" ] && { remote "hostname" || fail "no ssh to $RUSER@$ROBOT"; }
    sync_annotations
    exit 0
fi

step "checks on this PC"
for p in $PKGS; do [ -d "$REPO/$p" ] || fail "$REPO/$p missing"; done
for p in $PKGS; do
    if find "$REPO/$p" -name package.xml -exec grep -lE '<name>(husky_nav_replay|ouster_ros)</name>' {} + | grep -q .; then
        fail "a dev-only package is inside $p"; fi
done
(cd "$FASTLIO_SRC" 2>/dev/null && sha256sum -c --quiet --strict "$REPO/deploy/fastlio/SHA256SUMS") \
    || fail "FASTLIO_SRC=$FASTLIO_SRC is not the pinned FAST-LIO (deploy/fastlio/SHA256SUMS)"
echo "FAST-LIO source verified: $FASTLIO_SRC"
W=$DEPLOY_CACHE/wheels; mkdir -p "$W"
need=""
for n in $(sed -n 's/^\([A-Za-z0-9_.-]*\)==\([^ #]*\).*/\1-\2/p' "$REPO/deploy/requirements-robot.txt") pip-24.0; do
    ls "$W/$(echo "${n%%-[0-9]*}" | tr - _)-${n##*-}"-*.whl >/dev/null 2>&1 || need="$need $n"
done
if [ -n "$need" ]; then
    echo "downloading wheels:$need"
    "$PC_PY" -m pip download --no-deps --only-binary=:all: --platform manylinux2014_x86_64 --python-version 38 \
        --implementation cp --abi cp38 -d "$W" -r "$REPO/deploy/requirements-robot.txt" pip==24.0 \
        || fail "pip download failed (network?)"
fi
echo "wheels: $(ls "$W" | tr '\n' ' ')"
WG=$DEPLOY_CACHE/wheels_gui; mkdir -p "$WG"
need=""
for n in $(sed -n 's/^\([A-Za-z0-9_.-]*\)==\([^ #]*\).*/\1-\2/p' "$REPO/deploy/requirements-gui.txt"); do
    ls "$WG/"* 2>/dev/null | grep -qi "/$(echo "${n%%-[0-9]*}" | tr - _)-${n##*-}-" || need="$need $n"
done
if [ -n "$need" ]; then
    echo "downloading GUI wheels:$need"
    "$PC_PY" -m pip download --no-deps --only-binary=:all: --platform manylinux2014_x86_64 --python-version 38 \
        --implementation cp --abi cp38 -d "$WG" -r "$REPO/deploy/requirements-gui.txt" \
        || fail "pip download of the GUI wheels failed (network?)"
fi
echo "GUI wheels: $(ls "$WG"/*.whl | wc -l) files"
[ -f "$MAP_ROOT_PC/$(cat "$MAP_ROOT_PC/LATEST")/products/web/meta.json" ] \
    || echo "WARNING: the map has no products/web (the GUI has no background): umh_map_build.py products --web-only"
if [ "$MAP" != none ]; then
    [ "$MAP" = LATEST ] && MAP=$(cat "$MAP_ROOT_PC/LATEST")
    [ -f "$MAP_ROOT_PC/$MAP/products/path_graph/path_graph.yaml" ] \
        || fail "map $MAP_ROOT_PC/$MAP has no products (umh_map_build.py products $MAP)"
    DB=$MAP_ROOT_PC/cache/lidar_localization/${MAP}_placedb.npz
    if [ ! -f "$DB" ]; then
        [ "$DRY" = 1 ] && echo "would build the place database $DB" || {
            echo "building the place database $DB"
            mkdir -p "$(dirname "$DB")"
            nice -n 19 ionice -c3 "$PC_PY" "$REPO/lidar_localization/tools/build_place_db.py" --map-root "$MAP_ROOT_PC" \
                --version "$MAP" --out "$DB" || fail "place database not built"; }
    fi
    echo "map $MAP: $(du -sh "$MAP_ROOT_PC/$MAP" | cut -f1)"
fi

if [ -z "$LOCAL" ]; then
    step "robot $RUSER@$ROBOT"
    remote "hostname; df -h /media/administrator/data | tail -1" || fail "no ssh to $RUSER@$ROBOT (wired 10.1.85.107, WiFi ROBOT=192.168.88.234)"
fi
DIRS="$NAV_WS_R/src/husky_navigation $NAV_WS_R/vendor/FAST_LIO_7cc4175 $NAV_WS_R/wheels $NAV_WS_R/wheels_gui"
[ "$MAP" != none ] && DIRS="$DIRS $MAP_ROOT_R/cache"
if [ "$DRY" = 1 ]; then
    for d in $DIRS; do remote "test -d '$d'" || echo "would create $d (and copy everything into it)"; done
else remote "mkdir -p $DIRS" || fail "cannot create the robot folders"; fi
# push <folder that must exist on the robot> <rsync arguments>: in a dry run, a folder the robot does not have yet is
# reported (everything would be copied) instead of rsync failing on it
push() {
    local d=$1; shift
    if [ "$DRY" = 1 ] && ! remote "test -d '$d'"; then echo "(dry run: $d does not exist yet, all would be copied)"; return 0; fi
    "${RSYNC[@]}" "$@" || fail "rsync failed: ${*: -2}"
}

step "packages -> $NAV_WS_R/src/husky_navigation"
# bytecode is neither sent nor deleted there (a service running the nodes as root may own those __pycache__ folders)
FILTER=(--filter='P __pycache__/' --exclude=__pycache__/ --exclude='*.pyc')
for p in $PKGS; do FILTER+=(--include="/$p/***"); done
FILTER+=(--exclude='*')
push "$NAV_WS_R/src/husky_navigation" --delete --delete-excluded "${FILTER[@]}" "$REPO/" "$(dest "$NAV_WS_R/src/husky_navigation/")"
info="pushed $(date -Is) from $(hostname):$REPO, git $(git -C "$REPO" describe --always --dirty 2>/dev/null || echo 'no commit'), $(git -C "$REPO" status --porcelain 2>/dev/null | wc -l) uncommitted path(s)"
[ "$DRY" = 1 ] || remote "echo '$info' > '$NAV_WS_R/src/husky_navigation/PUSH_INFO'"

step "FAST-LIO source -> $NAV_WS_R/vendor/FAST_LIO_7cc4175"
push "$NAV_WS_R/vendor/FAST_LIO_7cc4175" --files-from=<(cut -c67- "$REPO/deploy/fastlio/SHA256SUMS") "$FASTLIO_SRC/" \
    "$(dest "$NAV_WS_R/vendor/FAST_LIO_7cc4175/")"

step "wheels -> $NAV_WS_R/wheels, $NAV_WS_R/wheels_gui"
push "$NAV_WS_R/wheels" "$W/" "$(dest "$NAV_WS_R/wheels/")"
push "$NAV_WS_R/wheels_gui" --exclude=cp312/ "$WG/" "$(dest "$NAV_WS_R/wheels_gui/")"

if [ "$MAP" != none ]; then
    step "map $MAP -> $MAP_ROOT_R/$MAP"
    # a version never changes once written: --delete inside it only removes partial leftovers; -H keeps hard links
    push "$MAP_ROOT_R" -H --delete "$MAP_ROOT_PC/$MAP" "$(dest "$MAP_ROOT_R/")"
    push "$MAP_ROOT_R/cache" "$MAP_ROOT_PC/cache/" "$(dest "$MAP_ROOT_R/cache/")"
    if [ "$DRY" = 0 ]; then
        remote "cd '$MAP_ROOT_R' && cur=\$(cat LATEST 2>/dev/null); if [ -z \"\$cur\" ] || [[ '$MAP' > \"\$cur\" ]]; then
                echo '$MAP' > LATEST.tmp && mv LATEST.tmp LATEST && echo 'robot LATEST: $MAP'; else echo \"robot LATEST stays \$cur\"; fi"
    fi
    sync_annotations
fi

echo
[ "$DRY" = 1 ] && { echo "dry run: nothing was changed"; exit 0; }
echo "Done. On the robot (as administrator):"
echo "  $NAV_WS_R/src/husky_navigation/deploy/install_robot.sh            (first time: --dry-run, then without)"
