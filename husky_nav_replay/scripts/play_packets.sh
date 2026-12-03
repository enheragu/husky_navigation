#!/bin/bash
# DEV ONLY. rosbag play --clock of the Ouster packet topics of a Husky bag folder (all split bags, in order).
# Usage: play_packets.sh <bag dir> [rate=1] [start s=0] [duration s, empty = all] [extra rosbag args...]
# -q and stdin from /dev/null: without a TTY rosbag play otherwise crawls (keyboard handling).
# --wait-for-subscribers: nothing is published before the replay node (and whoever else) subscribed.
# --queue 20000: rosbag's per-connection outgoing queue (default 100) DROPS packets whenever the subscriber's socket
#   backs up (slow/idle-priority node, bursts after disk stalls); 20000 packets ~ 31 s ~ 500 MB at most.
set -e
DIR=$1; RATE=${2:-1}; START=${3:-0}; DUR=$4; shift $(( $# < 4 ? $# : 4 ))
[ -d "$DIR" ] || { echo "usage: $0 <bag dir> [rate] [start] [duration]" >&2; exit 1; }
exec rosbag play --clock -q --wait-for-subscribers --queue 20000 -r "$RATE" -s "$START" ${DUR:+-u "$DUR"} "$@" "$DIR"/*.bag \
  --topics /ouster/lidar_packets /ouster/imu_packets < /dev/null
