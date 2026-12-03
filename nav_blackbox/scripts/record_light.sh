#!/bin/bash
# The black box's continuous light bag: rosbag record of the given topics into <root>/light, split every <split_s> s,
# LZ4 chunks (blackbox_node caps the folder's size, oldest files first). Started by launch/blackbox.launch.
#   record_light.sh <root> <split_s> <topic> ...
ROOT=$1; SPLIT=$2; shift 2
mkdir -p "$ROOT/light" || exit 1
exec rosbag record --split --duration="$SPLIT" --lz4 --buffsize 64 -o "$ROOT/light/nav" "$@" __name:=blackbox_light_rec
