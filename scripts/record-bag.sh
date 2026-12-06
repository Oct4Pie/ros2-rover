#!/usr/bin/env bash
set -euo pipefail
destination=${1:-bags/rover-$(date -u +%Y%m%dT%H%M%SZ)}
mkdir -p "$(dirname "$destination")"
exec ros2 bag record --storage mcap --use-sim-time \
  --qos-profile-overrides-path src/rover_bringup/config/bag-qos.yaml \
  --output "$destination" --topics \
  /clock /tf /tf_static /robot_description /map /scan /wheel/odom /imu/data \
  /odom /baseline/odom /sim/ground_truth /cmd_vel /metrics /plan /diagnostics
