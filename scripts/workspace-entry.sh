#!/usr/bin/env bash
set -euo pipefail
colcon build --base-paths src --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release
if [[ $1 == test ]]; then
  exec rover-entrypoint scripts/test-in-container.sh
fi
exec rover-entrypoint xvfb-run -a -s '-screen 0 1280x720x24' \
  ros2 launch rover_bringup sim.launch.py patrol:=true
