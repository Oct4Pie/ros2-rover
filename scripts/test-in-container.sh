#!/usr/bin/env bash
set -euo pipefail
interface=${ROVER_CAN_INTERFACE:-rovercan0}
if ! ip link show "$interface" >/dev/null 2>&1; then
  ip link add dev "$interface" type vcan
fi
ip link set dev "$interface" up
export ROVER_RESULTS_DIR=/ws/artifacts
mkdir -p "$ROVER_RESULTS_DIR"
rm -f "$ROVER_RESULTS_DIR/navigation.json" "$ROVER_RESULTS_DIR/vcan.json"
test_status=0
xvfb-run -a -s '-screen 0 1280x720x24' colcon test --base-paths src --merge-install \
  --return-code-on-test-failure --event-handlers console_direct+ || test_status=$?
colcon test-result --verbose || test_status=$?
exit "$test_status"
