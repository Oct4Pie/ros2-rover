# Next steps

Physical CAN timing, braking distance, localization on real flooring and battery runtime are **not yet measured**. The local workflow ran on Docker ARM64. A GitHub-hosted workflow run, a Foxglove desktop import and a physical rover video are still pending.

## Build a bench rover

The brief's budget is approximately $300–600. Confirm current prices and motor stall current before selecting drivers, wiring and a battery.

| Part | Candidate or specification |
| --- | --- |
| Host | Raspberry Pi 5 with cooling, local storage and an adequately rated 5 V supply |
| Chassis | Two-wheel differential drive, one low-friction caster, two 12 V gearmotors with quadrature encoders and approximately 130 mm wheel diameter |
| Motor controller | STM32G474 Nucleo with a compatible CAN transceiver and a dual brushed-motor H-bridge sized above each motor's stall current |
| Host CAN | USB-CAN adapter supported by Linux SocketCAN, such as a gs_usb-compatible device |
| Lidar | Slamtec RPLIDAR A1 with its USB adapter |
| IMU | A ROS 2-compatible board or IMU driver that reports body-frame angular rate in rad/s with timestamps, such as an ICM-42688 module with an accompanying driver |
| Power and wiring | Fused 12 V motor supply with a physical emergency-stop cutoff, separate regulated logic supply, connectors, and twisted-pair CAN cable with termination at both ends |

The firmware must implement the [motor CAN contract](DESIGN.md#motor-can-contract) before the ROS bridge can control the H-bridge. Use the MCU's hardware encoder timers, local speed loops and an independent command heartbeat timer. Boot with motor outputs disabled. Disable the bridge drivers when commands stop arriving, the firmware detects a fault, or the emergency stop opens. Use measured wheel rates and a progressing counter in feedback. ST supplies a Classic CAN example for the STM32G474 Nucleo. [STM32Cube firmware examples](https://www.st.com/resource/en/application_note/dm00610467-stm32cube-firmware-examples-for-stm32g4-series-stmicroelectronics.pdf)

Wire battery positive through a fuse and the power-rated cutoff to the H-bridge supply. Route each H-bridge channel to one motor. Feed the Pi and MCU from regulated logic power. Connect encoder A/B signals to the MCU timers, using each encoder's specified voltage and level shifting when needed. Follow the motor driver and transceiver manuals for the signal return and ground reference, and keep motor current out of the logic returns.

Connect each CAN endpoint's CAN_H and CAN_L to the same twisted pair. Fit one 120 Ω termination at each physical end and check for roughly 60 Ω across CAN_H and CAN_L with power off. Connect the USB-CAN and lidar adapters to the Pi. Mount the IMU aligned with the URDF axes and measure the lidar and IMU offsets, wheel radius and loaded track before updating the description and bridge geometry. The simulator's axle origin has (x) forward, (y) left and (z) up.

## Bring up the Linux host and sensors

On the bench host, with ROS Jazzy and the Docker image installed, use the matching bitrate from the controller firmware. The example uses 500 kbit/s. Configure the link from a shell with network administration privileges and inspect feedback with the motor power cutoff open.

```sh
ip link set can0 down
ip link set can0 type can bitrate 500000
ip link set can0 up
ip -details -statistics link show can0
candump -L can0,201:7FF
```

For a native Jazzy workspace on the Pi, build the vendor lidar driver under this repository and use the actual USB port. Install the chosen IMU driver and configure it to publish `/imu/data` with frame `imu_link`. The hardware launch relies on that driver and on the controller firmware. [Slamtec A1 launch arguments](https://github.com/Slamtec/sllidar_ros2/blob/main/launch/sllidar_a1_launch.py)

```sh
git clone https://github.com/Slamtec/sllidar_ros2.git src/sllidar_ros2
source /opt/ros/jazzy/setup.bash
colcon build --merge-install
source install/setup.bash
ros2 launch sllidar_ros2 sllidar_a1_launch.py \
  serial_port:=/dev/ttyUSB0 frame_id:=laser_link
```

In another sourced shell, verify that the IMU and scan streams have the right axes and frames. Start the full hardware stack once the firmware and both sensors are running. Start with the wheels raised and use an independent emergency stop.

```sh
source install/setup.bash
ros2 topic echo /imu/data --once
ros2 topic echo /scan --once --field header
ros2 launch rover_bringup hardware.launch.py can_interface:=can0
```

The bridge can also be run by itself. From a second sourced shell, confirm that commanded forward speed makes both wheels rotate forward, then that command silence produces zero frames. Repeat with the CAN cable disconnected to test the MCU's own deadline.

```sh
source install/setup.bash
timeout --signal=INT 3s ros2 topic pub --rate 20 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.06}, angular: {z: 0.0}}'
ros2 topic echo /diagnostics --once
ros2 topic echo /wheel/odom --once
```

## Measure on the floor

Use a shallow, enclosed course and a spotter with the physical cutoff. Record before moving. Try straight motion and short turns before a full patrol. Measure stopping distance and the time between the last heartbeat and torque cutoff. Run the route with measured or externally tracked ground poses to score localization. Keep the motor CAN capture beside the bag and note surface, battery state, payload and controller firmware version. Film the route and write up the changes needed for caster drag, slip, encoder polarity, sensor timestamps and braking.

```sh
mkdir -p bags
candump -L can0 > bags/bench-can.log
```

Record ROS topics from another terminal while the stack is running.

```sh
ros2 bag record --storage mcap --output bags/bench-run --topics \
  /tf /tf_static /map /scan /wheel/odom /imu/data /odom /cmd_vel /diagnostics /metrics
```

After validating the wheel direction, emergency stop and speed limits, define conservative poses in `bags/bench-waypoints.yaml`. Then run the patrol and inspect the bag.

```sh
ros2 run rover_bringup patrol --waypoints bags/bench-waypoints.yaml
ros2 bag info bags/bench-run
```

## Repeat and extend the software measurements

- Run `make test` on another ARM64 Linux host and compare `artifacts/navigation.json` and `artifacts/vcan.json` across runs. Use the same test image and route for EKF tuning. Collect longer trajectories with different surfaces and gyro bias before choosing between the estimators.
- Record a demo with `make demo` and `make record`. In Foxglove, open the MCAP and use **Layouts → Import from file** with `tooling/foxglove.layout.json`. Confirm the map, scan and paths move in the expected frame and the three velocity series update.
- On an authorized GitHub repository with the workflow already present, use `gh workflow run verify.yml` and `gh run watch`. The same commands run locally as `make lint && make test`.

### Competing Nav2 clients

Preemption between independent clients is **not yet measured**. Start `make demo`
and wait for its first patrol to finish. Run the first command in one terminal.
When it prints that the goal was accepted, run the second in another terminal.
Record each goal's final status and verify the chassis follows the final accepted goal.

```sh
docker exec ros2-rover-demo rover-entrypoint ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 1.45, y: 0.0}, orientation: {w: 1.0}}}}' --feedback
```

```sh
docker exec ros2-rover-demo rover-entrypoint ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 1.45, y: 1.65}, orientation: {z: 0.7071, w: 0.7071}}}}' --feedback
```

Authorization is **not yet measured**. The project needs an SROS2 permissions
policy defining the allowed clients before it can exercise authenticated allow
and deny cases. With the simulator running under that policy and a disposable
test keystore mounted at `/ws/artifacts/sros2`, run the patrol client with each
test enclave. Check that the allowed client can navigate and that the denied
client is blocked by the policy.

```sh
for enclave in /allowed_client /denied_client; do
  docker exec -e ROS_SECURITY_ENABLE=true -e ROS_SECURITY_STRATEGY=Enforce \
    -e ROS_SECURITY_KEYSTORE=/ws/artifacts/sros2 ros2-rover-demo \
    rover-entrypoint ros2 run rover_bringup patrol --ros-args --enclave "$enclave" -p use_sim_time:=true
done
```

### Code coverage

Line and branch coverage are **not yet measured**. Run the instrumented GoogleTest
targets in a separate build directory to get C++ unit-test coverage. This command
uses the same Docker image as the full suite.

```sh
make image
docker run --rm -v "$PWD:/ws" ros2-rover:jazzy bash -c '
  colcon build --packages-select rover_core --build-base build/coverage \
    --install-base install/coverage --merge-install \
    --cmake-args -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_FLAGS=--coverage &&
  colcon test --packages-select rover_core --build-base build/coverage \
    --install-base install/coverage --merge-install --return-code-on-test-failure &&
  mkdir -p artifacts/coverage &&
  cd artifacts/coverage &&
  gcov -b -o ../../build/coverage/rover_core/CMakeFiles/rover_logic.dir/src/ekf.cpp.o ../../src/rover_core/src/ekf.cpp &&
  gcov -b -o ../../build/coverage/rover_core/CMakeFiles/rover_logic.dir/src/can_protocol.cpp.o ../../src/rover_core/src/can_protocol.cpp
'
```

For Python tool coverage, install coverage.py in a disposable container and run pytest.

```sh
docker run --rm -v "$PWD:/ws" ros2-rover:jazzy bash -c '
  apt-get update -qq && apt-get install -y --no-install-recommends python3-coverage &&
  mkdir -p artifacts/coverage &&
  export PYTHONPATH=src/rover_bringup COVERAGE_FILE=artifacts/coverage/python.data &&
  python3 -m coverage run --branch --source=rover_bringup_tools \
    -m pytest src/rover_bringup/test/test_tools.py &&
  python3 -m coverage report -m
'
```
