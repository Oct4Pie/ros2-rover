# Bench bring-up

The physical rover is unbuilt. The proposed parts are a Raspberry Pi 5, STM32G474
Nucleo, SocketCAN USB adapter, RPLIDAR A1, ROS IMU (e.g. ICM-42688), two 12 V encoder
gearmotors, 130 mm wheels and a low-friction caster. Size the dual H-bridge for motor
stall current. Fuse the motor supply, run it through a physical cutoff, and regulate
logic power separately. Wire encoder A/B to MCU timers with matching signal levels.
Terminate CAN with 120 Ω at each end and check for about 60 Ω across the pair with
power off.

Implement the [motor CAN contract](DESIGN.md#motor-can-contract) in the MCU. Start
with the drivers disabled and use local speed loops. Cut torque on a stale command,
controller fault or open emergency stop. Measure wheel radius, loaded track and
sensor offsets before updating the URDF and bridge settings. Axes are x forward,
y left and z up. [STM32 firmware examples](https://www.st.com/resource/en/application_note/dm00610467-stm32cube-firmware-examples-for-stm32g4-series-stmicroelectronics.pdf)

## Start the drivers

On Linux, configure CAN with network administration privileges and the motor cutoff
open. Match the controller's bitrate. This example uses 500 kbit/s.

```sh
ip link set can0 down
ip link set can0 type can bitrate 500000
ip link set can0 up
ip -details -statistics link show can0
candump -L can0,201:7FF
```

In a native ROS 2 Jazzy workspace with rosdep initialized, install dependencies and build the
lidar driver. Set the serial port for your adapter and configure your IMU driver to
publish body-frame angular rate in rad/s on `/imu/data` with frame `imu_link`.

```sh
git clone https://github.com/Slamtec/sllidar_ros2.git src/sllidar_ros2
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --merge-install
source install/setup.bash
ros2 launch sllidar_ros2 sllidar_a1_launch.py serial_port:=/dev/ttyUSB0 frame_id:=laser_link
```

With the wheels raised and the cutoff in reach, start the hardware stack in another
sourced shell. Verify frames and axes before commanding motion. Check wheel polarity,
zero frames after command silence, and independent torque cutoff when CAN drops.

```sh
source install/setup.bash
ros2 topic echo /imu/data --once
ros2 topic echo /scan --once --field header
ros2 launch rover_bringup hardware.launch.py can_interface:=can0
```

```sh
source install/setup.bash
timeout --signal=INT 3s ros2 topic pub --rate 20 /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.06}, angular: {z: 0.0}}'
ros2 topic echo /diagnostics --once
ros2 topic echo /wheel/odom --once
```

## Measure the patrol

Use an enclosed course and a spotter at the cutoff. Try short straight runs and
turns before a patrol. Record CAN and ROS in separate terminals. Note surface,
payload, controller version and battery state. Use surveyed or externally tracked
poses for localization error.

```sh
mkdir -p bags
candump -L can0 > bags/bench-can.log
```

```sh
ros2 bag record --storage mcap --output bags/bench-run --topics \
  /tf /tf_static /map /scan /wheel/odom /imu/data /odom /cmd_vel /diagnostics /metrics
```

After checking wheel direction, cutoff and speed limits, define conservative map
poses in `bags/bench-waypoints.yaml` (metres and radians).

```sh
ros2 run rover_bringup patrol --waypoints bags/bench-waypoints.yaml
ros2 bag info bags/bench-run
```
