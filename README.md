# ROS 2 CAN rover

A differential-drive rover that maps an indoor workshop and patrols three waypoints in Gazebo.
A C++ SocketCAN bridge provides the motor interface for a future hardware build.

[SLAM Toolbox] builds the map and [Nav2] plans and follows the route. The workshop gives the
wheel/IMU filter a route to score against Gazebo's world pose, while Linux virtual CAN lets
the motor watchdog run against kernel sockets before a chassis is available.

![Gazebo patrol around a workbench, with waypoint errors and three localization scores](docs/media/workshop-patrol.png)

## Quick start

Start Docker on an ARM64 host and run these commands from the checkout. The first run builds
a ROS 2 Jazzy image and workspace. Press Ctrl-C to stop the patrol. The test host needs
Linux vcan support in the Docker kernel.

```sh
make demo
make test
```

While the demo runs, record with `make record` in another terminal. Stop recording before
stopping the demo. Open the MCAP under `bags/` and import the
[Foxglove layout](tooling/foxglove.layout.json). From another terminal, inspect
metrics or rerun the patrol with a route file under the mounted workspace.

```sh
docker exec "$(make -s demo-name)" rover-entrypoint ros2 topic echo /metrics --once
docker exec "$(make -s demo-name)" rover-entrypoint ros2 run rover_bringup patrol \
  --waypoints /ws/src/rover_bringup/config/waypoints.yaml --ros-args -p use_sim_time:=true
```

## Results

The pictured run reached all three goals within 0.155 m of the requested positions.
Across the measured runs, the custom EKF improved on wheel odometry. The
`robot_localization` reference had lower peak error on every run. On vcan, the first zero
command after publisher silence arrived in roughly 254–284 ms in the reported runs.
[Full measurements](docs/RESULTS.md)

## How it was built

I used AI coding tools and checked the result with GoogleTest, pytest, ROS launch tests,
Gazebo ground truth, and live vcan frames. The [design](docs/DESIGN.md) covers the filter
and CAN protocol, and the [bench guide](docs/HARDWARE.md) covers native deployment.

[MIT](LICENSE)

[SLAM Toolbox]: https://github.com/SteveMacenski/slam_toolbox
[Nav2]: https://docs.nav2.org/
