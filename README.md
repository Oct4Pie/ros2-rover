# ROS 2 CAN rover

A small differential-drive rover that maps an indoor workshop and patrols three waypoints. ROS 2 Jazzy and Gazebo Harmonic run headless on ARM64 Linux. The C++20 stack includes a planar wheel/IMU EKF, a Nav2 behavior-tree plugin and a SocketCAN motor bridge. The same estimator and navigation launch can consume physical sensors and motor feedback.

## Local demo

Start Docker, then run the demo from this directory.

```sh
make demo
```

The first run builds the image and ROS workspace. The rover maps the room, drives around the workbench and prints each reached waypoint. The launch stays up so you can inspect it. Press Ctrl-C to stop it.

In another terminal, inspect the live wall-time cadence and CPU summary or record an MCAP bag while the rover moves.

```sh
docker exec ros2-rover-demo rover-entrypoint ros2 topic echo /metrics --once
make record
```

Stop recording with Ctrl-C while the simulation container is still running. Open the resulting `bags/rover-*/` MCAP file in Foxglove and import [the rover layout](tooling/foxglove.layout.json) from the Layouts menu. The 3D panel uses the map, scan, robot description and planned path. Velocity and metrics occupy the other panels. [Foxglove layout import documentation](https://docs.foxglove.dev/docs/visualization/layouts)

To run another set of map poses, pass a YAML file in the repository to the patrol executable. Each waypoint is `[x, y, yaw]` in metres and radians.

```sh
docker exec ros2-rover-demo rover-entrypoint ros2 run rover_bringup patrol \
  --waypoints /ws/src/rover_bringup/config/waypoints.yaml \
  --ros-args -p use_sim_time:=true
```

## Verify

```sh
make test
```

This command builds the workspace and runs the full suite from a fresh checkout.
Run `make lint` separately to check clang-format, Ruff, mypy and shell syntax. The build compiles C++ with warnings as errors. The test suite uses Cyclone DDS, a real vcan interface and a headless Gazebo launch. The integration tests write `artifacts/navigation.json` and `artifacts/vcan.json`. The GitHub Actions workflow uses the same Make targets on ARM64. The included dev container mounts the workspace at `/ws`.

If the Docker VM lacks vcan, `make test` first tries loading its existing module. For a matching Ubuntu generic kernel it can also fetch the optional module package. The helper needs `CAP_SYS_MODULE` only for that step. The test container itself just needs `CAP_NET_ADMIN` to create its own interface.

Decode the example ISO-TP/UDS trace offline with standard Python.

```sh
PYTHONPATH=src/rover_bringup python3 -m rover_bringup_tools.isotp \
  src/rover_bringup/test/fixtures/diagnostics.log 7E0 7E8
```

This project was built with AI coding agents. Verification uses GoogleTest, Python tests, ROS launch tests, an ARM64 Docker run with software-rendered lidar, and live SocketCAN frames. [Measured results](docs/RESULTS.md) summarize the local run. Read the [design](docs/DESIGN.md) first, then use the [review guide](docs/REVIEW_GUIDE.md) to follow the code and interview questions. The [hardware plan](docs/NEXT_STEPS.md) covers the remaining bench and field tests.
