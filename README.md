# ROS 2 CAN rover

This ROS 2 rover maps an indoor workshop and drives a three-waypoint patrol in Gazebo. It demonstrates a C++ wheel/IMU estimator, autonomous navigation, and a Linux CAN motor bridge for a differential-drive rover.

![Gazebo ground-truth patrol around a workbench, with waypoint errors and three localization scores](docs/media/workshop-patrol.png)

## Run it

On an ARM64 machine with Docker running, start the headless patrol. The first run builds the image and ROS workspace. The demo prints each reached waypoint. Press Ctrl-C to stop it.

```sh
make demo
```

## Test it

```sh
make test
```

The suite drives the Gazebo chassis, checks its world pose against all three goals, and tests the CAN watchdog on a Linux virtual bus. ARM64 CI runs the same command.

## Architecture

Gazebo supplies wheel odometry, IMU and lidar. A C++20 EKF feeds SLAM Toolbox and Nav2, and a custom behavior-tree node dwells at each waypoint. On hardware, SocketCAN takes the place of Gazebo for motor commands and wheel feedback. [Design](docs/DESIGN.md)

## Measured results

Gazebo measured **0.155 m** maximum waypoint error. The custom EKF reduced position RMSE from **0.316 m to 0.206 m** on that run. The CAN bridge sent zero **267 ms** after commands stopped on vcan. [Local results](docs/RESULTS.md)

## How this was built

Built with AI coding agents and verified with GoogleTest, Python tests, ROS launch tests, a code review, and measurements from Gazebo and the Linux virtual CAN bus. The [review guide](docs/REVIEW_GUIDE.md) links the brief to code and tests. The [hardware plan](docs/NEXT_STEPS.md) covers the physical work still ahead.
