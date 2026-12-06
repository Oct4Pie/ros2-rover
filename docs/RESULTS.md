# Local results

Measured December 5, 2026 on an Apple Silicon Mac17,7 with 18 cores and 128 GiB RAM, running macOS 27.0.1. Colima exposed 18 cores and 62.7 GiB to the Linux ARM64 Docker VM. The VM ran Linux 6.8.0-117-generic. The tested image contained ROS 2 Jazzy, Gazebo Sim 8.15.0, Nav2 1.3.14, SLAM Toolbox 2.8.5 and robot_localization 3.8.4. Gazebo used Mesa software rendering.

## Headless workshop patrol

The simulation followed the configured three-pose route around the workbench in 23.70 simulated seconds. Position and heading errors are relative to the requested poses, measured from Gazebo model ground truth when Nav2 returned success.

| Waypoint | Position error | Heading error |
| --- | ---: | ---: |
| 1 | 0.140 m | 0.018 rad |
| 2 | 0.145 m | 0.081 rad |
| 3 | 0.162 m | 0.070 rad |

All estimates were scored at the same 1,184 of 1,186 Gazebo truth timestamps from the start to the end of the patrol. Each estimate was interpolated in its odometry frame with the common spawn origin.

| Estimate | Position RMSE | Maximum position error |
| --- | ---: | ---: |
| Raw wheel odometry | 0.317 m | 0.675 m |
| Custom EKF | 0.210 m | 0.446 m |
| robot_localization | 0.207 m | 0.368 m |

The custom EKF reduced position RMSE by 34% relative to the wheel-only estimate on this run.

Across 13 active reporting windows, wall-time interval p95 was 51.6–97.4 ms for velocity commands, 20.6–46.0 ms for filtered odometry and 21.1–35.0 ms for the metrics timer. The simulation and test container used 1.78–2.39 CPU cores over those windows. These ranges are per-window statistics from a shared local VM.

## Virtual CAN bus

The bridge ran with a frozen ROS clock. The test timed the first zero command received over vcan while controller feedback and ROS commands were varied separately.

| Trigger | First zero-speed command |
| --- | ---: |
| Command publisher stopped | 268.7 ms after last publish |
| Controller asserted a fault | 18.8 ms after test injected the fault |
| Feedback counter stopped advancing | 252.1 ms after the first repeated counter |

## Reproduction

`make lint` passed. `make test` passed all CTest suites and reported zero errors, failures and skips. The suite ran seven GoogleTest cases, four Python test cases and two ROS launch scenarios. It took 37.0 seconds to execute after the build. The workflow also passed local actionlint validation.

The recorded demo segment contained 12,365 messages over 17.624 simulated seconds in a 4.7 MiB MCAP. `ros2 bag info` read the recording successfully. The Foxglove panel topic names matched the recorded channels.

Re-running the suite writes the underlying measurements to `artifacts/navigation.json` and `artifacts/vcan.json`. See [NEXT_STEPS.md](NEXT_STEPS.md) for additional measurements.
