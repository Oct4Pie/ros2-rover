# Local results

Measured December 5, 2026 on an Apple Silicon Mac17,7 with 18 cores and 128 GiB RAM, running macOS 27.0.1. Colima exposed 18 cores and 62.7 GiB to the Linux ARM64 Docker VM. The VM ran Linux 6.8.0-117-generic. The tested image contained ROS 2 Jazzy, Gazebo Sim 8.15.0, Nav2 1.3.14, SLAM Toolbox 2.8.5 and robot_localization 3.8.4. Gazebo used Mesa software rendering.

## Third-pass fresh clone

The ARM64 suite rebuilt the workspace in a disposable Docker volume, ran one 3-waypoint workshop patrol with software-rendered lidar and drove a Linux virtual CAN bus with ROS time frozen. It passed **29 individual cases** (10 GoogleTest, 9 pytest and 10 ROS launch cases) with zero failures, errors or skips. Colcon reported 36 because it also counts seven CTest wrappers. The clean workspace run took 110.3 s wall time with the refreshed Docker image already built. The final `make test` in the original checkout passed the same cases in 68.7 s wall time. `make lint` and local `actionlint` also passed. In the same clone, `make demo` reached all three waypoints, and Ctrl-C removed the demo container. The Mac-side Colima socket was unavailable, so the commands used a temporary local connection to the same ARM64 Docker daemon. The checkout needed no project configuration or credentials.

| Waypoint | Ground-truth position error | Heading error |
| --- | ---: | ---: |
| 1 | 0.151 m | 0.001 rad |
| 2 | 0.143 m | 0.047 rad |
| 3 | 0.155 m | 0.007 rad |

The route took 23.68 simulated seconds. The three estimates were paired at 1,183 of 1,185 Gazebo truth timestamps. The custom filter reduced RMSE by 35% relative to the raw wheel estimate on this route. The reference filter had the lowest maximum error. It also had slightly lower RMSE than the custom filter in both earlier runs below.

| Estimate | Position RMSE | Maximum position error |
| --- | ---: | ---: |
| Raw wheel odometry | 0.316 m | 0.663 m |
| Custom EKF | 0.206 m | 0.441 m |
| robot_localization | 0.223 m | 0.388 m |

The moving return goal canceled. After 0.35 simulated seconds for braking, the measured maximum excursion was 0.085 mm over the settled observation window. A separate launch case exercised the installed patrol CLI timeout. The MCAP launch case recorded and reopened a live simulator bag.

Across 12 active reporting windows, wall-time interval p95 was 50.6–121.7 ms for velocity commands, 20.4–52.5 ms for odometry and 20.7–42.2 ms for the metrics timer. The simulation and test container averaged 1.88–2.91 CPU cores across those windows.

| vcan trigger | First zero-speed command |
| --- | ---: |
| Command publisher stopped | 266.8 ms after the last publish |
| Controller asserted a fault | 33.8 ms after injection |
| Feedback counter stopped advancing | 237.5 ms after the first repeated counter |

`make test` writes `artifacts/navigation.json` and `artifacts/vcan.json`. The README image uses the third-pass Gazebo ground-truth trajectory and estimator scores. Regenerate it after a run with Matplotlib installed.

```sh
python3 tooling/plot-patrol.py artifacts/navigation.json docs/media/workshop-patrol.png
```

## Third-pass code coverage

Coverage was measured inside the ARM64 image with the C++ GoogleTest targets instrumented using GCC/gcov and the Python tool tests instrumented with coverage.py.

| C++ source | Line coverage | Branch outcomes taken at least once |
| --- | ---: | ---: |
| `ekf.cpp` | 100% of 84 lines | 50.72% of 276 outcomes |
| `can_protocol.cpp` | 100% of 38 lines | 88.24% of 34 outcomes |

Gcov counts compiler-generated outcomes, including paths associated with Eigen and exception handling. The Python tools reached 81% combined statement and branch coverage, including 100% for trajectory evaluation and 75% for the ISO-TP decoder module. These are unit-test measurements for the listed files. [Reproduction commands](NEXT_STEPS.md#code-coverage)

## Third-pass dependency audit

Trivy 0.76.1 scanned the Ubuntu 24.04 ARM64 image and its Python package metadata before and after the image refresh. The scan counts package and advisory pairs.

| Finding | Before | After |
| --- | ---: | ---: |
| Ubuntu findings with a fixed version listed | 35 | 3 |
| Python findings with a fixed version listed | 6 | 0 |
| Ubuntu high severity findings | 378 | 378 |
| Ubuntu critical findings | 30 | 30 |

The Ubuntu refresh resolved the listed SQLite and OpenSSL fixes. The runtime image now carries the Ruff binary without the pip environment that installed it. The three remaining entries are the same libgphoto2 advisory across three binary packages. APT offered `2.5.31-2.1ubuntu1.2` for ARM64 on this machine, while the scanner listed `2.5.31-2.1ubuntu1.3`. The simulator has no physical camera source and the Docker demo passes no camera devices. All 30 critical entries were for `linux-libc-dev`, the kernel headers package. The audit scanned the image filesystem. The running Colima VM kernel and physical host call for separate reviews. [Ubuntu advisory](https://ubuntu.com/security/CVE-2026-138158)

Reproduce the image audit with a fresh build and the scanner's current database.

```sh
docker build --platform linux/arm64 --no-cache -t ros2-rover:jazzy .
mkdir -p artifacts
trivy --cache-dir "$PWD/artifacts/trivy-cache" image --scanners vuln \
  --image-src docker --format json --output artifacts/dependency-audit.json ros2-rover:jazzy
```

## First-pass headless workshop patrol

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

## First-pass reproduction

`make lint` passed. `make test` passed all CTest suites and reported zero errors, failures and skips. The suite ran seven GoogleTest cases, four Python test cases and two ROS launch scenarios. It took 37.0 seconds to execute after the build. The workflow also passed local actionlint validation.

The recorded demo segment contained 12,365 messages over 17.624 simulated seconds in a 4.7 MiB MCAP. `ros2 bag info` read the recording successfully. The Foxglove panel topic names matched the recorded channels.

Re-running the suite writes the underlying measurements to `artifacts/navigation.json` and `artifacts/vcan.json`. See [NEXT_STEPS.md](NEXT_STEPS.md) for additional measurements.

## Second-pass regression suite

Measured December 5, 2026 on the same Apple Silicon Mac and ARM64 Colima VM
described above. The workload was one `make test` run per revision, including
a headless Gazebo patrol and real SocketCAN frames on a virtual interface.

| Test cases | Before | After |
| --- | ---: | ---: |
| GoogleTest | 7 | 10 |
| pytest | 4 | 8 |
| ROS launch unittest cases | 2 | 7 |
| **Total** | **13** | **25** |

Counts come from the individual test cases. Colcon reported 19 before and 32
after because it also counted six and seven CTest suite wrappers, respectively.
The second-pass suite passed with zero errors, failures or skips. Wall time
for `make test` in the existing checkout was 37.4 s on the baseline and 58.3 s
with the final expanded suite and Cyclone DDS. A clean checkout with a cached
Docker image built the workspace and passed all 25 cases in 92.9 s. The runs
reflect their respective workloads and shared VM conditions. Line and branch coverage were measured in the third pass. See [NEXT_STEPS.md](NEXT_STEPS.md#code-coverage) for reproduction commands.

On the final run in the existing checkout, the three-pose patrol took 24.00
simulated seconds. All three estimators were paired at 1,199 of 1,201 truth
stamps. Position RMSE was 0.322 m for wheel odometry, 0.219 m for the custom EKF
and 0.210 m for robot_localization. Nav2 reported the return goal canceled and
the chassis moved 0.18 mm during the settled observation window, after allowing
0.35 simulated seconds for braking. The navigator logged that it missed the
internal FollowPath result during halt. The controller acknowledged the cancel
and the world-pose check passed. The corresponding vcan stop times were 260.0 ms
for command silence, 9.2 ms for the injected controller fault, and 248.6 ms for
a stuck counter.

The new regressions reproduced an EKF crash on a negative sensor timestamp,
0.146 m of excess wheel extrapolation in a controlled timeout case, and an
ISO-TP transfer discarded after a timestamp overflowed to infinity. Each
regression passed with its fix in place.

A subsequent clean build exposed a Fast DDS startup timeout on the controller's
lifecycle response. The EKF launch also missed its first expected odometry
output in that run. The Docker image now defaults to Cyclone DDS. The EKF launch
exchanges warm-up samples before checking one-shot inputs.
