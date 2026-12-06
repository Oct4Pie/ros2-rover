# Rover design

Build a small differential-drive rover that can map an indoor room, patrol a list of poses, and drive the same geometry through a Linux CAN adapter. The headless integration test should fail if the simulated chassis does not reach the goals, even if ROS reports successful actions.

```mermaid
flowchart LR
    G[Gazebo Harmonic] -->|wheel odometry and IMU| E[Planar EKF]
    G -->|laser scan| S[SLAM Toolbox]
    R[Robot state publisher] -->|base to sensors| S
    E -->|odom to base and filtered velocity| S
    S -->|map and map to odom| N[Nav2 and patrol behavior tree]
    E -->|filtered odometry| N
    N -->|velocity in simulation| G
    N -->|velocity on hardware| C[SocketCAN bridge]
    C <-->|commands and telemetry| M[Motor controllers]
    G -->|independent world pose| T[Integration and error evaluation]
    E --> T
    N -->|velocity timing| H[Metrics and rosbag]
```

## Boundaries and decisions

- `rover_core` owns the C++ estimator, motor protocol, SocketCAN transport and Nav2 plugin. Keep the math and codec independent of ROS callbacks so deterministic tests can exercise real production logic.
- `rover_bringup` owns composition, Gazebo, robot description, parameters, patrol and recording/metrics tools. The hardware launch gets wheel odometry from the motor bridge and consumes IMU and laser data from their ROS drivers.
- SLAM Toolbox alone owns `map → odom`, the custom EKF owns `odom → base_link`, and robot_state_publisher owns the sensor and wheel transforms. The robot_localization baseline publishes odometry on a separate topic with TF disabled. Gazebo world truth is only consumed by evaluation.
- The filter integrates longitudinal speed and turn rate. Wheel feedback observes speed and rate, while the gyro observes rate plus bias. A single timestamp-ordered prediction path handles both sources. Details and covariance assumptions are below.
- The bridge polls raw SocketCAN using nonblocking I/O and uses a steady-clock watchdog, independent of ROS time. A stale or invalid command latches zero output until another valid command arrives. Kernel receive timestamps prevent queued feedback from passing the freshness check after a delayed callback. A controller that understands the documented wire contract must also disable torque when frames go missing. There is no universal motor-controller CAN protocol.
- The simulated velocity path goes directly to Gazebo. A live virtual-bus test separately exercises the hardware bridge with real kernel frames. Recorded frames exercise the codec even on kernels that cannot create vcan.
- Nav2 performs planning and control. A custom, nonblocking BT action pauses briefly at each waypoint before reporting completion. The demo and acceptance test use the same navigation tree.
- Run Gazebo with software rendering in Docker on Apple Silicon. The 2D lidar still uses Gazebo's GPU-lidar sensor through Mesa, so measuring CPU cost is part of the experiment.

## Alternatives considered

Using robot_localization as the only estimator would reduce maintenance but leave the estimator behavior unexamined. It runs as an independent comparison here. Running CAN through Gazebo would tie navigation coverage to virtual-controller assumptions and kernel support. Direct simulation commands let the test isolate the navigation stack while a separate integration test covers the production SocketCAN path. A GPU-backed simulator would require hardware this workspace does not have.

## Estimator model

The state is `[x, y, yaw, v, omega, gyro_bias]`. Over timestep `dt`, predict `x += v dt cos(yaw + omega dt / 2)`, `y += v dt sin(yaw + omega dt / 2)`, and `yaw += omega dt` with angle wrapping. The velocity, turn rate and gyro bias follow random walks. The Jacobian differentiates the midpoint heading with respect to both yaw and turn rate, so the covariance carries how motion uncertainty creates position uncertainty. Predict covariance as `F P Fᵀ + Q(dt)`. The implementation scales per-second diagonal process variances by elapsed time, an approximation whose tuning depends on the motion and sample rate.

Wheel measurements use `h(x) = [v, omega]` and IMU rate uses `h(x) = omega + gyro_bias`. Compute innovation `z - h(x)`, solve `S = H P Hᵀ + R` for the gain `K = P Hᵀ S⁻¹`, update the state, and use Joseph form `(I − KH)P(I − KH)ᵀ + KRKᵀ` to maintain numerical stability. Q expresses model error and bias drift. R expresses the sensor variance for each observation. The yaw estimate drifts with no absolute heading measurement, and the gyro bias is observable only relative to wheel turn rate.

## Simulation and navigation

The URDF places the axle at `base_link`, the lidar ahead of it and the IMU centred above it. Gazebo drives the two wheel joints with the same radius and track used by the CAN bridge. The rear caster supports the chassis with low lateral friction. Gazebo publishes wheel-integrated odometry and independent model-pose odometry. The sensor adapter normalizes frame names and supplies the same wheel and gyro variances to both estimators. The hardware path expects equivalent messages from the motor bridge and sensor drivers.

SLAM Toolbox consumes the lidar scan and the EKF transform. Its transient-local occupancy grid seeds Nav2's global costmap. NavFn plans in `map`. Regulated Pure Pursuit follows the path against an `odom`-frame rolling costmap with live lidar obstacles. The first scans leave a shadow behind the workshop bench. The global planner can plan through unknown cells so it can route around the bench, and the local controller checks its projected motion against the lidar costmap. The behavior tree replans during motion, tries limited recoveries, then ticks `PatrolDwell`. The dwell timer uses a steady clock so it doesn't block the BT tick thread or get stuck when simulation time pauses.

The EKF queues sensor messages for 40 ms by ROS timestamp, applies equal-time observations in arrival order, and drops late data from before the previous filter update. Long input gaps hold pose and increase uncertainty. A wheel timeout clears the old velocity even if gyro samples continue. Rewinding the ROS clock resets the filter. The node rejects nonfinite input and readings above 50 m/s or 10,000 rad/s to keep corrupted observations from contaminating the filter state. Restart the full launch when changing worlds. Nav2 only uses the custom estimate. The acceptance test interpolates wheel, custom and reference odometry at the same Gazebo truth stamps, with a 120 ms maximum interpolation gap. It uses the common spawn origin and keeps actual odometric drift in the score.

## Motor CAN contract

The bridge assumes a dedicated Classic CAN bus with 11-bit IDs. Both frames use DLC 8. Payload bytes use the following order.

| Byte | Command `0x200` | Feedback `0x201` |
| --- | --- | --- |
| 0–1 | Left wheel target | Left wheel measured speed |
| 2–3 | Right wheel target | Right wheel measured speed |
| 4 | Sequence counter, wraps at 256 | Independent sequence counter, wraps at 256 |
| 5 | Reserved, zero | Fault bitmap, any asserted bit inhibits motion |
| 6 | Protocol version `0x01` | Protocol version `0x01` |
| 7 | Reserved, zero | Reserved, zero |

Wheel rates are signed little-endian integers in 0.01 rad/s, with forward positive on both sides. The bridge scales both targets together when either would exceed 16 rad/s, preserving curvature. The two feedback rates reconstruct forward and yaw velocities. Feedback also feeds raw wheel odometry for the hardware launch.

Commands repeat every 20 ms as a heartbeat. The bridge sends zero when a command is invalid, feedback fails, or either stream reaches its 250 ms deadline. Duplicate feedback counters cannot renew the deadline or clear a fault. The bridge translates kernel realtime receive timestamps to steady time using the measured age at dequeue. It drops feedback 250 ms old or older and rejects negative ages. The scheduler adds up to one nominal transmit period, plus dispatch latency. The kernel-bus test allows 350 ms from the last publish to the first zero on the wire, including subscriber delivery and scheduler delay. If the adapter drops, a transmitter fails, or the Linux process hangs, the MCU must stop independently when it loses heartbeat. The emergency stop needs its own power cutoff.

The CAN callback and timer share a single-threaded executor, so they update the watchdog and transport serially. The timer uses monotonic time and a bounded number of nonblocking receives. The command subscription is reliable and keeps one unread sample. The message is an unstamped planar Twist, so the watchdog measures age since callback receipt. The code is soft real time. Process pauses and I/O faults still matter on a loaded computer. Large realtime clock adjustments can temporarily discard feedback.

The offline ISO-TP reader works on a different, explicitly selected ID pair in a capture. It reassembles the single-frame and first/consecutive-frame formats and extracts the first UDS data identifier or negative response. Reading a trace requires neither a connected CAN device nor an ECU.

## Verification layers

- GoogleTest exercises the estimator against a known arc and gyro bias. It also checks gap recovery, covariance, the wire codec, saturation, the timing boundary and loading the dwell plugin.
- `launch_testing` starts the deployed ROS nodes. The vcan test observes CAN frames while ROS time is frozen and checks command silence, a controller fault, a repeated feedback counter and old feedback queued while the executor is suspended. The navigation launch also exercises the installed patrol timeout and closes and reopens a temporary MCAP recording. The navigation test requires an occupied and free map, success on all actions, fresh world pose within tolerance, paired estimator samples and timing metrics.
- Python tests cover temporal alignment and ISO-TP length, timeout, sequence and rollover. CI runs these checks and the full software-rendered simulator on ARM Linux in Docker.
