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
- `rover_bringup` owns composition, Gazebo, robot description, parameters, patrol and recording/metrics tools. The hardware launch consumes wheel odometry, IMU and laser data from separate hardware drivers.
- SLAM Toolbox alone owns `map → odom`, the custom EKF owns `odom → base_link`, and robot_state_publisher owns the sensor and wheel transforms. The robot_localization baseline publishes odometry on a separate topic with TF disabled. Gazebo world truth is only consumed by evaluation.
- The filter integrates longitudinal speed and turn rate. Wheel feedback observes speed and rate, while the gyro observes rate plus bias. A single timestamp-ordered prediction path handles both sources. Details and covariance assumptions are below.
- The bridge polls raw SocketCAN using nonblocking I/O and uses a steady-clock watchdog, independent of ROS time. A stale or invalid command latches zero output until another valid command arrives. A controller that understands the documented wire contract must also disable torque when frames go missing. There is no universal motor-controller CAN protocol.
- The simulated velocity path goes directly to Gazebo. A live virtual-bus test separately exercises the hardware bridge with real kernel frames. Recorded frames exercise the codec even on kernels that cannot create vcan.
- Nav2 performs planning and control. A custom, nonblocking BT action pauses briefly at each waypoint before reporting completion. The demo and acceptance test use the same navigation tree.
- Run Gazebo with software rendering in Docker on Apple Silicon. The 2D lidar still uses Gazebo's GPU-lidar sensor through Mesa, so measuring CPU cost is part of the experiment.

## Alternatives considered

Using robot_localization as the only estimator would reduce maintenance but leave the estimator behavior unexamined. It runs as an independent comparison here. Running CAN through Gazebo would tie navigation coverage to virtual-controller assumptions and kernel support. Direct simulation commands let the test isolate the navigation stack while a separate integration test covers the production SocketCAN path. A GPU-backed simulator would require hardware this workspace does not have.

## Estimator model

The state is `[x, y, yaw, v, omega, gyro_bias]`. Over timestep `dt`, predict `x += v dt cos(yaw + omega dt / 2)`, `y += v dt sin(yaw + omega dt / 2)`, and `yaw += omega dt` with angle wrapping. The velocity, turn rate and gyro bias follow random walks. The Jacobian differentiates the midpoint heading with respect to both yaw and turn rate, so the covariance carries how motion uncertainty creates position uncertainty. Predict covariance as `F P Fᵀ + Q(dt)`. The implementation scales per-second diagonal process variances by elapsed time, an approximation whose tuning depends on the motion and sample rate.

Wheel measurements use `h(x) = [v, omega]` and IMU rate uses `h(x) = omega + gyro_bias`. Compute innovation `z - h(x)`, solve `S = H P Hᵀ + R` for the gain `K = P Hᵀ S⁻¹`, update the state, and use Joseph form `(I − KH)P(I − KH)ᵀ + KRKᵀ` to maintain numerical stability. Q expresses model error and bias drift. R expresses the sensor variance for each observation. The yaw estimate drifts with no absolute heading measurement, and the gyro bias is observable only relative to wheel turn rate.
