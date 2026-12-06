# Rover design

```mermaid
flowchart LR
    G[Gazebo] -->|wheel odometry and IMU| E[Custom EKF]
    G -->|lidar| S[SLAM Toolbox]
    E -->|odom to base| S
    E -->|filtered odometry| N[Nav2]
    S -->|map and map to odom| N
    N -->|velocity in simulation| G
    N -->|velocity on hardware| C[SocketCAN bridge]
    C <-->|commands and feedback| M[Motor controller]
    C -->|wheel odometry on hardware| E
    G -->|world pose| T[Evaluation]
    E --> T
```

- Keep the math and codec in `rover_core` and composition in `rover_bringup`. Testing through callbacks alone would make deterministic checks harder.
- Give SLAM Toolbox `map → odom`, the EKF `odom → base_link`, and robot_state_publisher the wheel and sensor transforms. Running both filters as TF publishers would give the same transform two sources.
- Run the custom EKF beside `robot_localization` with matched inputs. Using the reference alone would leave the custom model unmeasured.
- Send Nav2 commands straight to Gazebo and test SocketCAN separately on vcan. Putting a virtual motor controller in the simulation loop would couple navigation tests to CAN setup.
- Use a steady clock for the watchdog and waypoint dwell. Simulated time can pause while the bridge still needs to stop the motors or the navigator still needs to tick.
- Let NavFn plan through unknown cells around the bench, with Regulated Pure Pursuit checking live lidar in a rolling local costmap. Requiring a fully mapped route would block the first patrol behind the bench.
- Use Mesa software rendering for lidar. A GPU requirement would leave out the ARM64 Docker setup used for these runs.

## Estimator

The state is `[x, y, yaw, v, omega, gyro_bias]`. Predict position with heading
`yaw + omega * dt / 2`, advance yaw by `omega * dt`, and wrap it. The Jacobian
propagates both yaw and turn-rate uncertainty into position. Per-second diagonal
process variances scale with elapsed time, so their tuning depends on motion and sample rate.
The wheels observe `[v, omega]` and the gyro observes `omega + gyro_bias`. The covariance
update uses Joseph form for numerical stability. Bias is observable relative to wheel turn
rate. Without absolute heading, yaw drifts. The filter has no explicit slip state or innovation gate.

A 40 ms reorder window handles separate DDS streams. Equal stamps retain arrival order.
Late observations drop, time rewinds reset the filter, and the 500 ms wheel deadline
limits extrapolation even while gyro reports continue. Input limits are 50 m/s and
10,000 rad/s. Evaluation interpolates the three estimates at common Gazebo truth stamps
with at most 120 ms between bracketing samples and uses the common spawn origin. The
sensor adapter gives both filters the same wheel and gyro variances.

## Motor CAN contract

Use standard 11-bit Classic CAN IDs and DLC 8. Commands use `0x200`, feedback uses
`0x201`. In either frame, bytes 0–1 and 2–3 hold left and right wheel rates as signed
little-endian integers in 0.01 rad/s, forward positive. Byte 4 is the sender's own
counter modulo 256. Byte 5 is zero on commands and a fault bitmap on feedback.
Byte 6 is version `0x01`. Byte 7 is reserved and zero. Targets scale together at
16 rad/s to preserve curvature.

The host repeats commands every 20 ms. Invalid commands, transport errors, faults,
or 250 ms without new commands or feedback cause zero output. A repeated feedback
counter cannot extend freshness or clear a fault. The bridge converts the kernel's
realtime receive timestamp to steady time and drops negative ages and ages at or
above 250 ms. A large realtime clock adjustment can discard feedback. Unstamped
ROS commands age from callback receipt. The vcan test allows 350 ms from last publish
to first zero with ROS time frozen.

The single-threaded bridge drains at most 32 frames per tick. Linux scheduling and
I/O errors can still delay a heartbeat or prevent a final zero. The MCU needs its own
heartbeat cutoff and a physical emergency stop. Wheel integration uses host receive
time and ROS telemetry uses publication time. Controller sample time, motor current,
battery and emergency-stop state are outside the frame contract.

The offline ISO-TP decoder accepts standard IDs, normal addressing and Classic CAN.
It reassembles captures and reads basic UDS fields. The diagnostic trace is a fixture.
Flow-control validation and multi-ECU session tracking remain open.
