# Workshop results

Apple Silicon Mac17,7 (18 cores, 128 GiB, macOS 27.0.1), ARM64 Colima (18 cores,
62.7 GiB, Linux 6.8.0-117-generic). Workload: three-waypoint patrol with Mesa lidar
and a separate vcan bus with ROS time frozen. Recorded December 5–6, 2026 with
ROS 2 Jazzy, Gazebo Sim 8.15.0, Nav2 1.3.14, SLAM Toolbox 2.8.5 and
robot_localization 3.8.4.

## Localization

All distinct runs with a score in the retained reports and logs are listed below.
Each cell gives position RMSE and maximum error in metres at paired Gazebo truth
timestamps. Runs span software revisions and shared VM load on the same route.

| Run | Sim s | Paired / truth | Wheel | Custom EKF | robot_localization |
| --- | ---: | ---: | ---: | ---: | ---: |
| Initial Fast DDS run | 23.48 | 1153 / 1174 | 0.3190 / 0.6660 | 0.2103 / 0.4476 | 0.2049 / 0.3496 |
| Initial test | 23.70 | 1184 / 1186 | 0.3169 / 0.6753 | 0.2103 / 0.4459 | 0.2074 / 0.3683 |
| Early regression | 23.30 | 1164 / 1166 | 0.3106 / 0.7243 | 0.2964 / 0.6013 | 0.2242 / 0.4399 |
| Regression baseline | 23.94 | 1195 / 1198 | 0.3159 / 0.6684 | 0.2088 / 0.4418 | 0.2161 / 0.3781 |
| Expanded suite | 25.34 | 1138 / 1211 | 0.3211 / 0.6808 | 0.2177 / 0.4736 | 0.2274 / 0.3968 |
| Cyclone DDS | 24.00 | 1199 / 1201 | 0.3216 / 0.6862 | 0.2192 / 0.4698 | 0.2099 / 0.3681 |
| Clean Cyclone DDS | 23.68 | 1183 / 1185 | 0.3177 / 0.6802 | 0.2087 / 0.4512 | 0.2135 / 0.3729 |
| Cyclone DDS repeat | 23.70 | 1184 / 1186 | 0.3200 / 0.6857 | 0.2108 / 0.4610 | 0.2063 / 0.3675 |
| CAN regression run | 23.88 | 1193 / 1195 | 0.3136 / 0.6564 | 0.1981 / 0.4267 | 0.2196 / 0.3862 |
| Pictured clean checkout | 23.68 | 1183 / 1185 | 0.3156 / 0.6628 | 0.2063 / 0.4411 | 0.2233 / 0.3882 |
| Existing checkout | 23.74 | 1186 / 1188 | 0.3175 / 0.6694 | 0.2138 / 0.4592 | 0.2140 / 0.3816 |
| Existing checkout repeat | 23.86 | 1192 / 1194 | 0.3169 / 0.6665 | 0.2084 / 0.4485 | 0.2085 / 0.3675 |
| December 6 verification | 23.74 | 1186 / 1188 | 0.3196 / 0.6832 | 0.2105 / 0.4503 | 0.2025 / 0.3602 |
| December 6 (EKF setup failed) | 23.82 | 1190 / 1192 | 0.3216 / 0.6759 | 0.2141 / 0.4595 | 0.2176 / 0.3754 |
| December 6 final | 23.86 | 1192 / 1194 | 0.3250 / 0.6962 | 0.2138 / 0.4578 | 0.2095 / 0.3634 |

RMSE ranged from 0.311–0.325 m for wheels, 0.198–0.296 m for the custom EKF, and
0.202–0.227 m for `robot_localization`. The custom EKF beat wheels on every run
and had lower RMSE than the reference on 8 of 15 runs. The reference had lower
maximum error on every run.

## Motion and timing

| Waypoint | Initial error (m / rad) | Pictured error (m / rad) |
| --- | ---: | ---: |
| 1 | 0.140 / 0.018 | 0.151 / 0.001 |
| 2 | 0.145 / 0.081 | 0.143 / 0.047 |
| 3 | 0.162 / 0.070 | 0.155 / 0.007 |

After 0.35 simulated seconds for braking, the canceled return goal moved at most
0.038–0.177 mm over the settled windows with a recorded result. In the 24.00 s
run, Nav2 logged a missed internal FollowPath result during halt. The controller
acknowledged the cancel and the chassis settled.

Wall-time p95 across active reporting windows in the shared VM:

- Initial run (13 windows): velocity 51.6–97.4 ms, odometry 20.6–46.0 ms,
  metrics timer 21.1–35.0 ms, container CPU 1.78–2.39 cores.
- Pictured run (12 windows): velocity 50.6–121.7 ms, odometry 20.4–52.5 ms,
  metrics timer 20.7–42.2 ms, container CPU 1.88–2.91 cores.

| First zero on vcan after | Initial (ms) | Cyclone DDS (ms) | Pictured checkout (ms) | December 6 (ms) | December 6 repeat (ms) | December 6 final (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Last command publish | 268.7 | 260.0 | 266.8 | 254.4 | 283.6 | 261.3 |
| Controller fault injected | 18.8 | 9.2 | 33.8 | 8.3 | 5.4 | 14.0 |
| First repeated feedback counter | 252.1 | 248.6 | 237.5 | 240.1 | 234.1 | 237.0 |

## Recording and coverage

The demo recording was 4.7 MiB with 12,365 messages over 17.624 simulated seconds.
The clean workspace suite took 110.3 s with the image cached. The existing workspace
took 68.7 s. The 29 cases comprised 10 GoogleTest, 9 pytest and 10 ROS launch cases.
Two December 6 runs logged shutdown exceptions after the navigation checks,
one from the sensor adapter and one from SLAM Toolbox.

Unit tests covered 100% of the 84 lines in `ekf.cpp` and 38 lines in
`can_protocol.cpp`. Gcov branch outcomes were 50.72% of 276 and 88.24% of 34,
respectively, including compiler-generated outcomes. Python tools had 81% combined
statement and branch coverage (trajectory scoring 100%, ISO-TP 75%).

`make test` writes `artifacts/navigation.json` and `artifacts/vcan.json`.
To regenerate the plot with Matplotlib installed, run
`python3 tooling/plot-patrol.py artifacts/navigation.json docs/media/workshop-patrol.png`.
